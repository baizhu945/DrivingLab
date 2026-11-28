"""Unpacked engine torque maps and automatic forward/reverse gearing for conventional cars."""
from dataclasses import dataclass
import math
from pathlib import Path

from driving_lab.physics.ac_parameters import lut, sample
from driving_lab.ui.garage_setup import read_ini


RPM_PER_RAD_S = 60 / (2 * math.pi)


def required(section, name, minimum=0.):
    value = float(section[name])
    if not math.isfinite(value) or value < minimum:
        raise ValueError(f"Invalid {name}")
    return value


@dataclass(frozen=True)
class Turbo:
    maximum: float
    wastegate: float
    reference_rpm: float
    gamma: float
    adjustment: float

    def steady_boost(self, rpm, throttle):
        target = self.maximum * min(1., rpm / self.reference_rpm) * throttle ** self.gamma
        return min(target, self.wastegate or self.maximum) * self.adjustment


class Driveline:
    """Torque-converter-free launch approximation with an ideal slipping automatic clutch.

    Torque sources and ratios are read from the vehicle. The driven-wheel mean
    sets the input shaft speed. Above idle the clutch is treated as locked.
    """
    @classmethod
    def from_car(cls, car_dir, params):
        if car_dir is None:
            return None
        data = Path(car_dir) / "data"
        try:
            engine = read_ini(data / "engine.ini")
            drive = read_ini(data / "drivetrain.ini")
            if not engine or not drive:
                return None
            return cls(data, engine, drive, params)
        except (OSError, ValueError, KeyError, OverflowError):
            return None

    def __init__(self, data, engine, drive, params):
        self.curve = lut(data, engine["HEADER"]["POWER_CURVE"])
        # A zero-torque engine map is valid on cars driven by separate wheel motors.
        # Treating an authored zero map as missing would enable nominal throttle thrust.
        if len(self.curve) < 2 or self.curve[0][0] < 0:
            raise ValueError("Missing usable engine torque curve")
        engine_data = engine["ENGINE_DATA"]
        self.idle = required(engine_data, "MINIMUM", 1)
        self.limit = required(engine_data, "LIMITER")
        self.inertia = required(engine_data, "INERTIA", 1e-6)
        top = self.limit or self.curve[-1][0]
        if top <= self.idle or self.curve[-1][0] < self.idle:
            raise ValueError("Invalid operating RPM range")

        gears = drive["GEARS"]
        count = int(gears["COUNT"])
        if not 1 <= count <= 32:
            raise ValueError("Invalid number of gears")
        final = required(gears, "FINAL", 1e-6)
        self.ratios = [required(gears, f"GEAR_{i}", 1e-6) * final for i in range(1, count + 1)]
        self.reverse = float(gears["GEAR_R"]) * final
        if not math.isfinite(self.reverse) or self.reverse >= 0:
            raise ValueError("Invalid reverse gear")
        layout = drive["TRACTION"]["TYPE"].upper()
        if layout == "AWD":
            share = required(drive["AWD"], "FRONT_SHARE")
            self.front_share = share / 100 if share > 1 else share
            if not 0 <= self.front_share <= 1:
                raise ValueError("Invalid AWD torque split")
        else:
            self.front_share = {"RWD": 0., "FWD": 1.}[layout]
        self.radii = (params.front_wheel_radius_m,) * 2 + (params.rear_wheel_radius_m,) * 2

        shifter = drive.get("AUTO_SHIFTER", {})
        peak_power_rpm = max((min(top, rpm) for rpm, _ in self.curve),
                             key=lambda rpm: rpm * sample(self.curve, rpm))
        self.up = (min(top, required(shifter, "UP", 1)) if "UP" in shifter
                   else max((self.idle+top)/2, min(.97*top, peak_power_rpm)))
        self.down = required(shifter, "DOWN") if "DOWN" in shifter else self.idle
        if not self.down < self.up:
            raise ValueError("Invalid shift points")
        box = drive.get("GEARBOX", {})
        self.up_time = required(box, "CHANGE_UP_TIME") / 1000 if "CHANGE_UP_TIME" in box else 0.
        self.down_time = required(box, "CHANGE_DN_TIME") / 1000 if "CHANGE_DN_TIME" in box else 0.
        self.clutch_limit = required(drive["CLUTCH"], "MAX_TORQUE") if "CLUTCH" in drive else math.inf

        header = engine["HEADER"]
        coast_source = header.get("COAST_CURVE", "")
        self.coast_curve = []
        self.coast_reference = None
        if coast_source.upper() == "FROM_COAST_REF":
            coast = engine["COAST_REF"]
            self.coast_reference = (required(coast, "RPM", 1), required(coast, "TORQUE"),
                                    min(1., required(coast, "NON_LINEARITY")))
        elif coast_source:
            self.coast_curve = lut(data, coast_source)
        self.turbos = []
        for name, settings in engine.items():
            if not name.startswith("TURBO_"):
                continue
            maximum = required(settings, "MAX_BOOST")
            if maximum == 0:
                continue
            adjustment = 1.
            if settings.get("COCKPIT_ADJUSTABLE") == "1":
                adjustment = min(1., float(engine_data.get("DEFAULT_TURBO_ADJUSTMENT", 1)))
            self.turbos.append(Turbo(maximum, required(settings, "WASTEGATE"),
                                     required(settings, "REFERENCE_RPM", 1), required(settings, "GAMMA"),
                                     max(0., adjustment)))
        self.reset()

    def reset(self):
        self.gear, self.rpm, self.shift_remaining = 0, self.idle, 0.

    def coast(self, rpm):
        if self.coast_reference:
            reference, torque, blend = self.coast_reference
            ratio = rpm / reference
            return torque * ((1 - blend) * ratio + blend * ratio**2)
        return abs(sample(self.coast_curve, rpm)) if self.coast_curve else 0.

    def drive(self, command, state, dt):
        gas = max(0., min(1., command.get("throttle", 0.))) if command.get("enabled", True) else 0.
        direction = command.get("gear", 1)
        manual = command.get("manual_gear")
        if direction != 1:
            self.gear, self.shift_remaining = direction, 0.
        elif manual is not None:
            if type(manual) is not int or not 1 <= manual <= len(self.ratios):
                raise ValueError("Manual forward gear is outside the gearbox range")
            if manual != self.gear:
                self.shift_remaining = (self.up_time if manual > self.gear else self.down_time) if self.gear > 0 else 0.
                self.gear = manual
        elif self.gear < 1:
            self.gear, self.shift_remaining = 1, 0.
        spin = state.wheel_angular_speed_rad_s
        shaft = .5 * RPM_PER_RAD_S * (self.front_share * (spin[0] + spin[1])
                                      + (1 - self.front_share) * (spin[2] + spin[3]))
        if manual is None and self.gear > 0 and self.shift_remaining <= 0:
            # A spinning or locked axle alone must not trigger a gear change.
            rolling = state.vx_mps * RPM_PER_RAD_S * (
                self.front_share / self.radii[0] + (1-self.front_share) / self.radii[2])
            ratio = self.ratios[self.gear - 1]
            if (self.gear < len(self.ratios) and shaft * ratio >= self.up
                    and rolling * self.ratios[self.gear] > self.down):
                self.gear += 1
                self.shift_remaining = self.up_time
            elif (self.gear > 1 and max(shaft, rolling) * ratio <= self.down
                    and max(shaft, rolling) * self.ratios[self.gear-2] < self.up):
                self.gear -= 1
                self.shift_remaining = self.down_time
        if not self.gear or self.shift_remaining > 0:
            self.shift_remaining = max(0., self.shift_remaining - dt)
            # Isolated engine accelerates or coasts toward idle between shifts.
            throttle = 0. if self.gear else gas
            torque = throttle * sample(self.curve, self.rpm) - (1 - throttle) * self.coast(self.rpm)
            self.rpm = max(self.idle, min(self.limit or self.curve[-1][0],
                                         self.rpm + dt * torque / self.inertia * RPM_PER_RAD_S))
            return (0.,) * 4
        ratio = self.reverse if self.gear < 0 else self.ratios[self.gear - 1]
        coupled_rpm = ratio * shaft
        self.rpm = max(self.idle, coupled_rpm)
        boost = sum(turbo.steady_boost(self.rpm, gas) for turbo in self.turbos)
        positive = sample(self.curve, self.rpm) * (1 + boost)
        if self.limit and self.rpm >= self.limit:
            gas = 0.
        # The autoclutch disengages during unpowered coast below idle.
        drag = self.coast(self.rpm) if coupled_rpm > self.idle else 0.
        torque = min(self.clutch_limit, max(-self.clutch_limit, gas * positive - (1 - gas) * drag))
        torque *= .5 * ratio
        return (torque*self.front_share,)*2 + (torque*(1-self.front_share),)*2
