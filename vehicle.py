"""Independent planar vehicle dynamics with four tyre contact patches.

Zero heading faces world +Z and positive yaw turns toward +X. The vehicle frame
uses forward/left/up axes. Handwheel and road-wheel angles are positive left.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, fields
import json
import math
from pathlib import Path
from collections.abc import Mapping
from typing import Any

from tyre_model import AxleTyre, longitudinal_contact, sample, wheel_angles

GRAVITY = 9.80665
AIR_DENSITY = 1.225


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


@dataclass(frozen=True)
class VerticalFin:
    """A vertical aerodynamic surface with tabulated lift and drag effective areas."""
    forward_m: float
    left_m: float
    up_m: float
    curve: tuple

    @classmethod
    def from_config(cls, spec):
        if not isinstance(spec, Mapping):
            raise ValueError("Expected a fin configuration object")
        try:
            position = tuple(float(spec[key]) for key in ("forward_m", "left_m", "up_m"))
            curve = tuple(tuple(float(v) for v in row) for row in spec["curve"])
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError("Invalid fin position or coefficient table") from error
        if (not all(map(math.isfinite, position)) or not curve
                or any(len(row) != 3 or not all(map(math.isfinite, row)) or row[2] < 0
                       for row in curve)
                or any(a[0] >= b[0] for a, b in zip(curve, curve[1:]))):
            raise ValueError("Invalid fin position or coefficient table")
        return cls(*position, curve)

    def forces(self, u, v, yaw_rate):
        # Local flow at the fin includes the motion produced by body rotation.
        u -= yaw_rate*self.left_m
        v += yaw_rate*self.forward_m
        speed = math.hypot(u, v)
        lift_area, drag_area = sample(self.curve, math.degrees(math.atan2(v, u)))
        scale = .5*AIR_DENSITY*speed
        return -scale*(u*drag_area + v*lift_area), scale*(u*lift_area - v*drag_area)


@dataclass(frozen=True)
class Parameters:
    """Explicit nominal parameters; SI units unless stated otherwise."""

    mass_kg: float = 1000.0
    wheelbase_m: float = 2.5
    front_weight_fraction: float = 0.5
    cg_height_m: float = 0.5
    # Combined CG relative to the native main chassis origin (AC left/up/forward axes).
    cg_offset_left_m: float = 0.
    cg_offset_up_m: float = 0.
    cg_offset_forward_m: float = 0.
    yaw_inertia_kgm2: float = 1500.0
    cornering_stiffness_front_n_per_rad: float = 50000.0
    cornering_stiffness_rear_n_per_rad: float = 50000.0
    friction_coefficient: float = 1.0
    drive_force_n: float = 5000.0
    brake_force_n: float = 10000.0
    brake_front_fraction: float = 0.6
    drive_front_fraction: float = 0.5
    drag_area_m2: float = 0.6
    rolling_resistance_coefficient: float = 0.012
    steering_ratio: float = 16.0
    steering_lock_deg: float = 360.0
    tyre_heat_capacity_j_per_k: float = 50000.0
    heat_loss_fraction: float = 0.01
    cooling_rate_per_s: float = 0.02
    road_heat_transfer_per_s: float = 0.002

    front_track_m: float = 1.5
    rear_track_m: float = 1.5
    front_wheel_radius_m: float = .30
    rear_wheel_radius_m: float = .30
    front_wheel_inertia_kgm2: float = 0.
    rear_wheel_inertia_kgm2: float = 0.
    front_roll_fraction: float = -1.
    front_lift_area_m2: float = 0.
    rear_lift_area_m2: float = 0.
    front_tyre_reference_load_n: float = 0.
    rear_tyre_reference_load_n: float = 0.
    front_tyre_mu_x: float = 0.
    front_tyre_mu_y: float = 0.
    rear_tyre_mu_x: float = 0.
    rear_tyre_mu_y: float = 0.
    front_tyre_load_exp_x: float = 1.
    front_tyre_load_exp_y: float = 1.
    rear_tyre_load_exp_x: float = 1.
    rear_tyre_load_exp_y: float = 1.
    front_tyre_peak_angle_deg: float = 0.
    rear_tyre_peak_angle_deg: float = 0.
    front_tyre_relaxation_m: float = 0.
    rear_tyre_relaxation_m: float = 0.
    front_tyre_falloff: float = 1.
    rear_tyre_falloff: float = 1.
    front_tyre_cold_pressure_psi: float = 0.
    rear_tyre_cold_pressure_psi: float = 0.
    front_tyre_ideal_pressure_psi: float = 0.
    rear_tyre_ideal_pressure_psi: float = 0.
    front_tyre_pressure_loss_per_psi: float = 0.
    rear_tyre_pressure_loss_per_psi: float = 0.
    front_tyre_speed_sensitivity_s_per_m: float = 0.
    rear_tyre_speed_sensitivity_s_per_m: float = 0.
    steering_curve: tuple = ()
    aero_speed_curve: tuple = ()
    aero_fins: tuple = ()
    front_tyre_curve_x: tuple = ()
    front_tyre_curve_y: tuple = ()
    rear_tyre_curve_x: tuple = ()
    rear_tyre_curve_y: tuple = ()
    front_tyre_temp_curve: tuple = ()
    rear_tyre_temp_curve: tuple = ()

    def cg_plan_offset(self, heading):
        sn, cs = math.sin(heading), math.cos(heading)
        return (cs*self.cg_offset_left_m + sn*self.cg_offset_forward_m,
                -sn*self.cg_offset_left_m + cs*self.cg_offset_forward_m)

    @classmethod
    def from_config(cls, config: Mapping[str, Any] | str | Path | None):
        if config is None:
            result = cls()
        else:
            if isinstance(config, (str, Path)):
                config = json.loads(Path(config).read_text(encoding="utf-8"))
            if not isinstance(config, Mapping):
                raise TypeError("Vehicle parameters must be a JSON object or mapping")
            allowed = {f.name for f in fields(cls)}
            unknown = set(config) - allowed
            if unknown:
                raise ValueError("Unknown generic parameter(s): " + ", ".join(sorted(unknown)))
            values = {}
            for key, value in config.items():
                if key == "aero_fins":
                    if not isinstance(value, (list, tuple)):
                        raise ValueError("Expected a list of fin configuration objects")
                    values[key] = tuple(VerticalFin.from_config(spec) for spec in value)
                elif isinstance(getattr(cls, key), tuple):
                    try:
                        values[key] = tuple(tuple(float(v) for v in row) for row in value)
                    except (ValueError, TypeError) as exc:
                        raise ValueError(f"Invalid table: {key}") from exc
                else:
                    values[key] = float(value)
            result = cls(**values)
        result.validate()
        return result

    def validate(self) -> None:
        for key, value in asdict(self).items():
            if key == "aero_fins":
                continue  # Each fin's geometry and coefficient table were checked on input.
            if isinstance(value, tuple):
                columns = {"steering_curve": 3, "aero_speed_curve": 4}.get(key, 2)
                if any(len(row) != columns or not all(map(math.isfinite, row)) for row in value):
                    raise ValueError(f"Invalid table row in {key}")
                if any(a[0] >= b[0] for a, b in zip(value, value[1:])):
                    raise ValueError(f"Unordered table: {key}")
                if "tyre" in key and any(row[1] < 0 for row in value):
                    raise ValueError(f"Negative tyre grip in {key}")
                if key == "steering_curve" and any(abs(v) >= math.pi/2 for row in value for v in row[1:]):
                    raise ValueError("Steered wheels must stay inside 90 degrees")
                if key == "aero_speed_curve" and any(row[0] < 0 or row[1] < 0 for row in value):
                    raise ValueError("Aero speed and drag area must be nonnegative")
                continue
            if not math.isfinite(value):
                raise ValueError(f"{key} must be finite")
        for key in ("mass_kg", "wheelbase_m", "yaw_inertia_kgm2",
                    "cornering_stiffness_front_n_per_rad",
                    "cornering_stiffness_rear_n_per_rad", "steering_ratio",
                    "steering_lock_deg", "tyre_heat_capacity_j_per_k"):
            if getattr(self, key) <= 0:
                raise ValueError(f"{key} must be positive")
        if not 0 < self.front_weight_fraction < 1:
            raise ValueError("front_weight_fraction must be between zero and one")
        for key in ("brake_front_fraction", "drive_front_fraction", "heat_loss_fraction"):
            if not 0 <= getattr(self, key) <= 1:
                raise ValueError(f"{key} must be in [0, 1]")
        for key in ("cg_height_m", "friction_coefficient", "drive_force_n",
                    "brake_force_n", "drag_area_m2", "rolling_resistance_coefficient",
                    "cooling_rate_per_s", "road_heat_transfer_per_s"):
            if getattr(self, key) < 0:
                raise ValueError(f"{key} must be non-negative")
        if self.front_roll_fraction != -1 and not 0 <= self.front_roll_fraction <= 1:
            raise ValueError("Expected front roll fraction in [0, 1], or -1 for static distribution")
        for axle in ("front", "rear"):
            for key in ("track_m", "wheel_radius_m", "tyre_load_exp_x", "tyre_load_exp_y"):
                if getattr(self, f"{axle}_{key}") <= 0:
                    raise ValueError(f"{axle}_{key} must be positive")
            for key in ("wheel_inertia_kgm2", "tyre_reference_load_n", "tyre_mu_x", "tyre_mu_y",
                        "tyre_peak_angle_deg", "tyre_relaxation_m", "tyre_cold_pressure_psi",
                        "tyre_ideal_pressure_psi", "tyre_pressure_loss_per_psi", "tyre_speed_sensitivity_s_per_m"):
                if getattr(self, f"{axle}_{key}") < 0:
                    raise ValueError(f"{axle}_{key} must be nonnegative")
            if not 0 <= getattr(self, f"{axle}_tyre_falloff") <= 1:
                raise ValueError("Tyre falloff must be in [0, 1]")
            if getattr(self, f"{axle}_tyre_peak_angle_deg") >= 90:
                raise ValueError("Tyre limiting angle must be below 90 degrees")
        if not self.steering_curve and self.steering_lock_deg / self.steering_ratio >= 80:
            raise ValueError("Nominal maximum road-wheel angle must be below 80 degrees")


class Vehicle:
    """Planar four-contact-patch model using independent wheel and axle properties.

    ``config`` is an explicit parameter mapping or JSON file, never an asset
    directory. ``step`` takes handwheel degrees and normalized pedals. No
    controller or drivetrain script is executed. ``enabled`` is an ordinary
    caller-supplied drive-enable Boolean. An external controller may supply
    signed drive torques at the four contact patches in FL, FR, RL, RR order.
    """

    def __init__(self, config: Mapping[str, Any] | str | Path | None = None,
                 dt: float = 1 / 120):
        self.parameters = Parameters.from_config(config)
        self.dt = float(dt)
        if not math.isfinite(self.dt) or not 0 < self.dt <= 0.05:
            raise ValueError("dt must be finite and in (0, 0.05] seconds")
        p = self.parameters
        self.steer_lock = p.steering_lock_deg
        self.road_steer_ratio = 1 / p.steering_ratio
        self.radii = (p.front_wheel_radius_m,)*2 + (p.rear_wheel_radius_m,)*2
        self.tracks = (p.front_track_m, p.rear_track_m)
        self.tyres = tuple(AxleTyre.from_parameters(p, axle, .5*p.mass_kg*GRAVITY*share)
                           for axle, share in (("front", p.front_weight_fraction),
                                               ("rear", 1-p.front_weight_fraction)))
        self.track_grip = 1.0
        self.ambient_temperature_c = 20.0
        self.road_temperature_c = 25.0
        self.blankets_temperature_c = 20.0
        self.model_info = {
            "name": "independent planar four-wheel model",
            "parameters": asdict(p),
            "parameter_origin": "nominal defaults or supplied vehicle data",
            "asset_dependencies": [],
            "limitations": [
                "Axle load transfer is quasi-static. Body heave and individual suspension travel are not modeled.",
                "Contact-patch forces use an approximate combined-slip law. Unspecified wheel inertia uses ideal rolling.",
                "A lumped temperature state per tyre approximates surface heating and cooling.",
            ],
        }
        self.reset(0.0, 0.0, 0.0)

    def reset(self, x: float = 0.0, z: float = 0.0,
              heading: float = 0.0) -> dict[str, Any]:
        values = (x, z, heading, self.track_grip, self.ambient_temperature_c,
                  self.road_temperature_c, self.blankets_temperature_c)
        if not all(math.isfinite(float(v)) for v in values):
            raise ValueError("Pose, grip and environment must be finite")
        if self.track_grip < 0:
            raise ValueError("track_grip must be non-negative")
        if min(self.ambient_temperature_c, self.road_temperature_c,
               self.blankets_temperature_c) <= -273.15:
            raise ValueError("Temperature must be above absolute zero")
        self.x, self.z, self.heading = float(x), float(z), float(heading)
        self.time_s = self.u = self.v = self.yaw_rate = 0.0
        self.ax = self.ay = 0.0
        self.surface_grip = (1.,) * 4
        self.road_gradient = (0., 0.)
        self.temperature_c = float(self.blankets_temperature_c)
        self.tyre_temperatures_c = [self.temperature_c] * 4
        self.wheel_pressure_psi = [tyre.pressure(self.temperature_c,self.ambient_temperature_c)
                                   for tyre in self.tyres for _ in range(2)]
        self.wheel_steer_rad = (0.,) * 4
        self.wheel_slip_angle_rad = [0.] * 4
        self.wheel_slip_ratio = [0.] * 4
        self.wheel_angular_speed_rad_s = [0.] * 4
        self.wheel_rotation_rad = [0.] * 4
        self.front_lateral_force_n = self.rear_lateral_force_n = 0.0
        self.longitudinal_force_n = 0.0
        self.wheel_longitudinal_force_n = self.wheel_lateral_force_n = (0.,) * 4
        front = 0.5 * self.parameters.mass_kg * GRAVITY * self.parameters.front_weight_fraction
        rear = 0.5 * self.parameters.mass_kg * GRAVITY - front
        self.wheel_load_n = (front, front, rear, rear)
        self._controls = dict(steer_deg=0.0, throttle=0.0, brake=0.0,
                              gear=1, enabled=True)
        self.model_info["track_grip"] = self.track_grip
        return self.snapshot()

    @property
    def state(self) -> dict[str, Any]:
        return self.snapshot()

    def close(self) -> None:
        """The independent model owns no external resources."""

    def road_wheel_angles(self, steer_deg):
        return wheel_angles(self.parameters, clamp(steer_deg, -self.steer_lock, self.steer_lock),
                            self.tracks[0])

    def _integrate(self, h, steer_basis, drive_forces, brake, radii, tracks):
        p = self.parameters
        speed = math.hypot(self.u, self.v)
        aero = (sample(p.aero_speed_curve, 3.6 * speed) if p.aero_speed_curve else
                (p.drag_area_m2, p.front_lift_area_m2, p.rear_lift_area_m2))
        drag_area, lift_front, lift_rear = aero
        q = .5 * AIR_DENSITY * speed**2
        grade, crossfall = self.road_gradient
        weight = p.mass_kg * GRAVITY / math.sqrt(1 + grade**2 + crossfall**2)
        drag = .5 * AIR_DENSITY * drag_area * speed
        net_fx = -drag*self.u - weight*grade
        net_fy = -drag*self.v - weight*crossfall
        moment_z = 0.
        # Only forces with a lever arm about the CG transfer load. Gravity and
        # drag applied at the CG can accelerate the car without pitching it.
        pitch_transfer = p.cg_height_m * sum(self.wheel_longitudinal_force_n)
        roll_transfer = p.cg_height_m * sum(self.wheel_lateral_force_n)
        for fin in p.aero_fins:
            fx, fy = fin.forces(self.u, self.v, self.yaw_rate)
            net_fx += fx
            net_fy += fy
            moment_z += fin.forward_m*fy - fin.left_m*fx
            pitch_transfer -= fin.up_m*fx
            roll_transfer -= fin.up_m*fy
        total_load = max(0., weight + q * (lift_front + lift_rear))
        front_load = clamp(weight*p.front_weight_fraction + q*lift_front - pitch_transfer/p.wheelbase_m,
                           0., total_load)
        rear_load = total_load - front_load
        front_roll = p.front_weight_fraction if p.front_roll_fraction < 0 else p.front_roll_fraction
        left_front = clamp(front_load/2 - roll_transfer*front_roll/tracks[0], 0., front_load)
        left_rear = clamp(rear_load/2 - roll_transfer*(1-front_roll)/tracks[1], 0., rear_load)
        self.wheel_load_n = (left_front, front_load-left_front, left_rear, rear_load-left_rear)
        contact_x, contact_y = [], []
        for i, ((sa, ca), radius, drive, load) in enumerate(zip(steer_basis, radii, drive_forces, self.wheel_load_n)):
            axle = i//2
            tyre = self.tyres[axle]
            x = p.wheelbase_m * ((1-axle) - p.front_weight_fraction)
            y = (.5 if i%2 == 0 else -.5) * tracks[axle] - p.cg_offset_left_m
            longitudinal, lateral = self.u - y*self.yaw_rate, self.v + x*self.yaw_rate
            roll = ca*longitudinal + sa*lateral
            side = -sa*longitudinal + ca*lateral
            temperature = self.tyre_temperatures_c[i]
            pressure = tyre.pressure(temperature, self.ambient_temperature_c)
            self.wheel_pressure_psi[i] = pressure
            cap_x, cap_y = tyre.capacities(load, temperature, self.track_grip*self.surface_grip[i],
                                           speed=speed, pressure=pressure)
            # Regularize slip at walking speed. The transient compliance includes
            # the yaw inertia seen at the contact and remains stable at standstill.
            lever = x*ca + y*sa
            stiffness = (3*cap_y/math.tan(tyre.peak_angle) if tyre.peak_angle else tyre.stiffness)
            low_speed = max(.5, 4*h*stiffness*(1/p.mass_kg + lever**2/p.yaw_inertia_kgm2))
            slip = -math.atan2(side, max(abs(roll), low_speed))
            if tyre.relaxation > 0:
                gain = -math.expm1(-max(1., abs(roll))*h / tyre.relaxation)
                slip = self.wheel_slip_angle_rad[i] + gain * (slip - self.wheel_slip_angle_rad[i])
            self.wheel_slip_angle_rad[i] = slip
            fy = tyre.side_force(slip, cap_y)
            bias = p.brake_front_fraction if axle == 0 else 1-p.brake_front_fraction
            resistance = .5 * p.brake_force_n * brake * bias + load * p.rolling_resistance_coefficient
            old_spin = self.wheel_angular_speed_rad_s[i]
            fx, spin = longitudinal_contact(old_spin, roll, radius, tyre.inertia, drive, resistance, cap_x, h)
            if cap_x and cap_y:
                usage = math.hypot(fx/cap_x, fy/cap_y)
                if usage > 1:
                    fy /= usage
                    # Re-solve the brake/rotation constraint on the combined envelope.
                    fx, spin = longitudinal_contact(old_spin, roll, radius, tyre.inertia, drive, resistance,
                                                    abs(fx)/usage, h)
            self.wheel_angular_speed_rad_s[i] = spin
            self.wheel_rotation_rad[i] += .5 * (old_spin + spin) * h
            self.wheel_slip_ratio[i] = (spin*radius-roll)/max(abs(roll), 1.)
            body_x, body_y = ca*fx - sa*fy, sa*fx + ca*fy
            contact_x.append(body_x)
            contact_y.append(body_y)
            net_fx += body_x
            net_fy += body_y
            moment_z += x*body_y - y*body_x
            temp = self.tyre_temperatures_c[i]
            heat = abs(fx * (spin*radius-roll)) + abs(fy*side)
            self.tyre_temperatures_c[i] += h * (p.heat_loss_fraction*heat/p.tyre_heat_capacity_j_per_k
                - p.cooling_rate_per_s*(temp-self.ambient_temperature_c)
                - p.road_heat_transfer_per_s*(temp-self.road_temperature_c))
        self.wheel_longitudinal_force_n = tuple(contact_x)
        self.wheel_lateral_force_n = tuple(contact_y)
        self.front_lateral_force_n, self.rear_lateral_force_n = sum(contact_y[:2]), sum(contact_y[2:])
        self.longitudinal_force_n = net_fx
        self.temperature_c = sum(self.tyre_temperatures_c) / 4
        self.ax, self.ay = net_fx / p.mass_kg, net_fy / p.mass_kg
        u = self.u + h * (self.ax + self.yaw_rate*self.v)
        v = self.v + h * (self.ay - self.yaw_rate*self.u)
        yaw = self.yaw_rate + h * moment_z / p.yaw_inertia_kgm2
        if (brake > 0 and max(abs(u), abs(v), abs(yaw)*p.wheelbase_m) < .01
                and max(abs(w*r) for w,r in zip(self.wheel_angular_speed_rad_s, radii)) < .02
                and sum(map(abs, drive_forces)) + weight*abs(grade) <= brake*p.brake_force_n
                and math.hypot(grade, crossfall) <= self.track_grip*min(self.surface_grip)*p.friction_coefficient):
            u = v = yaw = 0.
            self.ax = self.ay = 0.
        self.heading += .5 * h * (self.yaw_rate+yaw)
        self.u, self.v, self.yaw_rate = u, v, yaw
        sn, cs = math.sin(self.heading), math.cos(self.heading)
        self.x += h * (u*sn + v*cs)
        self.z += h * (u*cs - v*sn)

    def step(self, steer_deg: float, throttle: float, brake: float,
             gear: int = 1, enabled: bool = True, *, wheel_torques=None,
             wheel_radii=None, wheel_tracks=None) -> dict[str, Any]:
        if not all(math.isfinite(float(v)) for v in (steer_deg, throttle, brake)):
            raise ValueError("Controls must be finite")
        if gear not in (-1, 0, 1):
            raise ValueError("gear must be -1, 0 or 1")
        radii = self.radii if wheel_radii is None else wheel_radii
        tracks = self.tracks if wheel_tracks is None else wheel_tracks
        if len(radii) != 4 or not all(math.isfinite(r) and r > 0 for r in radii):
            raise ValueError("Expected four positive wheel radii")
        if len(tracks) != 2 or not all(math.isfinite(t) and t > 0 for t in tracks):
            raise ValueError("Expected positive front and rear track widths")
        steer = clamp(float(steer_deg), -self.steer_lock, self.steer_lock)
        gas, stop = clamp(float(throttle), 0., 1.), clamp(float(brake), 0., 1.)
        if wheel_torques is None:
            p = self.parameters
            drive = p.drive_force_n * gas * gear / 2
            drive_forces = (drive*p.drive_front_fraction,)*2 + (drive*(1-p.drive_front_fraction),)*2
        else:
            if len(wheel_torques) != 4 or not all(map(math.isfinite, wheel_torques)):
                raise ValueError("Expected four finite wheel torques")
            drive_forces = tuple(t/r for t,r in zip(wheel_torques,radii))
        if not enabled:
            drive_forces = (0.,)*4
        self._controls = dict(steer_deg=steer, throttle=gas, brake=stop,
                              gear=int(gear), enabled=bool(enabled))
        self.wheel_steer_rad = wheel_angles(self.parameters, steer, tracks[0])
        steer_basis = tuple((math.sin(angle), math.cos(angle)) for angle in self.wheel_steer_rad)
        substeps = max(1, math.ceil(self.dt / .002))
        for _ in range(substeps):
            self._integrate(self.dt/substeps, steer_basis, drive_forces, stop, radii, tracks)
        self.time_s += self.dt
        return self.snapshot()

    def snapshot(self) -> dict[str, Any]:
        c = self._controls
        p = self.parameters
        dx, dz = p.cg_plan_offset(self.heading)
        return {
            "time_s": self.time_s, "Time": self.time_s,
            "x": self.x, "z": self.z, "heading": self.heading,
            "vx_mps": self.u, "vy_mps": self.v,
            "speed_kmh": math.hypot(self.u, self.v) * 3.6,
            "steering_angle_deg": c["steer_deg"],
            "throttle_pct": c["throttle"] * 100,
            "brake_pct": c["brake"] * 100, "clutch_pct": 0.0,
            "gear": c["gear"], "ready": c["enabled"], "mode": "four-wheel",
            "yaw_rate": self.yaw_rate,
            "position_ac_world_x_m": self.x-dx, "position_ac_world_y_m": p.cg_height_m-p.cg_offset_up_m,
            "position_ac_world_z_m": self.z-dz,
            "acceleration_body_x_g": self.ax / GRAVITY,
            "acceleration_body_y_g": self.ay / GRAVITY,
            "acceleration_body_z_g": 0.0,
            "front_lateral_force_n": self.front_lateral_force_n,
            "rear_lateral_force_n": self.rear_lateral_force_n,
            "longitudinal_force_n": self.longitudinal_force_n,
            "wheel_longitudinal_force_n": self.wheel_longitudinal_force_n,
            "wheel_lateral_force_n": self.wheel_lateral_force_n,
            "wheel_load_n": self.wheel_load_n,
            "wheel_steer_rad": self.wheel_steer_rad,
            "wheel_slip_angle_rad": tuple(self.wheel_slip_angle_rad),
            "wheel_slip_ratio": tuple(self.wheel_slip_ratio),
            "wheel_angular_speed_rad_s": tuple(self.wheel_angular_speed_rad_s),
            "wheel_rotation_rad": tuple(self.wheel_rotation_rad),
            "wheel_temperature_c": tuple(self.tyre_temperatures_c),
            "wheel_pressure_psi": tuple(self.wheel_pressure_psi),
            "tyre_temperature_c": self.temperature_c,
            "ambient_temperature_c": self.ambient_temperature_c,
            "road_temperature_c": self.road_temperature_c,
            "track_grip": self.track_grip,
            "surface_grip": self.surface_grip, "road_gradient": self.road_gradient,
            "telemetry": {},
        }


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, help="explicit generic parameter JSON")
    parser.add_argument("--seconds", type=float, default=5.0)
    parser.add_argument("--dt", type=float, default=1 / 120)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be positive and finite")
    vehicle = Vehicle(args.config, args.dt)
    for _ in range(math.ceil(args.seconds / args.dt)):
        state = vehicle.step(30.0, 0.3, 0.0)
    print(json.dumps({"model": vehicle.model_info, "final": state}, indent=2))
