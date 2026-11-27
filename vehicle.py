"""Independent, asset-free, fixed-step demonstration bicycle model.

The round default numbers below are fictitious teaching parameters. They are
not a calibration of any real vehicle, and no game assets, scripts, proprietary
controllers, or vehicle configuration files are loaded. Supply an explicit JSON
parameter mapping to construct a different nominal vehicle.

World heading is atan2(dx, dz): zero faces +Z, positive faces +X. The local
forward/left basis is (sin(h), cos(h)) / (cos(h), -sin(h)). Steering and yaw rate
are positive left. This module is an independently implemented approximation.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, fields
import json
import math
from pathlib import Path
from collections.abc import Mapping
from typing import Any

GRAVITY = 9.80665
AIR_DENSITY = 1.225


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


@dataclass(frozen=True)
class Parameters:
    """Explicit nominal parameters; SI units unless stated otherwise."""

    mass_kg: float = 1000.0
    wheelbase_m: float = 2.5
    front_weight_fraction: float = 0.5
    cg_height_m: float = 0.5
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
            result = cls(**{k: float(v) for k, v in config.items()})
        result.validate()
        return result

    def validate(self) -> None:
        for key, value in asdict(self).items():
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
        if self.steering_lock_deg / self.steering_ratio >= 80:
            raise ValueError("Nominal maximum road-wheel angle must be below 80 degrees")


class Vehicle:
    """Generic planar bicycle model with a documented low-speed approximation.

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
        self.track_grip = 1.0
        self.ambient_temperature_c = 20.0
        self.road_temperature_c = 25.0
        self.blankets_temperature_c = 20.0
        self.model_info = {
            "name": "independent nominal bicycle model",
            "parameters": asdict(p),
            "parameter_origin": "fictitious demonstration defaults or explicit caller configuration",
            "asset_dependencies": [],
            "limitations": [
                "No game physics, original vehicle controller, or vehicle asset is executed.",
                "Two aggregate axles replace four independently simulated wheels.",
                "Linear lateral slip forces are limited by an axle friction ellipse.",
                "Low-speed motion blends to a kinematic bicycle approximation.",
                "Flat road; no suspension travel, collision, wheel spin, tyre wear or damage.",
                "Temperature is a single illustrative energy-balance state, not a calibrated tyre model.",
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
        self.temperature_c = float(self.blankets_temperature_c)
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

    @staticmethod
    def _limit_axle(fx: float, fy: float, limit: float) -> tuple[float, float]:
        magnitude = math.hypot(fx, fy)
        if limit <= 0:
            return 0.0, 0.0
        if magnitude > limit:
            scale = limit / magnitude
            return fx * scale, fy * scale
        return fx, fy

    def _integrate(self, h: float, steer: float, throttle: float,
                   brake: float, gear: int, enabled: bool, wheel_drive, tracks) -> None:
        p = self.parameters
        a = p.wheelbase_m * (1 - p.front_weight_fraction)
        b = p.wheelbase_m * p.front_weight_fraction
        delta = math.radians(steer / p.steering_ratio)
        speed = math.hypot(self.u, self.v)
        drive = throttle * p.drive_force_n * gear if wheel_drive is None else sum(wheel_drive)
        if not enabled:
            drive = 0.0
        braking_capacity = brake * p.brake_force_n
        direction = 1.0 if self.u > 0.01 else -1.0 if self.u < -0.01 else 0.0
        rolling = p.rolling_resistance_coefficient * p.mass_kg * GRAVITY
        resistance = (braking_capacity + rolling) * direction
        if abs(self.u) < 0.01:
            resistance = clamp(drive, -braking_capacity - rolling,
                               braking_capacity + rolling)
        fx = drive - resistance
        normal_front = clamp(p.mass_kg * GRAVITY * p.front_weight_fraction
                             - p.mass_kg * self.ax * p.cg_height_m / p.wheelbase_m,
                             0.0, p.mass_kg * GRAVITY)
        normal_rear = p.mass_kg * GRAVITY - normal_front
        longitudinal_share = (p.brake_front_fraction if fx * self.u < 0
                              else p.drive_front_fraction)
        effective_speed = max(abs(self.u), 0.5)
        travel_sign = -1.0 if self.u < 0 else 1.0
        alpha_front = travel_sign * delta - math.atan2(self.v + a * self.yaw_rate,
                                                      effective_speed)
        alpha_rear = -math.atan2(self.v - b * self.yaw_rate, effective_speed)
        fy_front = p.cornering_stiffness_front_n_per_rad * alpha_front
        fy_rear = p.cornering_stiffness_rear_n_per_rad * alpha_rear
        mu = p.friction_coefficient * self.track_grip
        self.wheel_load_n = (normal_front / 2,) * 2 + (normal_rear / 2,) * 2
        drive_yaw_moment = 0.0
        if wheel_drive is None:
            front_fx, fy_front = self._limit_axle(fx * longitudinal_share, fy_front,
                                                 mu * normal_front)
            rear_fx, fy_rear = self._limit_axle(fx * (1 - longitudinal_share), fy_rear,
                                               mu * normal_rear)
            self.wheel_longitudinal_force_n = (front_fx / 2,) * 2 + (rear_fx / 2,) * 2
            self.wheel_lateral_force_n = (fy_front / 2,) * 2 + (fy_rear / 2,) * 2
        else:
            # The split for mechanical brakes is independent of motor torque.
            # At a standstill resistance is limited to the applied thrust.
            front_fraction = (braking_capacity * p.brake_front_fraction
                              + rolling * p.front_weight_fraction) / max(braking_capacity + rolling, 1e-9)
            losses = (resistance * front_fraction / 2,) * 2 + (resistance * (1 - front_fraction) / 2,) * 2
            lateral = (fy_front / 2,) * 2 + (fy_rear / 2,) * 2
            forces = [self._limit_axle((thrust if enabled else 0.) - loss, side, mu * load)
                      for thrust, loss, side, load in zip(wheel_drive, losses, lateral, self.wheel_load_n)]
            self.wheel_longitudinal_force_n, self.wheel_lateral_force_n = zip(*forces)
            fl, fr, rl, rr = self.wheel_longitudinal_force_n
            front_fx, rear_fx = fl + fr, rl + rr
            fy_front, fy_rear = sum(self.wheel_lateral_force_n[:2]), sum(self.wheel_lateral_force_n[2:])
            if tracks is not None:
                drive_yaw_moment = ((fr - fl) * tracks[0] + (rr - rl) * tracks[1]) / 2
        net_fx = front_fx + rear_fx
        net_fy = fy_front + fy_rear
        if speed > 0.001:
            drag = 0.5 * AIR_DENSITY * p.drag_area_m2 * speed * speed
            net_fx -= drag * self.u / speed
            net_fy -= drag * self.v / speed
        ax, ay = net_fx / p.mass_kg, net_fy / p.mass_kg
        u = self.u + h * (ax + self.yaw_rate * self.v)
        v_dynamic = self.v + h * (ay - self.yaw_rate * self.u)
        yaw_dynamic = self.yaw_rate + h * (a * fy_front - b * fy_rear) / p.yaw_inertia_kgm2
        # The dynamic linear-slip model is ill-conditioned near standstill.
        # This ordinary kinematic limit is explicitly an approximation.
        blend = clamp((abs(u) - 0.5) / 1.5, 0.0, 1.0)
        kinematic_yaw = u / p.wheelbase_m * math.tan(delta)
        kinematic_v = b * kinematic_yaw
        v = blend * v_dynamic + (1 - blend) * kinematic_v
        yaw = blend * yaw_dynamic + (1 - blend) * kinematic_yaw
        yaw += h * drive_yaw_moment / p.yaw_inertia_kgm2
        if braking_capacity + rolling >= abs(drive) and self.u * u < 0:
            u = v = yaw = 0.0
        if abs(u) < 0.01 and abs(drive) <= braking_capacity + rolling:
            u = v = yaw = 0.0
        self.ax = (u - self.u) / h - self.yaw_rate * self.v
        self.ay = (v - self.v) / h + self.yaw_rate * self.u
        self.u, self.v, self.yaw_rate = u, v, yaw
        self.heading += h * yaw
        sn, cs = math.sin(self.heading), math.cos(self.heading)
        self.x += h * (u * sn + v * cs)
        self.z += h * (u * cs - v * sn)
        self.front_lateral_force_n, self.rear_lateral_force_n = fy_front, fy_rear
        self.longitudinal_force_n = net_fx
        dissipated_power = p.heat_loss_fraction * abs(net_fx * u) + abs(net_fy * v)
        self.temperature_c += h * (
            dissipated_power / p.tyre_heat_capacity_j_per_k
            - p.cooling_rate_per_s * (self.temperature_c - self.ambient_temperature_c)
            + p.road_heat_transfer_per_s * (self.road_temperature_c - self.temperature_c))

    def step(self, steer_deg: float, throttle: float, brake: float,
             gear: int = 1, enabled: bool = True, *, wheel_torques=None,
             wheel_radii=None, wheel_tracks=None) -> dict[str, Any]:
        if not all(math.isfinite(float(v)) for v in (steer_deg, throttle, brake)):
            raise ValueError("Controls must be finite")
        if gear not in (-1, 0, 1):
            raise ValueError("gear must be -1, 0 or 1")
        wheel_drive = None
        if wheel_torques is not None:
            if wheel_radii is None or len(wheel_radii) != 4 or len(wheel_torques) != 4:
                raise ValueError("Expected four wheel torques and four rolling radii")
            if not all(math.isfinite(t) for t in wheel_torques) or not all(
                    math.isfinite(r) and r > 0 for r in wheel_radii):
                raise ValueError("Wheel torques must be finite and radii positive")
            wheel_drive = tuple(t / r for t, r in zip(wheel_torques, wheel_radii))
            if wheel_tracks is not None and (len(wheel_tracks) != 2 or not all(
                    math.isfinite(w) and w > 0 for w in wheel_tracks)):
                raise ValueError("Expected positive front and rear track widths")
        steer = clamp(float(steer_deg), -self.steer_lock, self.steer_lock)
        gas, stop = clamp(float(throttle), 0.0, 1.0), clamp(float(brake), 0.0, 1.0)
        self._controls = dict(steer_deg=steer, throttle=gas, brake=stop,
                              gear=int(gear), enabled=bool(enabled))
        substeps = max(1, math.ceil(self.dt / 0.002))
        for _ in range(substeps):
            self._integrate(self.dt / substeps, steer, gas, stop, int(gear), bool(enabled),
                            wheel_drive, wheel_tracks)
        self.time_s += self.dt
        return self.snapshot()

    def snapshot(self) -> dict[str, Any]:
        c = self._controls
        return {
            "time_s": self.time_s, "Time": self.time_s,
            "x": self.x, "z": self.z, "heading": self.heading,
            "vx_mps": self.u, "vy_mps": self.v,
            "speed_kmh": math.hypot(self.u, self.v) * 3.6,
            "steering_angle_deg": c["steer_deg"],
            "throttle_pct": c["throttle"] * 100,
            "brake_pct": c["brake"] * 100, "clutch_pct": 0.0,
            "gear": c["gear"], "ready": c["enabled"], "mode": "bicycle",
            "yaw_rate": self.yaw_rate,
            "position_ac_world_x_m": self.x, "position_ac_world_y_m": 0.0,
            "position_ac_world_z_m": self.z,
            "acceleration_body_x_g": self.ax / GRAVITY,
            "acceleration_body_y_g": self.ay / GRAVITY,
            "acceleration_body_z_g": 0.0,
            "front_lateral_force_n": self.front_lateral_force_n,
            "rear_lateral_force_n": self.rear_lateral_force_n,
            "longitudinal_force_n": self.longitudinal_force_n,
            "wheel_longitudinal_force_n": self.wheel_longitudinal_force_n,
            "wheel_lateral_force_n": self.wheel_lateral_force_n,
            "wheel_load_n": self.wheel_load_n,
            "tyre_temperature_c": self.temperature_c,
            "ambient_temperature_c": self.ambient_temperature_c,
            "road_temperature_c": self.road_temperature_c,
            "track_grip": self.track_grip,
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
