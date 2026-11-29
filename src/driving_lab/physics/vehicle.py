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

from driving_lab.physics.suspension import AxleSuspension, SuspensionDynamics
from driving_lab.physics.tyre_condition import TreadRing, TyreCondition
from driving_lab.physics.tyre_model import AxleTyre, sample, wheel_angles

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

    def forces(self, u, v, yaw_rate, density=AIR_DENSITY):
        # Local flow at the fin includes the motion produced by body rotation.
        u -= yaw_rate*self.left_m
        v += yaw_rate*self.forward_m
        speed = math.hypot(u, v)
        lift_area, drag_area = sample(self.curve, math.degrees(math.atan2(v, u)))
        # Forward-facing foil lookup tables stop generating lift in reversed flow.
        if u <= 0:
            lift_area = 0.
        scale = .5*density*speed
        return -scale*(u*drag_area + v*lift_area), scale*(u*lift_area - v*drag_area)


@dataclass(frozen=True)
class AeroYawMap:
    """An individual mapped wing's speed-dependent areas and yaw corrections."""
    speed: tuple
    yaw: tuple
    enabled: tuple
    drag_point_m: tuple = (0., 0., 0.)

    @classmethod
    def from_config(cls, spec):
        if not isinstance(spec, Mapping):
            raise ValueError("Expected a wing yaw configuration object")
        try:
            curves = [tuple(tuple(float(x) for x in row) for row in spec[name])
                      for name in ("speed", "yaw")]
            enabled = tuple(spec.get("enabled", (True, True, True)))
            point = tuple(map(float, spec.get("drag_point_m", (0., 0., 0.))))
        except (TypeError, ValueError, KeyError) as error:
            raise ValueError("Invalid wing yaw map") from error
        for curve in curves:
            if (not curve or any(len(row) != 4 or not all(map(math.isfinite, row)) for row in curve)
                    or any(a[0] >= b[0] for a, b in zip(curve, curve[1:]))):
                raise ValueError("Invalid wing yaw map")
        if len(enabled) != 3 or not all(isinstance(x, bool) for x in enabled):
            raise ValueError("Expected three Boolean drag/front/rear yaw switches")
        if any(row[0] < 0 or row[1] < 0 for row in curves[0]) or any(row[2] < 0 for row in curves[1]):
            raise ValueError("Wing speed, drag area and drag multiplier must be nonnegative")
        if len(point) != 3 or not all(map(math.isfinite, point)):
            raise ValueError("Expected a finite left/up/forward drag point")
        return cls(*curves, enabled, point)

    def delta(self, speed, yaw, axial_fraction=1.):
        return self.response(speed, yaw, axial_fraction)[:3]

    def response(self, speed, yaw, axial_fraction):
        # Balance is an addition to the front fraction. Moving the pressure centre
        # transfers lift between axles without creating any net vertical force.
        drag, front, rear = sample(self.speed, speed)
        lift_mult, drag_mult, balance_shift = sample(self.yaw, yaw)
        transferred = (front + rear) * lift_mult * balance_shift
        return (drag * (drag_mult-1) if self.enabled[0] else 0.,
                front * (lift_mult-axial_fraction) + transferred if self.enabled[1] else 0.,
                rear * (lift_mult-axial_fraction) - transferred if self.enabled[2] else 0.,
                drag * drag_mult if self.enabled[0] else 0.)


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
    pitch_inertia_kgm2: float = 0.
    roll_inertia_kgm2: float = 0.
    front_suspension: AxleSuspension | None = None
    rear_suspension: AxleSuspension | None = None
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
    front_tyre_falloff_speed: float = -1.
    rear_tyre_falloff_speed: float = -1.
    front_tyre_dropoff_gain: float = 0.
    rear_tyre_dropoff_gain: float = 0.
    front_tyre_dropoff_exponent: float = 1.
    rear_tyre_dropoff_exponent: float = 1.
    front_tyre_flex_gain: float = 0.
    rear_tyre_flex_gain: float = 0.
    front_tyre_pressure_flex_gain: float = 0.
    rear_tyre_pressure_flex_gain: float = 0.
    front_tyre_combined_exponent: float = 2.
    rear_tyre_combined_exponent: float = 2.
    front_tyre_combined_shape: float = 0.
    rear_tyre_combined_shape: float = 0.
    front_tyre_combined_brake_mult: float = 1.
    rear_tyre_combined_brake_mult: float = 1.
    front_tyre_combined_load_gain: float = 0.
    rear_tyre_combined_load_gain: float = 0.
    tyre_surface_grip_temperature_fraction: float = .25
    front_tyre_cold_pressure_psi: float = 0.
    rear_tyre_cold_pressure_psi: float = 0.
    front_tyre_ideal_pressure_psi: float = 0.
    rear_tyre_ideal_pressure_psi: float = 0.
    front_tyre_pressure_loss_per_psi: float = 0.
    rear_tyre_pressure_loss_per_psi: float = 0.
    front_tyre_speed_sensitivity_s_per_m: float = 0.
    rear_tyre_speed_sensitivity_s_per_m: float = 0.
    front_tyre_tread_area_m2: float = 0.
    rear_tyre_tread_area_m2: float = 0.
    front_tyre_friction_heat: float = 0.
    rear_tyre_friction_heat: float = 0.
    front_tyre_core_rolling_heat: float = 0.
    rear_tyre_core_rolling_heat: float = 0.
    front_tyre_surface_rolling_heat: float = 0.
    rear_tyre_surface_rolling_heat: float = 0.
    front_tyre_cool_factor: float = 1.
    rear_tyre_cool_factor: float = 1.
    front_pressure_rolling_coefficient_per_psi: float = 0.
    rear_pressure_rolling_coefficient_per_psi: float = 0.
    front_rolling_speed_factor: float = 0.
    rear_rolling_speed_factor: float = 0.
    front_tyre_aligning_scale: float = 0.
    rear_tyre_aligning_scale: float = 0.
    front_static_camber_deg: float = 0.
    rear_static_camber_deg: float = 0.
    front_tyre_rate_n_per_m: float = 0.
    rear_tyre_rate_n_per_m: float = 0.
    front_tyre_pressure_spring_gain: float = 0.
    rear_tyre_pressure_spring_gain: float = 0.
    front_tyre_camber_gain: float = 0.
    rear_tyre_camber_gain: float = 0.
    front_tyre_radius_growth_m_per_rad_s: float = 0.
    rear_tyre_radius_growth_m_per_rad_s: float = 0.
    front_tyre_cx_mult: float = 1.
    rear_tyre_cx_mult: float = 1.
    front_tyre_brake_dx_mod: float = 0.
    rear_tyre_brake_dx_mod: float = 0.
    steering_camber_curve: tuple = ()
    steering_curve: tuple = ()
    aero_speed_curve: tuple = ()
    aero_fins: tuple = ()
    aero_yaw_maps: tuple = ()
    front_tyre_curve_x: tuple = ()
    front_tyre_curve_y: tuple = ()
    rear_tyre_curve_x: tuple = ()
    rear_tyre_curve_y: tuple = ()
    front_tyre_camber_curve: tuple = ()
    rear_tyre_camber_curve: tuple = ()
    tyre_compound_short_name: str = ""
    tyre_wear_use_load: float = 0.
    tyre_camber_temperature_spread: float = 1.
    front_tyre_wear_curve: tuple = ()
    rear_tyre_wear_curve: tuple = ()
    front_tyre_surface_transfer: float = -1.
    rear_tyre_surface_transfer: float = -1.
    front_tyre_core_transfer: float = 0.
    rear_tyre_core_transfer: float = 0.
    front_tyre_internal_core_transfer: float = 0.
    rear_tyre_internal_core_transfer: float = 0.
    front_tyre_patch_transfer: float = 0.
    rear_tyre_patch_transfer: float = 0.
    front_tyre_temp_curve: tuple = ()
    rear_tyre_temp_curve: tuple = ()

    def aero_areas(self, speed_kmh, wind_yaw_deg, axial_fraction=1.):
        return self.aero_response(speed_kmh, wind_yaw_deg, axial_fraction)[:3]

    def aero_response(self, speed_kmh, wind_yaw_deg, axial_fraction):
        """Effective areas relative to horizontal airspeed dynamic pressure.

        Conventional downforce uses the wind along the car. A mapped wing
        already accounts for incidence through its yaw reduction curve.
        """
        drag, front, rear = (sample(self.aero_speed_curve, speed_kmh) if self.aero_speed_curve else
                             (self.drag_area_m2, self.front_lift_area_m2, self.rear_lift_area_m2))
        front *= axial_fraction
        rear *= axial_fraction
        left = up = forward = 0.
        for wing in self.aero_yaw_maps:
            d, f, r, mapped_drag = wing.response(speed_kmh, wind_yaw_deg, axial_fraction)
            x, y, z = wing.drag_point_m
            left += x * mapped_drag
            up += y * mapped_drag
            forward += z * mapped_drag
            drag += d
            front += f
            rear += r
        return max(0., drag), front, rear, left, up, forward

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
                if key == "tyre_compound_short_name":
                    if not isinstance(value, str):
                        raise ValueError("Expected a compound name")
                    values[key] = value
                elif key in ("front_suspension","rear_suspension"):
                    values[key] = None if value is None else AxleSuspension.from_config(value)
                elif key == "aero_yaw_maps":
                    if not isinstance(value, (list, tuple)):
                        raise ValueError("Expected a list of wind yaw maps")
                    values[key] = tuple(AeroYawMap.from_config(spec) for spec in value)
                elif key == "aero_fins":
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
            if key in ("aero_fins", "aero_yaw_maps", "front_suspension", "rear_suspension", "tyre_compound_short_name"):
                continue  # Nested aerodynamic configurations were checked on input.
            if isinstance(value, tuple):
                columns = {"steering_curve": 3, "steering_camber_curve": 3, "aero_speed_curve": 4}.get(key, 2)
                if any(len(row) != columns or not all(map(math.isfinite, row)) for row in value):
                    raise ValueError(f"Invalid table row in {key}")
                if any(a[0] >= b[0] for a, b in zip(value, value[1:])):
                    raise ValueError(f"Unordered table: {key}")
                if "tyre" in key and any(row[1] < 0 for row in value):
                    raise ValueError(f"Negative tyre grip in {key}")
                if key in ("steering_curve", "steering_camber_curve") and any(abs(v) >= math.pi/2 for row in value for v in row[1:]):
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
        for key in ("cg_height_m", "pitch_inertia_kgm2", "roll_inertia_kgm2", "friction_coefficient", "drive_force_n",
                    "brake_force_n", "drag_area_m2", "rolling_resistance_coefficient",
                    "cooling_rate_per_s", "road_heat_transfer_per_s"):
            if getattr(self, key) < 0:
                raise ValueError(f"{key} must be non-negative")
        if self.front_roll_fraction != -1 and not 0 <= self.front_roll_fraction <= 1:
            raise ValueError("Expected front roll fraction in [0, 1], or -1 for static distribution")
        if self.tyre_wear_use_load not in (0., 1.) or self.tyre_camber_temperature_spread < 0:
            raise ValueError("Invalid load-dependent wear or camber temperature spread")
        if not 0 <= self.tyre_surface_grip_temperature_fraction <= 1:
            raise ValueError("Expected surface temperature fraction in [0, 1]")
        for axle in ("front", "rear"):
            transfer = getattr(self, f"{axle}_tyre_surface_transfer")
            curve = getattr(self, f"{axle}_tyre_wear_curve")
            if transfer != -1 and transfer < 0 or curve and (curve[0][0] < 0 or curve[-1][0] <= 0):
                raise ValueError("Invalid tread exchange rate or virtual distance range")
            falloff = getattr(self, f"{axle}_tyre_falloff_speed")
            if falloff < 0 and falloff != -1:
                raise ValueError("Tyre falloff speed must be nonnegative or unset")
            if min(getattr(self, f"{axle}_tyre_combined_exponent"),
                   getattr(self, f"{axle}_tyre_combined_brake_mult")) <= 0:
                raise ValueError("Combined-slip exponents and multipliers must be positive")
            if abs(getattr(self, f"{axle}_static_camber_deg")) >= 90 or getattr(self, f"{axle}_tyre_brake_dx_mod") <= -1:
                raise ValueError("Invalid static camber or braking grip")
            for key in ("tyre_cx_mult", "track_m", "wheel_radius_m", "tyre_load_exp_x", "tyre_load_exp_y"):
                if getattr(self, f"{axle}_{key}") <= 0:
                    raise ValueError(f"{axle}_{key} must be positive")
            for key in ("tyre_core_transfer", "tyre_internal_core_transfer", "tyre_patch_transfer", "tyre_dropoff_gain", "tyre_flex_gain", "tyre_pressure_flex_gain", "tyre_dropoff_exponent",
                        "tyre_aligning_scale", "tyre_tread_area_m2", "tyre_friction_heat", "tyre_core_rolling_heat",
                        "pressure_rolling_coefficient_per_psi", "tyre_surface_rolling_heat", "tyre_cool_factor", "rolling_speed_factor", "wheel_inertia_kgm2", "tyre_reference_load_n", "tyre_mu_x", "tyre_mu_y",
                        "tyre_rate_n_per_m", "tyre_pressure_spring_gain", "tyre_radius_growth_m_per_rad_s",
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
        self.tyre_conditions = tuple(TyreCondition(p, axle, tyre) for axle, tyre in
                                     zip(("front", "rear"), self.tyres))
        self.tyre_wear_rate = 1.
        self.air_density = AIR_DENSITY
        self.wind_world_mps = (0., 0.)
        self.suspension = None
        if (p.front_suspension and p.rear_suspension and min(
                p.front_tyre_rate_n_per_m,p.rear_tyre_rate_n_per_m)>0):
            self.suspension = SuspensionDynamics(p)
        self.road_heights = None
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
                "Vertical dynamics require wheel/tyre spring data; unsupported cars use quasi-static wheel loads.",
                "Contact-patch forces use an approximate combined-slip law. Unspecified wheel inertia uses ideal rolling.",
                "Tread heating, local hot spots and load-sensitive abrasion approximate compound behaviour. Graining, blistering and punctures are not modeled.",
            ],
        }
        self.reset(0.0, 0.0, 0.0)

    def reset(self, x: float = 0.0, z: float = 0.0,
              heading: float = 0.0) -> dict[str, Any]:
        values = (x, z, heading, self.track_grip, self.ambient_temperature_c,
                  self.road_temperature_c, self.blankets_temperature_c, self.air_density, self.tyre_wear_rate, *self.wind_world_mps)
        if not all(math.isfinite(float(v)) for v in values):
            raise ValueError("Pose, grip and environment must be finite")
        if self.air_density <= 0 or len(self.wind_world_mps) != 2:
            raise ValueError("Expected positive air density and a horizontal world wind vector")
        if self.tyre_wear_rate < 0:
            raise ValueError("Tyre wear rate must be nonnegative")
        if self.track_grip < 0:
            raise ValueError("track_grip must be non-negative")
        if min(self.ambient_temperature_c, self.road_temperature_c,
               self.blankets_temperature_c) <= -273.15:
            raise ValueError("Temperature must be above absolute zero")
        self.x, self.z, self.heading = float(x), float(z), float(heading)
        self.time_s = self.u = self.v = self.yaw_rate = 0.0
        self.ax = self.ay = 0.0
        if self.suspension:
            self.suspension.ready = False
        self.road_heights = None
        self.surface_grip = (1.,) * 4
        self.road_gradient = (0., 0.)
        self.surface_normals = None
        self.temperature_c = float(self.blankets_temperature_c)
        self.tyre_temperatures_c = [self.temperature_c] * 4
        self.tyre_surface_temperatures_c = [self.temperature_c] * 4
        self.tyre_virtual_km = [0.] * 4
        self.tyre_shoulder_split_c = [0.] * 4
        self.tyre_shoulder_crown_c = [0.] * 4
        self.tyre_rings = [TreadRing() for _ in range(4)]
        self.wheel_pressure_psi = [tyre.pressure(self.temperature_c,self.ambient_temperature_c,self.air_density)
                                   for tyre in self.tyres for _ in range(2)]
        self.wheel_camber_rad = self.camber_angles(0.)
        self.wheel_aligning_torque_nm = [0.] * 4
        self.wheel_normalized_slip = [0.] * 4
        self.wheel_steer_rad = (0.,) * 4
        self.wheel_slip_angle_rad = [0.] * 4
        self.wheel_slip_ratio = [0.] * 4
        self.wheel_angular_speed_rad_s = [0.] * 4
        self.wheel_rotation_rad = [0.] * 4
        self.brake_reaction = [0.] * 4
        self.spin_axes = ((0., 1.),) * 4
        self.spin_pitch_transfer = self.spin_roll_transfer = 0.
        self.front_lateral_force_n = self.rear_lateral_force_n = 0.0
        self.longitudinal_force_n = 0.0
        self.wheel_longitudinal_force_n = self.wheel_lateral_force_n = (0.,) * 4
        front = 0.5 * self.parameters.mass_kg * GRAVITY * self.parameters.front_weight_fraction
        rear = 0.5 * self.parameters.mass_kg * GRAVITY - front
        self.wheel_load_n = (front, front, rear, rear)
        self.wheel_loaded_radius_m = [self.tyres[i//2].loaded_radius(r, self.wheel_load_n[i],
                                      self.wheel_pressure_psi[i]) for i, r in enumerate(self.radii)]
        self.wheel_rolling_radius_m = list(self.radii)
        self._controls = dict(steer_deg=0.0, throttle=0.0, brake=0.0,
                              gear=1, enabled=True)
        self.model_info["track_grip"] = self.track_grip
        return self.snapshot()

    @property
    def state(self) -> dict[str, Any]:
        return self.snapshot()

    def close(self) -> None:
        """The independent model owns no external resources."""

    def camber_angles(self, steer):
        p = self.parameters
        front = (sample(p.steering_camber_curve, steer) if p.steering_camber_curve else
                 (math.radians(p.front_static_camber_deg),) * 2)
        return (*front, math.radians(p.rear_static_camber_deg), math.radians(p.rear_static_camber_deg))

    def contact_camber(self, steer_basis):
        """Project each spindle on its patch normal, including the camber gain in jounce."""
        vertical = self.suspension
        if self.surface_normals is None or vertical is None or not vertical.ready:
            return self.wheel_camber_rad
        sh, ch = math.sin(self.heading), math.cos(self.heading)
        sp, cp = math.sin(vertical.pitch_rad), math.cos(vertical.pitch_rad)
        sr, cr = math.sin(vertical.roll_rad), math.cos(vertical.roll_rad)
        angles = []
        for i, ((nx, ny, nz), (sa, ca)) in enumerate(zip(self.surface_normals, steer_basis)):
            left = ch*nx - sh*nz
            forward = sh*nx + ch*nz
            upright = cp*ny - sp*forward
            side_dot = ca*(cr*left + sr*upright) - sa*(sp*ny + cp*forward)
            up_dot = cr*upright - sr*left
            travel = vertical.static_travel[i] + vertical.travel_m[i]
            tilt = self.wheel_camber_rad[i] + vertical.corners[i].camber_per_m*travel
            outside = 1. if i % 2 == 0 else -1.
            proj = math.sin(tilt)*up_dot - outside*math.cos(tilt)*side_dot
            angles.append(math.asin(clamp(proj, -1., 1.)))
        return tuple(angles)

    def road_wheel_angles(self, steer_deg):
        return wheel_angles(self.parameters, clamp(steer_deg, -self.steer_lock, self.steer_lock),
                            self.tracks[0])

    def set_road_heights(self, heights):
        """Next tick's four wheel-contact world heights in FL, FR, RL, RR order."""
        if self.suspension is None:
            return {}
        if len(heights)!=4 or not all(map(math.isfinite,heights)):
            raise ValueError("Expected four finite road heights")
        self.road_heights = tuple(map(float,heights))
        if not self.suspension.ready:
            self.suspension.set_pressure(self.wheel_pressure_psi)
            self.suspension.initialize(self.road_heights)
            self.wheel_load_n = self.suspension.loads
            return self.suspension.snapshot()
        return {}

    def _integrate(self, h, steer_basis, drive_forces, brake, radii, tracks, road=None):
        p = self.parameters
        speed = math.hypot(self.u, self.v)
        wind_x, wind_z = self.wind_world_mps
        sn, cs = math.sin(self.heading), math.cos(self.heading)
        air_u = self.u - wind_x*sn - wind_z*cs
        air_v = self.v - wind_x*cs + wind_z*sn
        air_speed = math.hypot(air_u, air_v)
        wind_yaw = math.degrees(math.atan2(air_v, air_u)) if p.aero_yaw_maps else 0.
        axial_fraction = (air_u / air_speed)**2 if air_speed else 1.
        drag_area, lift_front, lift_rear, drag_left, drag_up, drag_forward = p.aero_response(
            3.6 * air_speed, wind_yaw, axial_fraction)
        q = .5 * self.air_density * air_speed**2
        grade, crossfall = self.road_gradient
        weight = p.mass_kg * GRAVITY / math.sqrt(1 + grade**2 + crossfall**2)
        flow = .5 * self.air_density * air_speed
        drag = drag_area * flow
        net_fx = -drag*air_u - weight*grade
        net_fy = -drag*air_v - weight*crossfall
        moment_z = flow * (drag_left*air_u - drag_forward*air_v)
        # Only forces with a lever arm about the CG transfer load. Gravity and
        # drag applied at the CG can accelerate the car without pitching it.
        pitch_transfer = p.cg_height_m * sum(self.wheel_longitudinal_force_n) + self.spin_pitch_transfer
        roll_transfer = p.cg_height_m * sum(self.wheel_lateral_force_n) + self.spin_roll_transfer
        pitch_transfer += flow * air_u * drag_up
        roll_transfer += flow * air_v * drag_up
        for fin in p.aero_fins:
            fx, fy = fin.forces(air_u, air_v, self.yaw_rate, self.air_density)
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
        if road is not None:
            jounce = self.suspension.jounce_forces(self.wheel_longitudinal_force_n,
                                                  self.wheel_lateral_force_n, self.brake_reaction)
            self.wheel_load_n = self.suspension.step(h, road, self.wheel_load_n, jounce)
        contact_x, contact_y = [], []
        spin_pitch_transfer = spin_roll_transfer = previous_left = previous_forward = 0.
        for i, ((sa, ca), radius, drive, load) in enumerate(zip(steer_basis, radii, drive_forces, self.wheel_load_n)):
            axle = i//2
            tyre = self.tyres[axle]
            condition = self.tyre_conditions[axle]
            x = p.wheelbase_m * ((1-axle) - p.front_weight_fraction)
            y = (.5 if i%2 == 0 else -.5) * tracks[axle] - p.cg_offset_left_m
            longitudinal, lateral = self.u - y*self.yaw_rate, self.v + x*self.yaw_rate
            roll = ca*longitudinal + sa*lateral
            side = -sa*longitudinal + ca*lateral
            temperature = self.tyre_temperatures_c[i]
            pressure = tyre.pressure(temperature, self.ambient_temperature_c, self.air_density)
            self.wheel_pressure_psi[i] = pressure
            old_spin = self.wheel_angular_speed_rad_s[i]
            growth = tyre.radius_growth * abs(old_spin)
            free_radius = radius + growth
            slip_speed = math.hypot(old_spin*free_radius - roll, side)
            rotation = self.wheel_rotation_rad[i]
            grip_temp = self.practical_temperature(i)
            wear_grip = condition.wear_grip(self.tyre_virtual_km[i])
            cap_x, cap_y = tyre.capacities(load, grip_temp, self.track_grip*self.surface_grip[i]*wear_grip,
                                           speed=slip_speed, pressure=pressure)
            peak_tangent = tyre.peak_tangent(load, pressure)
            # Regularize slip at walking speed. The transient compliance includes
            # the yaw inertia seen at the contact and remains stable at standstill.
            lever = x*ca + y*sa
            stiffness = 3*cap_y/peak_tangent if peak_tangent else tyre.stiffness
            low_speed = max(.5, 4*h*stiffness*(1/p.mass_kg + lever**2/p.yaw_inertia_kgm2))
            slip = -math.atan2(side, max(abs(roll), low_speed))
            gain = 1.
            if tyre.relaxation > 0:
                gain = -math.expm1(-max(1., abs(roll))*h / tyre.relaxation)
                slip = self.wheel_slip_angle_rad[i] + gain * (slip - self.wheel_slip_angle_rad[i])
            self.wheel_slip_angle_rad[i] = slip
            # Camber thrust acts immediately, separately from the relaxed slip angle.
            camber = self.wheel_camber_rad[i] * (1 if i % 2 == 0 else -1)
            tangent = math.tan(slip) + tyre.camber_gain * math.sin(camber) * min(1., abs(roll))
            if tyre.camber_curve:
                # The loaded side of a tilted contact patch swaps on reversal of
                # lateral thrust. Camber is already expressed in the car-left frame.
                signed_inclination = -math.copysign(1., tangent) * math.degrees(camber)
                cap_y *= sample(tyre.camber_curve, signed_inclination)[0]
            bias = p.brake_front_fraction if axle == 0 else 1-p.brake_front_fraction
            # The circumference determines tread speed and slip. Radial deflection
            # shortens the lever through which the same patch force spins the hub.
            self.wheel_rolling_radius_m[i] = free_radius
            loaded_radius = tyre.loaded_radius(radius, load, pressure)
            self.wheel_loaded_radius_m[i] = loaded_radius
            arm = loaded_radius + growth
            drive *= radius / free_radius
            pressure_loss = max(0., tyre.ideal_pressure-pressure) if tyre.cold_pressure else 0.
            rolling_loss = load * (p.rolling_resistance_coefficient + tyre.rolling_speed_factor * roll**2
                                   + tyre.pressure_rolling_coefficient_per_psi * pressure_loss)
            resistance = (.5 * p.brake_force_n * brake * bias * radius + rolling_loss*arm) / free_radius
            fx, fy, spin = tyre.contact(old_spin, roll, free_radius, drive, resistance,
                                       cap_x, cap_y, tangent, h, arm=arm, peak_tangent=peak_tangent, load=load,
                                       previous_slip=self.wheel_slip_ratio[i], slip_gain=gain)
            radius = free_radius
            self.wheel_angular_speed_rad_s[i] = spin
            old_sa, old_ca = self.spin_axes[i]
            inertia = tyre.inertia
            previous_left += old_ca*inertia*old_spin
            previous_forward -= old_sa*inertia*old_spin
            spin_pitch_transfer += inertia*(ca*spin-old_ca*old_spin)/h
            spin_roll_transfer += inertia*(sa*spin-old_sa*old_spin)/h
            # Outboard brakes react at the upright. When fully locked, only the
            # torque actually required to hold it acts on the suspension.
            brake_limit = .5*p.brake_force_n*brake*bias*radii[i]
            torque = drive*free_radius - fx*arm + tyre.inertia*(old_spin-spin)/h
            self.brake_reaction[i] = clamp(torque, -brake_limit, brake_limit)
            self.wheel_rotation_rad[i] += .5 * (old_spin + spin) * h
            rolling_slip = (spin*radius-roll)/max(abs(roll), 1.)
            if tyre.inertia and peak_tangent and cap_x and cap_y:
                self.wheel_slip_ratio[i] += gain * (rolling_slip - self.wheel_slip_ratio[i])
            else:
                self.wheel_slip_ratio[i] = rolling_slip
            if peak_tangent:
                self.wheel_normalized_slip[i] = math.hypot(self.wheel_slip_ratio[i]*tyre.cx_mult,
                                                          tangent) / peak_tangent
            else:
                # The untabulated contact law reaches its longitudinal capacity
                # at 10% slip; report lateral demand against its own stiffness.
                lateral_demand = tyre.stiffness * slip / cap_y if cap_y > 0 else 0.
                self.wheel_normalized_slip[i] = math.hypot(self.wheel_slip_ratio[i]/.10, lateral_demand)
            aligning = tyre.aligning_torque(fy, roll, self.radii[i], self.wheel_loaded_radius_m[i],
                                             self.wheel_normalized_slip[i])
            self.wheel_aligning_torque_nm[i] = aligning
            moment_z += aligning
            body_x, body_y = ca*fx - sa*fy, sa*fx + ca*fy
            contact_x.append(body_x)
            contact_y.append(body_y)
            net_fx += body_x
            net_fy += body_y
            moment_z += x*body_y - y*body_x
            temp = self.tyre_temperatures_c[i]
            heat = abs(fx * (spin*radius-roll)) + abs(fy*side)
            slip_speed = math.hypot(spin*radius-roll, side)
            self.tyre_virtual_km[i] += condition.wear_increment(slip_speed, load, h, self.tyre_wear_rate)
            if condition.thermal_table:
                surface, core, heat_gain, cooling = condition.temperatures(
                    self.tyre_surface_temperatures_c[i], temp, self.ambient_temperature_c,
                    self.road_temperature_c, speed, heat, abs(spin*radius)*rolling_loss, load > 0, h)
                self.tyre_surface_temperatures_c[i], self.tyre_temperatures_c[i] = surface, core
                self.tyre_shoulder_split_c[i], self.tyre_shoulder_crown_c[i] = condition.bands(
                    self.tyre_shoulder_split_c[i], self.tyre_shoulder_crown_c[i],
                    heat_gain, cooling, pressure, camber, h)
                self.tyre_rings[i].advance(rotation, self.wheel_rotation_rad[i]-rotation, heat_gain, cooling, h)
            elif tyre.area:
                surface = self.tyre_surface_temperatures_c[i]
                surface, core = tyre.temperatures(surface, temp, self.ambient_temperature_c,
                                                  self.road_temperature_c, speed, heat,
                                                  abs(roll)*rolling_loss, load > 0, h)
                self.tyre_surface_temperatures_c[i], self.tyre_temperatures_c[i] = surface, core
            else:
                self.tyre_temperatures_c[i] += h * (p.heat_loss_fraction*heat/p.tyre_heat_capacity_j_per_k
                    - p.cooling_rate_per_s*(temp-self.ambient_temperature_c)
                    - p.road_heat_transfer_per_s*(temp-self.road_temperature_c))
                self.tyre_surface_temperatures_c[i] = self.tyre_temperatures_c[i]
        # Changing the spin magnitude or the spindle direction takes angular
        # momentum from the chassis. Include the inertial derivative on the
        # rotating vehicle axes, using the same step as the tyre contact force.
        self.spin_pitch_transfer = spin_pitch_transfer + self.yaw_rate*previous_forward
        self.spin_roll_transfer = spin_roll_transfer + self.yaw_rate*previous_left
        self.spin_axes = steer_basis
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
             wheel_radii=None, wheel_tracks=None, floor_contact=None) -> dict[str, Any]:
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
        self.wheel_camber_rad = self.camber_angles(steer)
        self.wheel_steer_rad = wheel_angles(self.parameters, steer, tracks[0])
        steer_basis = tuple((math.sin(angle), math.cos(angle)) for angle in self.wheel_steer_rad)
        self.wheel_camber_rad = self.contact_camber(steer_basis)
        substeps = max(1, math.ceil(self.dt / .002))
        h = self.dt/substeps
        road = None
        if self.road_heights is not None:
            self.suspension.set_pressure(self.wheel_pressure_psi)
            start = self.suspension.road
            initial_dz = self.suspension.body_vertical_velocity_mps
        self.ground_hit = None
        for j in range(1,substeps+1):
            if self.road_heights is not None:
                road = tuple(a+(b-a)*j/substeps for a,b in zip(start,self.road_heights))
            self._integrate(h, steer_basis, drive_forces, stop, radii, tracks, road)
            if floor_contact is not None:
                impact = floor_contact(self)
                if impact is not None:
                    self.ground_hit = max(self.ground_hit or 0., impact)
        if road is not None:
            self.suspension.vertical_acceleration = (self.suspension.body_vertical_velocity_mps-initial_dz)/self.dt
        self.time_s += self.dt
        return self.snapshot()

    def practical_temperature(self, i):
        core = self.tyre_temperatures_c[i]
        patch = self.tyre_surface_temperatures_c[i] + self.tyre_rings[i].at(self.wheel_rotation_rad[i])
        return core + self.parameters.tyre_surface_grip_temperature_fraction*(patch-core)

    def snapshot(self) -> dict[str, Any]:
        c = self._controls
        p = self.parameters
        dx, dz = p.cg_plan_offset(self.heading)
        corners = (self.tyre_conditions[0],)*2 + (self.tyre_conditions[1],)*2
        practical = tuple(self.practical_temperature(i) for i in range(4))
        middle = tuple(mean - 2./3.*crown for mean, crown in
                       zip(self.tyre_surface_temperatures_c, self.tyre_shoulder_crown_c))
        shoulders = tuple(mid+crown for mid, crown in zip(middle, self.tyre_shoulder_crown_c))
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
            "wheel_steer_rad": self.wheel_steer_rad, "wheel_camber_rad": self.wheel_camber_rad,
            "wheel_loaded_radius_m": tuple(self.wheel_loaded_radius_m),
            "wheel_rolling_radius_m": tuple(self.wheel_rolling_radius_m), "wheel_radius_m": self.radii,
            "wheel_static_pressure_psi": tuple(tyre.cold_pressure for tyre in self.tyres for _ in range(2)),
            "wheel_normalized_slip": tuple(self.wheel_normalized_slip),
            "wheel_aligning_torque_nm": tuple(self.wheel_aligning_torque_nm),
            "wheel_slip_angle_rad": tuple(self.wheel_slip_angle_rad),
            "wheel_slip_ratio": tuple(self.wheel_slip_ratio),
            "wheel_angular_speed_rad_s": tuple(self.wheel_angular_speed_rad_s),
            "wheel_rotation_rad": tuple(self.wheel_rotation_rad),
            "wheel_temperature_c": tuple(self.tyre_temperatures_c),
            "wheel_surface_temperature_c": tuple(self.tyre_surface_temperatures_c),
            "wheel_inside_temperature_c": tuple(t+d for t,d in zip(shoulders, self.tyre_shoulder_split_c)),
            "wheel_middle_temperature_c": middle,
            "wheel_outside_temperature_c": tuple(t-d for t,d in zip(shoulders, self.tyre_shoulder_split_c)),
            "wheel_practical_temperature_c": practical,
            "wheel_temperature_grip": tuple(sample(c.tyre.temp_curve, t)[0] if c.tyre.temp_curve else 1.
                                            for c,t in zip(corners, practical)),
            "wheel_optimal_temperature_c": tuple(c.optimum for c in corners),
            "wheel_temperature_window_c": tuple(c.window for c in corners),
            "wheel_optimal_pressure_psi": tuple(c.tyre.ideal_pressure for c in corners),
            "wheel_virtual_km": tuple(self.tyre_virtual_km),
            "wheel_wear_available": tuple(bool(c.wear_limit) for c in corners),
            "wheel_wear_fraction": tuple(min(1., km/c.wear_limit) if c.wear_limit else 0.
                                         for c, km in zip(corners, self.tyre_virtual_km)),
            "wheel_wear_grip": tuple(c.wear_grip(km) for c, km in zip(corners, self.tyre_virtual_km)),
            "tyre_compound_short_name": p.tyre_compound_short_name,
            "wheel_pressure_psi": tuple(self.wheel_pressure_psi),
            "tyre_temperature_c": self.temperature_c,
            "ambient_temperature_c": self.ambient_temperature_c,
            "road_temperature_c": self.road_temperature_c,
            "air_density_kg_m3": self.air_density, "wind_world_mps": self.wind_world_mps,
            "track_grip": self.track_grip,
            "surface_grip": self.surface_grip, "road_gradient": self.road_gradient,
            "telemetry": {},
            **(self.suspension.snapshot() if self.suspension and self.suspension.ready else
               {"suspension_active": False}),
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
