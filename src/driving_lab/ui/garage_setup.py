"""Translate supported vehicle data and garage adjustments into native physics parameters."""

from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import tempfile

from driving_lab.physics.ac_parameters import aero_data, axle_data, linkage_curve, mass_properties, scalar, suspension_data
from driving_lab.physics.vehicle import Parameters


def read_ini(path):
    """Read AC's numeric INI files, including un-commented slash separator lines."""
    result = {}
    try:
        stream = path.open(encoding="utf-8-sig", errors="replace")
    except FileNotFoundError:
        return result
    with stream:
        section = {}
        for line in stream:
            line = line.split(";", 1)[0].split("//", 1)[0].split("#", 1)[0].strip()
            if line.startswith("[") and line.endswith("]"):
                section = result.setdefault(line[1:-1].strip().upper(), {})
            elif "=" in line:
                key, value = line.split("=", 1)
                section[key.strip().upper()] = value.strip()
    return result


def vehicle_configuration(car_dir, config=None):
    """Read supported fields from an unpacked vehicle. Explicit JSON fields take precedence."""
    if isinstance(config, (str, Path)):
        config = json.loads(Path(config).read_text(encoding="utf-8-sig"))
    explicit = {} if config is None else config
    Parameters.from_config(explicit)
    if car_dir is None:
        return dict(explicit)
    data = Path(car_dir) / "data"
    car = read_ini(data / "car.ini")
    suspensions = read_ini(data / "suspensions.ini")
    suspension = suspensions.get("BASIC", {})
    tyres = read_ini(data / "tyres.ini")
    brakes = read_ini(data / "brakes.ini").get("DATA", {})
    transmission = read_ini(data / "drivetrain.ini")
    model = {}
    for key, value, low, high in (
        ("mass_kg", scalar(car.get("BASIC", {}), "TOTALMASS"), 0, math.inf),
        ("wheelbase_m", scalar(suspension, "WHEELBASE"), 0, math.inf),
        ("front_weight_fraction", scalar(suspension, "CG_LOCATION"), 0, 1),
    ):
        if value is not None and low < value < high:
            model[key] = value
    bias = scalar(brakes, "FRONT_SHARE")
    if bias is not None and 0 <= bias <= 1:
        model["brake_front_fraction"] = bias
    drive_type = transmission.get("TRACTION", {}).get("TYPE", "").upper()
    if drive_type in ("FWD", "RWD"):
        model["drive_front_fraction"] = float(drive_type == "FWD")
    elif drive_type == "AWD":
        front = scalar(transmission.get("AWD", {}), "FRONT_SHARE")
        if front is not None and 0 <= front <= 100:
            model["drive_front_fraction"] = front / 100 if front > 1 else front
    axle_data(model, data, tyres, suspensions)
    mass_properties(model, car, suspensions)
    suspension_data(model, data, suspensions, tyres, read_ini(data/"dampers.ini"), read_ini(data/"setup.ini"), car)
    aero_data(model, data, read_ini(data / "aero.ini"), car, suspensions)
    max_torque = scalar(brakes, "MAX_TORQUE")
    if max_torque is not None and max_torque >= 0:
        merged = model | explicit
        front = float(merged.get("front_wheel_radius_m", Parameters.front_wheel_radius_m))
        rear = float(merged.get("rear_wheel_radius_m", Parameters.rear_wheel_radius_m))
        share = float(merged.get("brake_front_fraction", Parameters.brake_front_fraction))
        # AC assigns MAX_TORQUE * axle share to each of the two wheels.
        model["brake_force_n"] = 2 * max_torque * (share/front + (1-share)/rear)
    controls = car.get("CONTROLS", {})
    lock = scalar(controls, "STEER_LOCK")
    ratio = scalar(controls, "STEER_RATIO")
    if lock is not None and lock > 0:
        model["steering_lock_deg"] = lock
    if ratio and ratio > 0 and lock and 0 < lock / ratio < 80:
        model["steering_ratio"] = ratio
    if not any(key in explicit for key in ("steering_lock_deg", "steering_ratio", "steering_curve")):
        model.update(linkage_curve(controls, suspensions.get("FRONT", {})))
    if "front_static_camber_deg" in explicit and "steering_camber_curve" in model:
        shift = math.radians(float(explicit["front_static_camber_deg"]) - model.get("front_static_camber_deg", 0.))
        model["steering_camber_curve"] = [(angle, left + shift, right + shift)
                                          for angle, left, right in model["steering_camber_curve"]]
    # A rack-only mod may expose a placeholder ratio even with missing hardpoints.
    if ("steering_ratio" not in model and "steering_ratio" not in explicit
            and model.get("steering_lock_deg", 0) / Parameters.steering_ratio >= 80):
        model.pop("steering_lock_deg", None)
    # Tabulated source data usually takes priority over scalar defaults. A
    # scalar explicitly selected in vehicle.json overrides the imported table.
    for axle in ("front", "rear"):
        if any(key in explicit for key in ("tyre_heat_capacity_j_per_k", "heat_loss_fraction",
                                           "cooling_rate_per_s", "road_heat_transfer_per_s")):
            model.pop(axle + "_tyre_tread_area_m2", None)
        if "cornering_stiffness_" + axle + "_n_per_rad" in explicit:
            model.pop(axle + "_tyre_peak_angle_deg", None)
        for axis in ("x", "y"):
            mu = f"{axle}_tyre_mu_{axis}"
            if "friction_coefficient" in explicit or mu in explicit:
                model.pop(f"{axle}_tyre_curve_{axis}", None)
            if "friction_coefficient" in explicit:
                model.pop(mu, None)
    if "aero_yaw_maps" in model and "aero_yaw_maps" not in explicit:
        # A user-supplied absolute area overrides the yaw response on that axis.
        if "aero_speed_curve" in explicit:
            model.pop("aero_yaw_maps")
        else:
            area_fields = ("drag_area_m2", "front_lift_area_m2", "rear_lift_area_m2")
            for wing in model["aero_yaw_maps"]:
                wing["enabled"] = [key not in explicit for key in area_fields]
    if model.get("aero_speed_curve") and "aero_speed_curve" not in explicit:
        fields = ("drag_area_m2", "front_lift_area_m2", "rear_lift_area_m2")
        model["aero_speed_curve"] = [
            (row[0], *(float(explicit.get(key, value)) for key, value in zip(fields, row[1:])))
            for row in model["aero_speed_curve"]]
    model.update(explicit)
    Parameters.from_config(model)
    return model


@dataclass(frozen=True)
class Adjustment:
    key: str
    label: str
    low: float
    high: float
    step: float
    default: float

    def validate(self, value):
        try:
            value = float(value)
        except (TypeError, ValueError):
            raise ValueError(f"{self.label}需要一个数值") from None
        if math.isfinite(value) and self.low <= value <= self.high:
            ticks = (value - self.low) / self.step
            if math.isclose(ticks, round(ticks), rel_tol=0, abs_tol=1e-6):
                return value
        raise ValueError(f"{self.label}须在 {self.low:g}–{self.high:g} %，步长 {self.step:g} %")


def adjustments(car_dir, model):
    if car_dir is None:
        return []
    definitions = read_ini(Path(car_dir) / "data/setup.ini")
    result = []
    for key, label, default in (
        ("FRONT_BIAS", "前轴制动分配", 100 * model.get("brake_front_fraction", Parameters.brake_front_fraction)),
        ("BRAKE_POWER_MULT", "制动力倍率", 100.),
    ):
        section = definitions.get(key, {})
        low, high, step = (scalar(section, k) for k in ("MIN", "MAX", "STEP"))
        if None in (low, high, step) or not (0 <= low < high and 0 < step <= high - low):
            continue
        if key == "FRONT_BIAS" and high > 100:
            continue
        ticks = min(math.floor((high - low) / step + 1e-8), max(0, round((default - low) / step)))
        result.append(Adjustment(key, label, low, high, step, min(high, low + ticks * step)))
    return result


def apply_adjustments(model, options, values):
    result = dict(model)
    for option in options:
        value = option.validate(values.get(option.key, option.default))
        if option.key == "FRONT_BIAS":
            result["brake_front_fraction"] = value / 100.
        elif option.key == "BRAKE_POWER_MULT":
            result["brake_force_n"] = model.get("brake_force_n", Parameters.brake_force_n) * value / 100.
    Parameters.from_config(result)
    return result


class SetupPage:
    def __init__(self, parent, library):
        from tkinter import ttk
        self.library = library
        self.selection = None
        self.model, self.options, self.variables = {}, [], {}
        self.error = None
        frame = ttk.Frame(parent, padding=16)
        frame.pack(fill="both", expand=True)
        self.heading = ttk.Label(frame, text="车辆调校")
        self.heading.pack(anchor="w", pady=(0, 12))
        self.form = ttk.Frame(frame)
        self.form.pack(anchor="w")
        actions = ttk.Frame(frame)
        actions.pack(anchor="w", pady=12)
        self.save_button = ttk.Button(actions, text="保存调校", command=self.save)
        self.save_button.pack(side="left")
        self.reset_button = ttk.Button(actions, text="恢复车辆默认值", command=self.reset)
        self.reset_button.pack(side="left", padx=8)
        self.status = ttk.Label(frame, text="", wraplength=540)
        self.status.pack(anchor="w")
        self.select_car(None)

    def select_car(self, car):
        from tkinter import StringVar, ttk
        for widget in self.form.winfo_children():
            widget.destroy()
        self.selection = car
        self.error = None
        self.model, self.options, self.variables = {}, [], {}
        self.heading.configure(text=car.label if car else "车辆调校")
        self.status.configure(text="")
        if car:
            directory = self.library.cars_dir / car.key if car.key else None
            if directory is not None and not directory.is_dir():
                directory = None
            try:
                self.model = vehicle_configuration(directory, car.vehicle_config)
                self.options = adjustments(directory, self.model)
            except (OSError, TypeError, ValueError) as error:
                self.error = error
        saved = {}
        if self.options:
            try:
                saved = json.loads(self.save_path().read_text(encoding="utf-8"))
                if not isinstance(saved, dict):
                    raise ValueError()
            except FileNotFoundError:
                pass
            except (OSError, ValueError):
                self.status.configure(text="无法读取该车保存的调校，已载入默认值。")
                saved = {}
        for idx, option in enumerate(self.options):
            try:
                value = option.validate(saved.get(option.key, option.default))
            except ValueError:
                value = option.default
                self.status.configure(text="保存值与当前模组范围不符，已载入该项默认值。")
            var = self.variables[option.key] = StringVar(self.form, value=f"{value:g}")
            ttk.Label(self.form, text=option.label).grid(row=idx, column=0, sticky="w", padx=(0, 12), pady=5)
            ttk.Spinbox(self.form, textvariable=var, from_=option.low, to=option.high,
                        increment=option.step, width=9).grid(row=idx, column=1, sticky="w")
            ttk.Label(self.form, text=f"%    {option.low:g}–{option.high:g}  ·  步长 {option.step:g}").grid(
                row=idx, column=2, sticky="w", padx=(6, 0))
        if not self.options:
            self.status.configure(text=str(self.error) if self.error else "该车没有提供可用于当前物理模型的调校项。")
        for button in (self.save_button, self.reset_button):
            button.state(["!disabled" if self.options else "disabled"])

    def save_path(self):
        identifier = hashlib.sha256(self.selection.key.encode("utf-8")).hexdigest()
        return self.library.root / "setups" / (identifier + ".json")

    def values(self):
        return {option.key: option.validate(self.variables[option.key].get()) for option in self.options}

    def vehicle_config(self):
        if self.error:
            raise ValueError(str(self.error))
        return apply_adjustments(self.model, self.options, self.values())

    def reset(self):
        for option in self.options:
            self.variables[option.key].set(f"{option.default:g}")
        self.status.configure(text="已恢复默认值，可直接驾驶或保存。")

    def save(self):
        try:
            values = self.values()
            file = self.save_path()
            file.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.TemporaryDirectory(dir=file.parent) as directory:
                staging = Path(directory) / "setup.json"
                staging.write_text(json.dumps(values), encoding="utf-8")
                staging.replace(file)
        except (OSError, ValueError) as error:
            self.status.configure(text=str(error))
            return
        self.status.configure(text="已保存该车的调校。")


def build_setup_page(parent, library):
    return SetupPage(parent, library)
