"""Read deterministic run conditions from a matching local session or a measured snapshot."""
from dataclasses import dataclass, fields, replace
import hashlib
import json
import math
from pathlib import Path

from driving_lab.content.csp_config import sections
from driving_lab.platform_paths import ac_documents_config, library_root


def ac_config_file(library, name):
    """A file placed in the library wins over one alongside a linked controls.ini."""
    library = Path(library)
    local = library / name
    link = library / "ac-controls.ini"
    if local.is_file():
        return local
    if link.is_symlink():
        return link.resolve().parent / name
    documents = ac_documents_config() if library == library_root() else None
    return documents / name if documents else local


def matched_race(library, car_dir, track_dir):
    if car_dir is None or track_dir is None:
        return {}
    race = dict(sections(ac_config_file(library, "race.ini")))
    identity = race.get("RACE", {})
    if (identity.get("MODEL", "").casefold() != car_dir.name.casefold()
            or identity.get("TRACK", "").casefold() != track_dir.name.casefold()
            or identity.get("CONFIG_TRACK", "").strip()):
        return {}
    return race


def race_fingerprint(race):
    """Identify the car, track, start time and weather represented by a local measurement."""
    identity = race.get("RACE", {})
    inputs = {key: race.get(key, {}) for key in ("TEMPERATURE", "LIGHTING", "WIND", "WEATHER", "DYNAMIC_TRACK")}
    inputs["RACE"] = {k: identity.get(k, "").casefold() for k in ("MODEL", "TRACK", "CONFIG_TRACK")}
    return hashlib.sha256(json.dumps(inputs, sort_keys=True).encode()).hexdigest()


def selected_skin(car_dir, race):
    folder = car_dir / "skins" if car_dir else None
    if not folder or not folder.is_dir():
        return None
    choices = sorted((item for item in folder.iterdir() if item.is_dir()),
                     key=lambda p: (p.name.casefold(), p.name))
    name = race.get("CAR_0", {}).get("SKIN") or race.get("RACE", {}).get("SKIN", "")
    return next((p for p in choices if p.name.casefold() == name.casefold()),
                choices[0] if choices else None)


def saved_camera(library):
    section = dict(sections(ac_config_file(library, "camera_manager.ini"))).get("LAST_CAMERA", {})
    if section.get("MODE") == "0":
        return "cockpit"
    if section.get("MODE") == "2":
        return {"0": "chase", "1": "chase", "2": "nose", "3": "nose", "4": "cockpit"}.get(
            section.get("DRIVABLE_MODE"), "chase")
    return "chase"


def number(section, key, low, high):
    try:
        value = float(section[key])
    except (KeyError, TypeError, ValueError):
        return None
    return value if math.isfinite(value) and low <= value <= high else None


@dataclass(frozen=True)
class Conditions:
    ambient_c: float = 20.
    road_c: float = 25.
    initial_tyre_c: float = 20.
    grip: float = 1.
    tyre_wear_rate: float = 1.
    wind_x_kmh: float = 0.
    wind_z_kmh: float = 0.
    air_density_kg_m3: float = 1.225
    sun_angle_deg: float | None = None
    sun_direction: tuple | None = None

    def apply(self, car):
        car.ambient_temperature_c = self.ambient_c
        car.road_temperature_c = self.road_c
        car.blankets_temperature_c = self.initial_tyre_c
        car.track_grip = self.grip
        car.tyre_wear_rate = self.tyre_wear_rate
        car.wind_world_mps = self.wind_x_kmh / 3.6, self.wind_z_kmh / 3.6
        car.air_density = self.air_density_kg_m3

    def with_measurements(self, data):
        if not isinstance(data, dict) or set(data) - {f.name for f in fields(self)}:
            raise ValueError("Expected a JSON object containing known session conditions")
        data = dict(data)
        ranges = {"ambient_c": (-100, 100), "road_c": (-100, 200), "initial_tyre_c": (-100, 300),
                  "grip": (0, 2), "tyre_wear_rate": (0, math.inf), "wind_x_kmh": (-400, 400), "wind_z_kmh": (-400, 400),
                  "air_density_kg_m3": (.1, 2), "sun_angle_deg": (-180, 180)}
        for key in data.keys() & ranges.keys():
            value = number(data, key, *ranges[key])
            if value is None:
                raise ValueError(f"Invalid condition: {key}")
            data[key] = value
        if "sun_direction" in data:
            value = data["sun_direction"]
            if not isinstance(value, list) or len(value) != 3 or not all(
                    isinstance(x, (int, float)) and math.isfinite(x) for x in value):
                raise ValueError("Expected a finite three-component sun_direction")
            length = math.hypot(*value)
            if not math.isfinite(length) or length < 1e-8:
                raise ValueError("Expected a nonzero sun_direction")
            data["sun_direction"] = tuple(x/length for x in value)
        if "ambient_c" in data:
            data.setdefault("initial_tyre_c", data["ambient_c"])
        return replace(self, **data)

    @classmethod
    def for_session(cls, library, car_dir, track_dir, snapshot=None, race=None):
        if snapshot is not None:
            data = json.loads(Path(snapshot).read_text(encoding="utf-8"))
            return cls().with_measurements(data)
        defaults = cls()
        if race is None:
            race = matched_race(library, car_dir, track_dir)
        if not race:
            return defaults

        temp = race.get("TEMPERATURE", {})
        ambient = number(temp, "AMBIENT", -100, 100)
        if ambient is None:
            ambient = defaults.ambient_c
        road = number(temp, "ROAD", -100, 200)
        initial = ambient
        assists = dict(sections(ac_config_file(library, "assists.ini"))).get("ASSISTS", {})
        wear_rate = number(assists, "TYRE_WEAR", 0, math.inf)
        if assists.get("TYRE_BLANKETS") == "1":
            tyre = dict(sections(car_dir / "data/tyres.ini"))
            blanket = number(tyre.get("ADDITIONAL1", {}), "BLANKETS_TEMP", -100, 300)
            if blanket is not None:
                initial = blanket
        wind = race.get("WIND", {})
        low = number(wind, "SPEED_KMH_MIN", 0, 400)
        high = number(wind, "SPEED_KMH_MAX", 0, 400)
        direction = number(wind, "DIRECTION_DEG", -360, 360)
        wx = wz = 0.
        if low is not None and high is not None and low <= high and direction is not None:
            speed = .5 * (low + high)
            angle = math.radians(direction)
            wx, wz = speed * math.sin(angle), -speed * math.cos(angle)
        grip = number(race.get("DYNAMIC_TRACK", {}), "SESSION_START", 0, 100)
        # Standard dry air at sea level; a measured density can include local weather and altitude.
        density = 101325. / (287.05 * (273.15 + ambient))
        result = replace(defaults, ambient_c=ambient, road_c=defaults.road_c if road is None else road,
                       initial_tyre_c=initial, tyre_wear_rate=1. if wear_rate is None else wear_rate,
                       wind_x_kmh=wx, wind_z_kmh=wz, air_density_kg_m3=density,
                       grip=defaults.grip if grip is None else grip / 100,
                       sun_angle_deg=number(race.get("LIGHTING", {}), "SUN_ANGLE", -180, 180))
        fingerprint = race_fingerprint(race)
        for local in (Path(library) / "reference-conditions" / (fingerprint + ".json"),
                      Path(library) / "reference-conditions.json"):
            if not local.is_file():
                continue
            try:
                recorded = json.loads(local.read_text(encoding="utf-8"))
                if isinstance(recorded, dict) and recorded.get("race_fingerprint") == fingerprint:
                    return result.with_measurements(recorded["conditions"])
            except (OSError, TypeError, ValueError, KeyError):
                continue
        return result
