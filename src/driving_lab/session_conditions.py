"""Resolve deterministic conditions for driving and recorded replays."""
from dataclasses import asdict, dataclass, fields, replace
import hashlib
import json
import math
from pathlib import Path

from driving_lab.content.csp_config import sections
from driving_lab.platform_paths import ac_documents_config, library_root


AIR_GAS_CONSTANT = 287.05
SEA_LEVEL_PRESSURE_PA = 101325.
IDEAL_AIR_C = 26.
IDEAL_ROAD_C = 36.
# Steady airspeed that reproduces the measured aerodynamic response of AC's weather wind.
AC_WIND_RESPONSE = .44
ENVIRONMENT_LIMITS = {"ambient_c": (-20., 60.), "road_c": (-30., 90.),
                      "wind_speed_kmh": (0., 120.), "wind_direction_deg": (0., 360.)}


def ac_config_file(library, name):
    """A file placed in the library wins over one alongside a linked controls.ini."""
    library = Path(library)
    local = library / name
    link = library / "ac-controls.ini"
    if local.is_file():
        return local
    linked = link.resolve().parent / name if link.is_symlink() else local
    if linked.is_file():
        return linked
    documents = ac_documents_config() if library == library_root() else None
    return documents / name if documents else linked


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
    except (KeyError, OverflowError, TypeError, ValueError):
        return None
    return value if math.isfinite(value) and low <= value <= high else None


def wind_components(speed, direction):
    """AC race.ini convention, giving world X/Z air velocity in km/h."""
    angle = math.radians(direction % 360.)
    return speed * math.sin(angle), -speed * math.cos(angle)


def air_density(ambient_c, pressure_pa):
    return pressure_pa / (AIR_GAS_CONSTANT * (273.15 + ambient_c))


def track_atmosphere(library, track_dir):
    if track_dir is None:
        return {}
    file = Path(library) / "track-atmosphere.json"
    try:
        tracks = json.loads(file.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    if not isinstance(tracks, dict):
        return {}
    track = Path(track_dir).name.casefold()
    return next((values for key, values in tracks.items() if key.casefold() == track), {})


def track_air_pressure(atmosphere, ambient_c):
    pressure = number(atmosphere, "air_pressure_pa", 20_000, 120_000)
    if pressure is not None:
        return pressure
    altitude = number(atmosphere, "altitude_m", -500, 8_000)
    if altitude is not None:
        return SEA_LEVEL_PRESSURE_PA * math.exp(-9.80665 * altitude / (AIR_GAS_CONSTANT * (273.15 + ambient_c)))
    return None


def tyre_blanket_temperature(car_dir, assists):
    if car_dir is None or assists.get("TYRE_BLANKETS") != "1":
        return None
    tyre = dict(sections(Path(car_dir) / "data/tyres.ini"))
    return number(tyre.get("ADDITIONAL1", {}), "BLANKETS_TEMP", -100, 300)


@dataclass(frozen=True)
class EnvironmentSettings:
    mode: str = "import"
    ambient_c: float = IDEAL_AIR_C
    road_c: float | None = None
    wind_speed_kmh: float = 0.
    wind_direction_deg: float = 0.

    def __post_init__(self):
        if self.mode not in ("import", "ideal", "custom"):
            raise ValueError("无效的环境模式")
        for name, (low, high) in ENVIRONMENT_LIMITS.items():
            value = getattr(self, name)
            if name == "road_c" and value is None:
                continue
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not low <= value <= high:
                raise ValueError(f"{name} 必须介于 {low:g} 与 {high:g} 之间")
        object.__setattr__(self, "wind_direction_deg", self.wind_direction_deg % 360.)

    @property
    def road_temperature_c(self):
        if self.mode == "ideal":
            return IDEAL_ROAD_C
        if self.road_c is not None:
            return self.road_c
        # Approximate sunlit dry asphalt in a fixed daylight session; users can specify measured road temperature.
        return round(self.ambient_c + .4 * max(0., self.ambient_c))

    def to_selection(self):
        return asdict(self)

    @classmethod
    def from_selection(cls, data):
        if isinstance(data, dict):
            try:
                return cls(**data)
            except (TypeError, ValueError):
                pass
        return cls()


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
    def for_session(cls, library, car_dir, track_dir, snapshot=None, race=None, *, environment=None):
        if snapshot is not None:
            data = json.loads(Path(snapshot).read_text(encoding="utf-8"))
            return cls().with_measurements(data)
        if race is None:
            race = matched_race(library, car_dir, track_dir)
        defaults = cls()
        atmosphere = track_atmosphere(library, track_dir)
        assists = dict(sections(ac_config_file(library, "assists.ini"))).get("ASSISTS", {}) if race else {}
        blanket = tyre_blanket_temperature(car_dir, assists)
        wind_response = AC_WIND_RESPONSE if environment is not None else 1.
        base = defaults._from_race(library, race, assists, blanket, atmosphere, wind_response) if race else defaults
        if environment is None or (environment.mode == "import" and race):
            return base

        ideal = environment.mode in ("ideal", "import")
        ambient = IDEAL_AIR_C if ideal else environment.ambient_c
        road = IDEAL_ROAD_C if ideal else environment.road_temperature_c
        wx, wz = (0., 0.) if ideal else wind_components(
            environment.wind_speed_kmh * AC_WIND_RESPONSE, environment.wind_direction_deg)
        pressure = track_air_pressure(atmosphere, ambient)
        if pressure is None:
            pressure = (base.air_density_kg_m3 * AIR_GAS_CONSTANT * (273.15 + base.ambient_c)
                        if race else SEA_LEVEL_PRESSURE_PA)
        return replace(base, ambient_c=ambient, road_c=road, initial_tyre_c=ambient if blanket is None else blanket,
                       wind_x_kmh=wx, wind_z_kmh=wz, air_density_kg_m3=air_density(ambient, pressure))

    def _from_race(self, library, race, assists, blanket, atmosphere, wind_response):
        temp = race.get("TEMPERATURE", {})
        ambient = number(temp, "AMBIENT", -100, 100)
        if ambient is None:
            ambient = self.ambient_c
        road = number(temp, "ROAD", -100, 200)
        wear_rate = number(assists, "TYRE_WEAR", 0, math.inf)
        wind = race.get("WIND", {})
        low = number(wind, "SPEED_KMH_MIN", 0, 400)
        high = number(wind, "SPEED_KMH_MAX", 0, 400)
        direction = number(wind, "DIRECTION_DEG", -360, 360)
        wx = wz = 0.
        if low is not None and high is not None and low <= high and direction is not None:
            wx, wz = wind_components(.5 * (low + high) * wind_response, direction)
        grip = number(race.get("DYNAMIC_TRACK", {}), "SESSION_START", 0, 100)
        # Standard dry air at sea level; a measured density can include local weather and altitude.
        pressure = track_air_pressure(atmosphere, ambient) or SEA_LEVEL_PRESSURE_PA
        result = replace(self, ambient_c=ambient, road_c=self.road_c if road is None else road,
                         initial_tyre_c=ambient if blanket is None else blanket,
                         tyre_wear_rate=1. if wear_rate is None else wear_rate,
                         wind_x_kmh=wx, wind_z_kmh=wz,
                         air_density_kg_m3=air_density(ambient, pressure),
                         grip=self.grip if grip is None else grip / 100,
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
