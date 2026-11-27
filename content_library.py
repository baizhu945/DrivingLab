"""Discover locally installed vehicle and circuit packages without loading meshes."""

import configparser
import json
import os
from collections import Counter
from dataclasses import dataclass, replace
from pathlib import Path

from track import base_kn5, track_models


@dataclass(frozen=True)
class Car:
    key: str
    label: str
    mesh: Path | None = None
    textures: Path | None = None
    vehicle_config: Path | None = None


@dataclass(frozen=True)
class Circuit:
    key: str
    label: str
    track_dir: Path | None = None


def display_name(directory, metadata_file):
    try:
        data = json.loads((directory / "ui" / metadata_file).read_text(encoding="utf-8-sig"))
        name = data.get("name") if isinstance(data, dict) else None
        if isinstance(name, str) and name.strip():
            return " ".join(name.split())
    except (OSError, ValueError):
        pass
    return directory.name


def car_entry(path):
    if path.is_dir():
        lods = path / "data/lods.ini"
        preferred = None
        if lods.is_file():
            config = configparser.ConfigParser(
                interpolation=None, strict=False, inline_comment_prefixes=(";", "#")
            )
            with lods.open(encoding="utf-8-sig", errors="replace") as f:
                config.read_file(f)
            section = next((s for s in config if s.casefold() == "lod_0"), None)
            preferred = config.get(section, "file", fallback="") if section else ""
            if not preferred:
                raise ValueError("data/lods.ini 缺少 [LOD_0] FILE")
        model = base_kn5(path, preferred)
        textures = path / "texture"
        parameters = path / "vehicle.json"
        return Car(path.name, display_name(path, "ui_car.json"), model,
                   textures if textures.is_dir() else None,
                   parameters if parameters.is_file() else None)
    if path.is_file() and path.suffix.lower() == ".kn5":
        return Car(path.name, path.stem, path)
    return None


def circuit_entry(path):
    if not path.is_dir():
        return None
    if not (path / "ai/fast_lane.ai").is_file():
        raise ValueError("缺少 ai/fast_lane.ai")
    track_models(path)
    return Circuit(path.name, display_name(path, "ui_track.json"), path)


class ContentLibrary:
    def __init__(self, root: Path | None = None):
        if root is None:
            data = os.environ.get("XDG_DATA_HOME")
            data_home = Path(data) if data and Path(data).is_absolute() else Path.home() / ".local/share"
            root = data_home / "driving-lab"
        self.root = Path(root)
        self.cars_dir = self.root / "cars"
        self.tracks_dir = self.root / "tracks"
        self.issues = []

    def _scan_dir(self, directory, identify, builtin):
        directory.mkdir(parents=True, exist_ok=True)
        entries = []
        for path in sorted(directory.iterdir(), key=lambda p: (p.name.casefold(), p.name)):
            if path.name.startswith("."):
                continue
            try:
                if path.is_symlink() and not path.exists():
                    raise ValueError("符号链接的目标不存在或无法访问")
                entry = identify(path)
                if entry is not None:
                    entries.append(entry)
            except (ValueError, OSError, configparser.Error) as error:
                self.issues.append(f"{directory.name}/{path.name} — {error}")
        entries.sort(key=lambda item: item.label.casefold())
        counts = Counter(entry.label.casefold() for entry in [builtin, *entries])
        choices = [builtin]
        for entry in entries:
            if counts[entry.label.casefold()] > 1:
                entry = replace(entry, label=f"{entry.label} ({entry.key})")
            choices.append(entry)
        return choices

    def scan(self):
        self.issues.clear()
        cars = self._scan_dir(self.cars_dir, car_entry, Car("", "内置示例车"))
        tracks = self._scan_dir(self.tracks_dir, circuit_entry, Circuit("", "内置椭圆赛道"))
        return cars, tracks
