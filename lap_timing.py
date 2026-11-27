"""Native sector timing, track-defined penalties and classified lap history."""
import configparser
import json
import math
from pathlib import Path
import sqlite3
import time
from contextlib import closing
from types import SimpleNamespace

import numpy as np


SCHEMA = """CREATE TABLE IF NOT EXISTS laps (
    car TEXT NOT NULL, track TEXT NOT NULL, number INTEGER NOT NULL,
    raw_ms INTEGER NOT NULL, penalty_ms INTEGER NOT NULL, adjusted_ms INTEGER NOT NULL,
    valid INTEGER NOT NULL, incidents TEXT NOT NULL, ended_at REAL NOT NULL)"""


def recent_laps(root, car, track):
    path = Path(root) / "laps.sqlite3"
    if not path.is_file():
        return []
    with closing(sqlite3.connect(path)) as db:
        db.row_factory = sqlite3.Row
        rows = db.execute("SELECT * FROM laps WHERE car=? AND track=? ORDER BY rowid DESC LIMIT 100",
                          (car, track))
        return [dict(dict(row), incidents=json.loads(row["incidents"])) for row in rows]


def best_lap_ms(root, car, track):
    path = Path(root) / "laps.sqlite3"
    if not path.is_file():
        return None
    with closing(sqlite3.connect(path)) as db:
        return db.execute("SELECT min(adjusted_ms) FROM laps WHERE car=? AND track=? AND valid=1",
                          (car, track)).fetchone()[0]


def save_lap(root, car, track, result):
    path = Path(root) / "laps.sqlite3"
    path.parent.mkdir(parents=True, exist_ok=True)
    with closing(sqlite3.connect(path)) as db, db:
        db.execute(SCHEMA)
        db.execute("CREATE INDEX IF NOT EXISTS lap_scores ON laps(car, track, valid, adjusted_ms)")
        db.execute("INSERT INTO laps VALUES (?,?,?,?,?,?,?,?,?)",
                   (car, track, result["number"], result["raw_ms"], result["penalty_ms"],
                    result["adjusted_ms"], result["valid"], json.dumps(result["incidents"],
                    ensure_ascii=False), time.time()))


def lap_text(ms):
    if ms is None:
        return "—"
    minutes, remainder = divmod(ms, 60000)
    return f"{minutes}:{remainder // 1000:02d}.{remainder % 1000:03d}"


class DeclaredPenalties:
    """Read local rule declarations. An untouched track gets no default sanctions."""

    def __init__(self, path, track):
        self.track = track
        self.rules = []
        self.issues = []
        self.active = set()
        self.penalty_s = 0.
        self.incidents = []
        self.last_incidents = []
        self.last_valid = True
        self.previous = None
        config = configparser.ConfigParser(interpolation=None)
        try:
            with path.open(encoding="utf-8-sig") as f:
                config.read_file(f)
            for name, fields in config.items():
                if name == config.default_section:
                    continue
                kind = fields.get("trigger", "").lower()
                seconds = fields.getfloat("seconds")
                values = ()
                if kind == "zone":
                    values = tuple(fields.getfloat(k) for k in ("x", "z", "radius"))
                elif kind != "off_track":
                    raise ValueError(f"{name}: unknown penalty trigger {kind!r}")
                if seconds is None or not math.isfinite(seconds) or seconds <= 0:
                    raise ValueError(f"{name}: expected positive seconds")
                if values and (any(v is None or not math.isfinite(v) for v in values) or values[2] <= 0):
                    raise ValueError(f"{name}: invalid zone coordinates or radius")
                self.rules.append((name, kind, seconds, values))
        except (OSError, ValueError, configparser.Error) as exc:
            self.issues.append(str(exc))
            self.rules.clear()

    def update(self, state, dt, ground):
        point = np.array((state.x, state.z))
        before = self.previous if self.previous is not None else point
        self.previous = point
        for name, kind, seconds, values in self.rules:
            if kind == "zone":
                x, z, radius = values
                center = np.array((x, z))
                delta = point - before
                t = np.clip((center-before) @ delta / max(1e-12, delta @ delta), 0, 1)
                touched = np.linalg.norm(before + t*delta - center) <= radius
                inside = np.linalg.norm(point - center) <= radius
            else:
                # AI widths are distances to the left/right edges of the racing corridor.
                j = self.track.segment
                if j is None:
                    continue
                k = (j + 1) % len(self.track.center)
                unit = self.track._unit[j]
                offset = point - self.track._line[j]
                along = np.clip((offset @ unit) / self.track._length[j], 0, 1)
                width = (1-along)*self.track.lane_widths[j] + along*self.track.lane_widths[k]
                lateral = offset @ (unit[1], -unit[0])
                touched = inside = lateral > width[0] or lateral < -width[1]
            if dt > 0 and touched and name not in self.active:
                self.incidents.append({"reason": name, "seconds": seconds})
                self.penalty_s += seconds
            if inside:
                self.active.add(name)
            else:
                self.active.discard(name)

    def arm(self, state):
        self.penalty_s = 0.
        self.incidents = []

    def finish_lap(self, number, raw_ms, state):
        total = self.penalty_s
        self.last_incidents = self.incidents
        self.last_valid = not self.issues
        self.arm(state)
        return total


class LapTiming:
    def __init__(self, track, rules, root, car_id, track_id):
        self.track, self.rules = track, rules
        self.root, self.car_id, self.track_id = root, car_id, track_id
        self.started = None
        self.next_gate = 0
        self.completed = 0
        self.last = None
        self.error = None
        try:
            self.best = best_lap_ms(root, car_id, track_id)
        except sqlite3.Error as error:
            self.error, self.best = str(error), None

    def close(self):
        if hasattr(self.rules, "close"):
            self.rules.close()

    def advance(self, before, state, dt):
        ground = self.track.height_at(state.x, state.z)
        if not self.track.gates:
            self.rules.update(state, dt, ground)
            return
        a, b = (before.x, before.z), (state.x, state.z)
        fraction = self.track.crossing(a, b, self.next_gate)
        if fraction is None and self.started is None and self.next_gate == 0:
            center, normal, width = self.track.gates[0]
            offset = np.array(a) - center
            if (abs(offset @ normal) < 1e-7 and (np.array(b)-center) @ normal > 0
                    and np.linalg.norm(offset) <= width):
                fraction = 0.
        split = fraction is not None and self.next_gate == 0 and isinstance(self.rules, DeclaredPenalties)
        if split:
            # A zone entered just beyond the finish belongs to the new lap.
            point = SimpleNamespace(x=before.x + fraction*(state.x-before.x),
                                    z=before.z + fraction*(state.z-before.z))
            self.rules.update(point, dt*fraction, ground)
        else:
            self.rules.update(state, dt, ground)
        if fraction is None:
            return
        if self.next_gate == 0:
            crossing = before.time_s + fraction * dt
            if self.started is None:
                self.rules.arm(state)
            else:
                self.completed += 1
                raw = max(1, round((crossing-self.started)*1000))
                seconds = self.rules.finish_lap(self.completed, raw, state)
                penalty = round(seconds*1000)
                result = dict(number=self.completed, raw_ms=raw, penalty_ms=penalty,
                              adjusted_ms=raw+penalty, valid=bool(self.rules.last_valid and not self.rules.issues),
                              incidents=list(self.rules.last_incidents))
                self.last = result
                if result["valid"] and (self.best is None or result["adjusted_ms"] < self.best):
                    self.best = result["adjusted_ms"]
                try:
                    save_lap(self.root, self.car_id, self.track_id, result)
                except (OSError, sqlite3.Error) as error:
                    self.error = str(error)
            self.started = crossing
            if split:
                self.rules.update(state, dt*(1-fraction), ground)
        self.next_gate = (self.next_gate + 1) % len(self.track.gates)
