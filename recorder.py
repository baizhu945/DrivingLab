"""Generic numeric CSV recording with independently verifiable tick hashes.

Recorder(directory, input_fields, state_fields).record(tick, time_s, inputs, state)
accepts only the declared fields and finite numbers, booleans, or None. close()
returns a manifest and saves it as recording.json. No external adapter is loaded.
"""
import csv
import hashlib
import json
import math
from pathlib import Path
import re


FORMAT = "generic-csv-v1"
FILES = ("inputs.csv", "state.csv", "tick_hashes.csv")


def canonical_record(inputs, state):
    """Hash the exact saved decimal strings, including tick and simulation time."""
    return (json.dumps({"inputs": inputs, "state": state}, sort_keys=True,
                       separators=(",", ":"), ensure_ascii=True) + "\n").encode("ascii")


def cell(value):
    if value is None:
        return ""
    if isinstance(value, bool):
        return "1" if value else "0"
    if not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError("Recorded values must be finite numbers, booleans, or None")
    return str(value)


def fields(names):
    names = tuple(names)
    if len(set(names)) != len(names) or any(
        not isinstance(name, str) or not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", name)
        or name in ("tick", "time_s") for name in names
    ):
        raise ValueError("Field names must be unique identifiers, excluding tick and time_s")
    return names


class Recorder:
    """Record explicitly supplied numeric input/state mappings; never infer fields."""

    def __init__(self, directory, input_fields, state_fields):
        self.directory = Path(directory)
        self.input_fields, self.state_fields = fields(input_fields), fields(state_fields)
        self.directory.mkdir(parents=True, exist_ok=True)
        if any((self.directory / name).exists() for name in FILES + ("recording.json",)):
            raise FileExistsError("Recording directory already contains recording files")
        self.handles, self.writers = {}, {}
        self.ticks, self.last_time, self.summary = 0, None, None
        self.first_tick, self.last_tick = None, None
        self.digest = hashlib.sha256()
        try:
            for filename, columns in ((FILES[0], ("tick", "time_s") + self.input_fields),
                                      (FILES[1], ("tick", "time_s") + self.state_fields),
                                      (FILES[2], ("tick", "sha256"))):
                # Refuse to overwrite an existing recording.
                handle = (self.directory / filename).open("x", newline="", encoding="utf-8")
                self.handles[filename] = handle
                writer = csv.DictWriter(handle, fieldnames=columns, lineterminator="\n")
                writer.writeheader()
                self.writers[filename] = writer
        except BaseException:
            for handle in self.handles.values():
                handle.close()
            raise

    def record(self, tick, time_s, inputs, state):
        if self.summary is not None:
            raise ValueError("Recording is closed")
        if type(tick) is not int or tick < 0 or (self.last_tick is not None and tick != self.last_tick + 1):
            raise ValueError("Ticks must be consecutive nonnegative integers")
        if not isinstance(time_s, (int, float)) or isinstance(time_s, bool) or not math.isfinite(time_s):
            raise ValueError("Simulation time must be finite")
        if time_s < 0 or (self.last_time is not None and time_s <= self.last_time):
            raise ValueError("Simulation time must be nonnegative and strictly increasing")
        if set(inputs) != set(self.input_fields) or set(state) != set(self.state_fields):
            raise ValueError("Input/state keys must match the declared fields exactly")
        prefix = dict(tick=str(tick), time_s=cell(time_s))
        input_row = dict(prefix, **{name: cell(inputs[name]) for name in self.input_fields})
        state_row = dict(prefix, **{name: cell(state[name]) for name in self.state_fields})
        data = canonical_record(input_row, state_row)
        digest = hashlib.sha256(data).hexdigest()
        self.writers[FILES[0]].writerow(input_row)
        self.writers[FILES[1]].writerow(state_row)
        self.writers[FILES[2]].writerow(dict(tick=tick, sha256=digest))
        self.digest.update(data)
        if self.first_tick is None:
            self.first_tick = tick
        self.ticks += 1
        self.last_tick, self.last_time = tick, time_s
        return digest

    def close(self):
        if self.summary is None:
            for handle in self.handles.values():
                handle.close()
            hashes = {}
            for name in FILES:
                with (self.directory / name).open("rb") as handle:
                    hashes[name] = hashlib.file_digest(handle, "sha256").hexdigest()
            self.summary = dict(format=FORMAT, ticks=self.ticks,
                                first_tick=self.first_tick, last_tick=self.last_tick,
                                input_fields=list(self.input_fields), state_fields=list(self.state_fields),
                                stream_sha256=self.digest.hexdigest(), files=hashes)
            with (self.directory / "recording.json").open("x", encoding="utf-8") as handle:
                json.dump(self.summary, handle, indent=2, sort_keys=True)
                handle.write("\n")
        return self.summary
