"""One common driver command for CSV, Python and external lockstep inputs."""

import bisect
import csv
import importlib.util
import json
import math
import os
import time
import select
import shlex
import subprocess
from pathlib import Path

COLUMNS = ("Time", "steering_angle_deg", "throttle_pct", "brake_pct")
POSITION = ("position_ac_world_x_m", "position_ac_world_z_m")
CAR_SWITCHES = ("extra_a", "extra_c", "extra_d")


class CSVDriver:
    def __init__(self, path):
        self.path = Path(path)
        self.rows = []
        self.switch_rows = []
        with self.path.open(encoding="utf-8-sig", newline="") as f:
            data = csv.reader(f)
            header = next((r for r in data if all(k in r for k in COLUMNS)), None)
            if not header:
                raise ValueError(
                    "Expected Time, steering_angle_deg, throttle_pct and brake_pct"
                )
            self.has_ref = all(k in header for k in POSITION + ("speed_kmh",))
            names = COLUMNS + (POSITION + ("speed_kmh",) if self.has_ref else ())
            indices = [header.index(k) for k in names]
            self.switches = [name for name in CAR_SWITCHES if name in header]
            switch_indices = [header.index(k) for k in self.switches]
            for r in data:
                if not r or r[indices[0]] == "s":
                    continue
                row = tuple(float(r[i]) for i in indices)
                if (
                    not all(map(math.isfinite, row))
                    or not 0 <= row[2] <= 100
                    or not 0 <= row[3] <= 100
                    or row[0] < 0
                    or (self.rows and row[0] <= self.rows[-1][0])
                ):
                    raise ValueError(
                        f"Invalid controls or unordered timestamp at CSV line {data.line_num}"
                    )
                self.rows.append(row)
                if switch_indices:
                    flags = tuple(float(r[i]) for i in switch_indices)
                    if any(v not in (0, 1) for v in flags):
                        raise ValueError(f"Expected 0 or 1 for car switches at CSV line {data.line_num}")
                    self.switch_rows.append(flags)
        if len(self.rows) < 2:
            raise ValueError("At least two control samples required")
        self.ts = [r[0] for r in self.rows]
        self.duration = self.ts[-1]

    def sample(self, t):
        i = max(0, min(len(self.ts) - 2, bisect.bisect_right(self.ts, t) - 1))
        u = max(0.0, min(1.0, (t - self.ts[i]) / (self.ts[i + 1] - self.ts[i])))
        return tuple(a + (b - a) * u for a, b in zip(self.rows[i], self.rows[i + 1]))

    def switches_at(self, t):
        if not self.switches:
            return {}
        i = max(0, bisect.bisect_right(self.ts, t) - 1)
        return dict(zip(self.switches, map(bool, self.switch_rows[i])))


class PythonDriver:
    def __init__(self, path):
        spec = importlib.util.spec_from_file_location(
            "user_driver", Path(path).resolve()
        )
        if not spec or not spec.loader:
            raise ValueError("Expected a Python controller file")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        self.control = module.control


class ExternalDriver:
    """Newline-delimited JSON request/response protocol, no wall-clock pacing."""

    def __init__(self, argv):
        self.p = subprocess.Popen(
            shlex.split(argv), stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0
        )
        self.pending = bytearray()

    def control(self, t, state):
        request = (
            json.dumps(dict(t=t, observation=state), allow_nan=False) + "\n"
        ).encode()
        self.p.stdin.write(request)
        deadline = time.monotonic() + 10
        while b"\n" not in self.pending:
            left = deadline - time.monotonic()
            if left <= 0 or not select.select([self.p.stdout], [], [], left)[0]:
                raise TimeoutError(
                    "Controller did not send a complete action within 10 s"
                )
            data = os.read(self.p.stdout.fileno(), 4096)
            if not data:
                raise RuntimeError(
                    "External controller exited before sending an action"
                )
            self.pending.extend(data)
            if len(self.pending) > 65536:
                raise ValueError("Controller reply too large")
        line, _, self.pending = self.pending.partition(b"\n")
        return json.loads(line)

    def close(self):
        self.p.stdin.close()
        try:
            self.p.wait(timeout=1)
        except subprocess.TimeoutExpired:
            self.p.terminate()
            try:
                self.p.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self.p.kill()
                self.p.wait()
        self.p.stdout.close()
