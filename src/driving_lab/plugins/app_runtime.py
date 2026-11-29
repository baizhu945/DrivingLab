"""Run one locally installed CSP Lua app and adapt its UI to native widgets."""
import fnmatch
import json
import math
import os
from pathlib import Path
import stat
import sys
import time

from driving_lab.plugins.car_script import public_environment, public_wheels
from lupa.lua54 import LuaError, LuaRuntime, lua_type


def _deny_attributes(obj, name, is_setting):
    raise AttributeError("Python objects are not part of the app API")


def _json_value(value, budget, depth=0):
    budget[0] -= 1
    if isinstance(value, str):
        budget[1] -= len(value)
    if depth > 64 or min(budget) < 0:
        raise ValueError("app JSON exceeds the supported size or depth")
    if lua_type(value) == "table":
        items = {}
        for key, item in value.items():
            if not isinstance(key, (str, int, float, bool)):
                raise ValueError("unsupported app JSON key")
            if isinstance(key, str):
                budget[1] -= len(key)
            items[key] = _json_value(item, budget, depth + 1)
        if items and all(type(k) is int and 1 <= k <= len(items) for k in items):
            return [items[i] for i in range(1, len(items) + 1)]
        return {str(k): v for k, v in items.items()}
    if value is None or isinstance(value, (str, int, float, bool)):
        return value
    raise ValueError("unsupported app JSON value")


class LuaApp:
    """One VM per app; only this app's documents are writable through its Lua APIs."""

    def __init__(self, entry, documents, car_dir, car_name, *, state=None):
        self.directory = Path(entry).parent.resolve()
        self.documents = Path(documents).resolve()
        self.documents.mkdir(parents=True, exist_ok=True)
        self.car_dir = Path(car_dir).resolve() if car_dir is not None else None
        self.car_id = self.car_dir.name if self.car_dir else "default"
        self.message = None
        self._released = False
        self._log_times = {}
        self.vm = LuaRuntime(register_eval=False, register_builtins=False, unpack_returned_tuples=True,
                             attribute_filter=_deny_attributes, max_memory=96 * 1024**2)
        methods = {
            "read": self._read, "exists": self._exists, "is_dir": self._is_dir,
            "mkdir": self._mkdir, "scan": self._scan, "move": self._move, "file_path": self._file_path,
            "encode": self._encode, "decode": self._decode,
            "log": self._log, "message": self._message, "clock": time.monotonic,
        }
        host = self.vm.table_from({name: self._wrapped(fn) for name, fn in methods.items()})
        try:
            source = Path(__file__).with_name("app_host.lua").read_text(encoding="utf-8")
            self._dispatch = self.vm.execute(source, host, Path(entry).name, self.car_id,
                                             str(car_name), str(self.documents))
            fields = self._car_fields(state, 0.) if state is not None else {}
            self._invoke("init", self.vm.table_from(fields, recursive=True))
        except LuaError as error:
            raise ValueError(str(error).splitlines()[0]) from error

    @staticmethod
    def _wrapped(fn):
        def invoke(*args):
            try:
                return fn(*args), None
            except (OSError, ValueError, TypeError, OverflowError, RecursionError) as error:
                return None, str(error)
        return invoke

    def _path(self, requested, *, write=False):
        if not isinstance(requested, str) or not requested or "\x00" in requested:
            raise ValueError("expected an app file path")
        path = Path(requested.replace("\\", "/"))
        car_prefix = Path("/cars") / self.car_id / "data"
        if path.is_relative_to("/app"):
            base = self.directory
            relative = path.relative_to("/app")
            writable = False
        elif path.is_relative_to(car_prefix):
            if self.car_dir is None:
                raise FileNotFoundError("selected car has no data directory")
            base = self.car_dir / "data"
            relative = path.relative_to(car_prefix)
            writable = False
        elif path.is_relative_to(self.documents):
            base, relative, writable = self.documents, path.relative_to(self.documents), True
        elif not path.is_absolute():
            # Relative outputs can be opened again. Bundled resources stay read-only.
            in_documents = write or (self.documents / path).exists()
            base = self.documents if in_documents else self.directory
            relative, writable = path, in_documents
        else:
            raise ValueError("path is outside the app's permitted directories")
        target = (base / relative).resolve()
        if not target.is_relative_to(base) or (write and not writable):
            raise ValueError("path is outside the app's permitted directories")
        return target

    def _file_path(self, path, mode):
        if not isinstance(mode, str) or mode not in (
            "r", "rb", "w", "wb", "a", "ab", "r+", "rb+", "r+b", "w+", "wb+", "w+b",
            "a+", "ab+", "a+b",
        ):
            raise ValueError("unsupported file mode")
        target = self._path(path, write=mode not in ("r", "rb"))
        if target.exists() and not stat.S_ISREG(target.stat().st_mode):
            raise ValueError("expected a regular file")
        return str(target)

    def _read(self, path):
        target = Path(self._file_path(path, "r"))
        with target.open("rb") as stream:
            data = stream.read(8 * 1024**2 + 1)
        if len(data) > 8 * 1024**2:
            raise ValueError("app text file is too large")
        return data.decode("utf-8-sig", errors="replace")

    def _is_dir(self, path):
        try:
            return self._path(path).is_dir()
        except FileNotFoundError:
            return False

    def _exists(self, path):
        try:
            return self._path(path).exists()
        except FileNotFoundError:
            return False

    def _mkdir(self, path):
        self._path(path, write=True).mkdir(parents=True, exist_ok=True)
        return True

    def _scan(self, path, pattern):
        folder = self._path(path)
        rows = []
        for child in sorted(folder.iterdir()):
            if fnmatch.fnmatchcase(child.name, pattern):
                rows.append(dict(name=child.name, dir=child.is_dir(), link=child.is_symlink()))
        return self.vm.table_from(rows, recursive=True)

    def _move(self, src, dst, overwrite=False):
        old, new = self._path(src, write=True), self._path(dst, write=True)
        if not old.is_file():
            raise ValueError("expected a file to move")
        if overwrite:
            old.replace(new)
        else:
            # link() atomically refuses an existing target, including across sessions.
            os.link(old, new)
            old.unlink()
        return True

    @staticmethod
    def _encode(value):
        return json.dumps(_json_value(value, [200_000, 12 * 1024**2]), ensure_ascii=False,
                          separators=(",", ":"), allow_nan=False)

    def _decode(self, text):
        if not isinstance(text, str) or len(text) > 8 * 1024**2:
            raise ValueError("invalid JSON input")
        data = json.loads(text)
        if isinstance(data, (list, dict)):
            return self.vm.table_from(data, recursive=True)
        return data

    def _log(self, text):
        text = str(text)[:1024]
        now = time.monotonic()
        if now - self._log_times.get(text, -math.inf) > 3:
            print(f"[{self.directory.name}] {text}", file=sys.stderr)
            if len(self._log_times) >= 64:
                self._log_times.clear()
            self._log_times[text] = now

    def _message(self, title, text):
        self.message = (str(title)[:160], str(text)[:1024])

    @staticmethod
    def _car_fields(state, ground):
        vectors = {}
        if getattr(state, "suspension_active", False):
            for name, value in zip(("side", "up", "look"), state.chassis_axes):
                vectors[name] = dict(zip(("x", "y", "z"), value))
            for name, value in (("velocity", state.chassis_velocity_world_mps),
                                ("localVelocity", state.chassis_local_velocity),
                                ("localAngularVelocity", state.chassis_angular_velocity)):
                vectors[name] = dict(zip(("x", "y", "z"), value))
        return dict(vectors, index=0, ballast=getattr(state, "ballast_kg", 0.),
                    speedKmh=state.speed_kmh, steer=-state.steering_angle_deg,
                    gas=state.throttle_pct / 100, brake=state.brake_pct / 100,
                    clutch=state.clutch_pct / 100, gear=getattr(state, "transmission_gear", state.gear),
                    rpm=getattr(state, "engine_rpm", 0.),
                    timestamp=state.time_s * 1000, wheels=public_wheels(state), weather=public_environment(state),
                    position=dict(x=getattr(state, "position_ac_world_x_m", state.x),
                                  y=getattr(state, "position_ac_world_y_m", ground),
                                  z=getattr(state, "position_ac_world_z_m", state.z)),
                    acceleration=dict(x=state.acceleration_body_y_g, y=state.acceleration_body_z_g,
                                      z=state.acceleration_body_x_g))

    def _invoke(self, name, *args):
        try:
            return self._dispatch(name, *args)
        except (LuaError, UnicodeError) as error:
            raise ValueError(str(error).splitlines()[0]) from error

    def update(self, state, dt, events, ground=0.):
        car = self.vm.table_from(self._car_fields(state, ground), recursive=True)
        packets = [{"name": name, "payload": payload} for name, payload in events.items()]
        self._invoke("update", dt, car, self.vm.table_from(packets, recursive=True))

    def window(self, callback, dt=0., action=None, text_values=None):
        rows = self._invoke("window", callback, dt, action, self.vm.table_from(text_values or {}))
        return [dict(rows[i].items()) for i in range(1, len(rows) + 1)]

    def close(self):
        if not self._released:
            self._released = True
            try:
                self._invoke("release")
            finally:
                self._dispatch = None
                self.vm = None
