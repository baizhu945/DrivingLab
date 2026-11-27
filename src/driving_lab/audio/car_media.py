"""Turn local car-extension MediaPlayer callbacks into audio mixer commands."""
from dataclasses import dataclass
from pathlib import Path, PureWindowsPath
import re

from lupa.lua54 import LuaError, LuaRuntime

from driving_lab.content.csp_config import sections


@dataclass(frozen=True)
class MediaEvent:
    action: str
    player_id: int
    path: Path | None
    volume: float
    loop: bool


def local_file(root, directory, raw, suffixes):
    # CSP accepts Windows separators even in a mod unpacked on Linux.
    name = PureWindowsPath(raw)
    if name.anchor or ":" in raw or "\x00" in raw:
        raise ValueError("expected a local car asset")
    path = directory.joinpath(*name.parts).resolve()
    if not path.is_relative_to(root) or path.suffix.lower() not in suffixes or not path.is_file():
        raise ValueError(f"missing or unsupported car asset: {raw!r}")
    return path


def read_script(path):
    if path.stat().st_size > 512 * 1024:
        raise ValueError("media script is too large")
    return path.read_text(encoding="utf-8-sig", errors="replace")


class MediaScript:
    def __init__(self, root, path, source, index):
        self.root, self.path, self.index = root, path, index
        self.active = {}
        self.resolved = {}
        self.vm = LuaRuntime(register_eval=False, register_builtins=False, max_memory=12*1024**2)
        host = Path(__file__).with_name("media_host.lua").read_text(encoding="utf-8")
        self.run = self.vm.execute(host, source, path.name)

    def update(self, frame, dt):
        rows = self.run(self.vm.table_from(frame), dt)
        events = []
        for i in range(1, len(rows) + 1):
            row = rows[i]
            key = self.index * 32 + row.id
            action = row.action
            if action == "stop":
                if key in self.active:
                    events.append(self.active.pop(key))
                continue
            raw = row.source
            if raw not in self.resolved:
                self.resolved[raw] = local_file(self.root, self.path.parent, raw,
                                                {".wav", ".mp3", ".ogg", ".flac", ".opus", ".m4a", ".aac"})
            event = MediaEvent(action, key, self.resolved[raw], row.volume, row.loop)
            events.append(event)
            self.active[key] = MediaEvent("stop", key, None, row.volume, row.loop)
        return events


class CarMedia:
    """Each declared audio script runs in its own restricted Lua namespace."""
    def __init__(self, car_dir):
        self.scripts = []
        self.issues = []
        if not car_dir:
            return
        root = Path(car_dir).resolve()
        ext = root / "extension"
        manifest = (ext / "ext_config.ini").resolve()
        if not manifest.is_relative_to(root) or not manifest.is_file():
            return
        seen = set()
        try:
            if manifest.stat().st_size > 4*1024**2:
                raise ValueError("extension manifest is too large")
            declarations = sections(manifest)
        except (ValueError, OSError) as exc:
            self.issues.append(str(exc))
            return
        for group, fields in declarations:
            if not group.startswith("SCRIPT_") or not fields.get("SCRIPT"):
                continue
            if fields.get("ACTIVE", "1").strip().casefold() not in ("1", "true", "yes"):
                continue
            try:
                path = local_file(root, ext, fields["SCRIPT"].strip().strip('"'), {".lua"})
                if path in seen:
                    continue
                seen.add(path)
                source = read_script(path)
                if not re.search(r"\bui\s*\.\s*MediaPlayer\s*\(", source):
                    continue
                if len(self.scripts) >= 32:
                    raise ValueError("too many car media scripts")
                self.scripts.append(MediaScript(root, path, source, len(self.scripts)))
            except (OSError, ValueError, LuaError) as exc:
                self.issues.append(str(exc).splitlines()[0])

    def update(self, state, command, dt):
        if not self.scripts:
            return []
        frame = dict(index=0, gear=getattr(state, "transmission_gear", command.get("gear", state.gear)),
                     brake=command.get("brake", state.brake_pct/100),
                     gas=command.get("throttle", state.throttle_pct/100),
                     steer=-state.steering_angle_deg, speedKmh=state.speed_kmh,
                     rpm=getattr(state, "engine_rpm", 0.), timestamp=state.time_s*1000,
                     extraA=bool(command.get("extra_a")), extraC=bool(command.get("extra_c")),
                     extraD=bool(command.get("extra_d")), isAIControlled=False)
        result = []
        for script in tuple(self.scripts):
            try:
                result.extend(script.update(frame, dt))
            except (OSError, ValueError, LuaError, UnicodeError) as exc:
                result.extend(script.active.values())
                self.issues.append(f"{script.path.name}: {str(exc).splitlines()[0]}")
                self.scripts.remove(script)
        return result

    def close(self):
        stops = [stop for script in self.scripts for stop in script.active.values()]
        self.scripts.clear()
        return stops
