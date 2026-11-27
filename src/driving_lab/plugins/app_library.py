"""Discover unpacked AC Lua apps in the user's driving content library."""

from dataclasses import dataclass
from pathlib import Path

from driving_lab.content.content_library import ContentLibrary
from driving_lab.content.csp_config import sections


@dataclass(frozen=True)
class AppWindow:
    id: str
    name: str
    function_main: str


@dataclass(frozen=True)
class AppSpec:
    key: str
    name: str
    directory: Path
    entry: Path
    windows: tuple[AppWindow, ...]


def package_file(directory, name):
    # AC packages come from a case-insensitive filesystem. On Linux a case
    # collision is ambiguous; choosing one could run a different script.
    matches = [p for p in directory.iterdir() if p.name.casefold() == name.casefold()]
    if len(matches) > 1:
        raise ValueError(f"{name} 存在多个大小写不同的文件")
    if not matches:
        return None
    path = matches[0].resolve(strict=True)
    if not path.is_relative_to(directory) or not path.is_file():
        raise ValueError(f"{name} 需要是插件目录内的文件")
    return path


def read_app(path):
    directory = path.resolve(strict=True)
    manifest = package_file(directory, "manifest.ini")
    if manifest is None:
        raise ValueError("缺少 manifest.ini")
    # A link may have a convenient alias; resolve the original package name first.
    entry = package_file(directory, directory.name + ".lua")
    if entry is None and path.name != directory.name:
        entry = package_file(directory, path.name + ".lua")
    if entry is None:
        raise ValueError("缺少与插件目录同名的 .lua 入口文件")

    entries = sections(manifest)
    if not entries:
        raise ValueError("manifest.ini 中没有有效的清单段")
    about = next((fields for section, fields in entries if section == "ABOUT"), {})
    name = about.get("NAME") or path.name
    windows = []
    ids = set()
    for section, fields in entries:
        if section != "WINDOW" and not section.startswith("WINDOW_"):
            continue
        window_id = fields.get("ID") or ("main" if not windows else f"window{len(windows) + 1}")
        if window_id in ids:
            raise ValueError(f"重复的窗口 ID：{window_id}")
        windows.append(AppWindow(window_id, fields.get("NAME") or name,
                                 fields.get("FUNCTION_MAIN") or "windowMain"))
        ids.add(window_id)
    return AppSpec(path.name, name, directory, entry, tuple(windows))


class AppLibrary:
    def __init__(self, root=None):
        self.root = ContentLibrary(root).root
        self.apps_dir = self.root / "apps" / "lua"
        self.issues = []

    def scan(self):
        self.issues.clear()
        try:
            self.apps_dir.mkdir(parents=True, exist_ok=True)
            packages = sorted(self.apps_dir.iterdir(), key=lambda p: (p.name.casefold(), p.name))
        except OSError as error:
            self.issues.append(f"apps/lua — {error}")
            return []

        apps, seen = [], {}
        for path in packages:
            if path.name.startswith("."):
                continue
            try:
                if path.is_symlink() and not path.exists():
                    raise ValueError("符号链接目标不存在或无法访问")
                if not path.is_dir():
                    continue
                app = read_app(path)
                if app.directory in seen:
                    raise ValueError(f"与 {seen[app.directory]} 指向同一个插件")
                apps.append(app)
                seen[app.directory] = app.key
            except (OSError, ValueError, RuntimeError) as error:
                self.issues.append(f"apps/lua/{path.name} — {error}")
        return apps
