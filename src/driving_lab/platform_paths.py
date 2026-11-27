"""Per-user content and locally installed Assetto Corsa resources."""
import ctypes
import os
from pathlib import Path
import re
import sys


def library_root():
    if sys.platform == "win32":
        local = os.environ.get("LOCALAPPDATA")
        base = Path(local) if local else Path.home() / "AppData" / "Local"
        return base / "Driving Lab"
    data = os.environ.get("XDG_DATA_HOME")
    base = Path(data) if data and Path(data).is_absolute() else Path.home() / ".local/share"
    return base / "driving-lab"


def ac_documents_config():
    """Resolve Documents through the Windows shell, honoring relocated/OneDrive folders."""
    if sys.platform != "win32":
        return None
    buffer = ctypes.create_unicode_buffer(260)
    if ctypes.windll.shell32.SHGetFolderPathW(None, 5, None, 0, buffer) == 0:
        return Path(buffer.value) / "Assetto Corsa" / "cfg"
    return Path.home() / "Documents" / "Assetto Corsa" / "cfg"


def _steam_roots():
    if sys.platform == "win32":
        import winreg
        for hive, subkey, value, view in (
            (winreg.HKEY_CURRENT_USER, r"Software\Valve\Steam", "SteamPath", 0),
            (winreg.HKEY_LOCAL_MACHINE, r"Software\Valve\Steam", "InstallPath", winreg.KEY_WOW64_32KEY),
        ):
            try:
                with winreg.OpenKey(hive, subkey, access=winreg.KEY_READ | view) as key:
                    folder = winreg.QueryValueEx(key, value)[0]
                if isinstance(folder, str) and folder:
                    yield Path(folder)
            except OSError:
                pass
        for variable in ("ProgramFiles(x86)", "ProgramFiles"):
            if folder := os.environ.get(variable):
                yield Path(folder) / "Steam"
    else:
        if data := os.environ.get("XDG_DATA_HOME"):
            yield Path(data) / "Steam"
        yield Path.home() / ".local/share/Steam"
        yield Path.home() / ".steam/steam"


def ac_steam_content():
    libraries = []
    for root in dict.fromkeys(_steam_roots()):
        libraries.append(root)
        try:
            manifest = (root / "steamapps/libraryfolders.vdf").read_text(encoding="utf-8-sig", errors="replace")
        except OSError:
            continue
        for folder in re.findall(r'^\s*"path"\s+"((?:\\.|[^"\\])+)"', manifest, re.MULTILINE | re.IGNORECASE):
            path = Path(re.sub(r'\\(["\\])', r'\1', folder))
            if path.is_absolute():
                libraries.append(path)
    return [path / "steamapps/common/assettocorsa/content" for path in dict.fromkeys(libraries)]
