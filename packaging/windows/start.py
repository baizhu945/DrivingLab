"""Entry point of the private Windows runtime."""
import ctypes
import os
from pathlib import Path
import runpy
import sys
import traceback


def main():
    app = Path(__file__).resolve().parent
    runtime = app.parent / "runtime"
    tools = runtime / "bin"
    os.environ["PATH"] = os.pathsep.join((str(tools), str(runtime), os.environ.get("PATH", "")))
    os.environ["DRIVING_LAB_SDL2"] = str(runtime / "SDL2.dll")
    os.environ["TCL_LIBRARY"] = str(runtime / "tcl/tcl8.6")
    os.environ["TK_LIBRARY"] = str(runtime / "tcl/tk8.6")
    sys.path.insert(0, str(app))
    with os.add_dll_directory(str(runtime)):
        runpy.run_module("driving_lab", run_name="__main__", alter_sys=True)


if __name__ == "__main__":
    try:
        main()
    except SystemExit as error:
        if sys.stderr is None and isinstance(error.code, str):
            ctypes.windll.user32.MessageBoxW(None, error.code, "Driving Lab", 0x10)
        raise
    except Exception:
        message = traceback.format_exc()
        if sys.stderr is None:
            ctypes.windll.user32.MessageBoxW(None, message, "Driving Lab", 0x10)
        else:
            print(message, file=sys.stderr)
        sys.exit(1)
