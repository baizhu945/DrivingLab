"""Build the offline Windows x64 setup on a Linux host with MinGW-w64 and NSIS."""

import argparse
import hashlib
import math
from pathlib import Path, PurePosixPath
import re
import shutil
import subprocess
import sys
import tempfile


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


def build_launcher(build, icon, version, dll):
    numbers = version.replace(".", ",") + ",0"
    shutil.copyfile(icon, build / "icon.ico")
    resource = f'''#include <windows.h>
1 ICON "icon.ico"
1 RT_MANIFEST "{(HERE / "launcher.manifest").as_posix()}"
1 VERSIONINFO
 FILEVERSION {numbers}
 PRODUCTVERSION {numbers}
 FILEOS VOS_NT_WINDOWS32
 FILETYPE VFT_APP
BEGIN
 BLOCK "StringFileInfo"
 BEGIN
  BLOCK "040904B0"
  BEGIN
   VALUE "FileDescription", "Driving Lab"
   VALUE "FileVersion", "{version}"
   VALUE "OriginalFilename", "DrivingLab.exe"
   VALUE "ProductName", "Driving Lab"
   VALUE "ProductVersion", "{version}"
  END
 END
 BLOCK "VarFileInfo"
 BEGIN
  VALUE "Translation", 0x409, 1200
 END
END
'''
    (build / "launcher.rc").write_text(resource, encoding="utf-8")
    subprocess.run(["x86_64-w64-mingw32-windres", "-i", "launcher.rc", "-o", "launcher.o"], cwd=build, check=True)
    output = build / "DrivingLab.exe"
    subprocess.run(["x86_64-w64-mingw32-gcc", "-O2", "-s", "-municode", "-mwindows",
                    f'-DDRIVING_PYTHON_DLL=L"{dll}"', "-Wl,--no-insert-timestamp", str(HERE / "launcher.c"), "launcher.o",
                    "-lshell32", "-o", str(output)], cwd=build, check=True)
    return output


def package_files(runtime, launcher):
    files = {
        PurePosixPath("DrivingLab.exe"): launcher,
        PurePosixPath("app/start.py"): HERE / "start.py",
        PurePosixPath("README.md"): ROOT / "README.md",
    }

    def add_tree(directory, prefix, extensions=None):
        for path in sorted(directory.rglob("*")):
            relative = path.relative_to(directory)
            if any(part.startswith(".") or part == "__pycache__" for part in relative.parts):
                continue
            if path.is_symlink():
                raise ValueError(f"Package input must be a regular file or directory: {path}")
            if path.is_file() and (extensions is None or path.suffix in extensions):
                files[PurePosixPath(prefix, *relative.parts)] = path

    # The Windows tree is staged from reviewed code and release resources.
    # Model libraries, tests and development outputs live outside these paths.
    add_tree(ROOT / "src/driving_lab", "app/driving_lab", {".py", ".lua"})
    for name in ("driving-lab.png", "driving-lab.ico"):
        files[PurePosixPath("app", "driving_lab", "assets", name)] = ROOT / "src/driving_lab/assets" / name
    add_tree(ROOT / "examples", "examples", {".py"})
    add_tree(runtime, "runtime")
    return files


def nsis_string(path):
    name = str(path)
    if any(ch in name for ch in '"\n\r'):
        raise ValueError(f"Invalid package path: {name!r}")
    return name.replace("$", "$$")


def write_manifests(build, files):
    """Uninstall exactly the files included in this build. Preserve user additions."""
    install, uninstall, folders = [], [], set()
    old_folder = None
    for destination, source in sorted(files.items(), key=lambda entry: (entry[0].parent, entry[0].name)):
        folder = destination.parent
        suffix = "" if not folder.parts else "\\" + nsis_string(folder.as_posix().replace("/", "\\"))
        directory = "$INSTDIR" + suffix
        if folder != old_folder:
            install.append(f'SetOutPath "{directory}"')
            old_folder = folder
        filename = nsis_string(destination.name)
        install.append(f'File "/oname={filename}" "{nsis_string(source.resolve().as_posix())}"')
        uninstall.append(f'Delete "{directory}\\{filename}"')
        folders.update(destination.parents)
    for folder in sorted(folders, key=lambda p: (-len(p.parts), p)):
        if folder.parts:
            name = nsis_string(folder.as_posix().replace("/", "\\"))
            uninstall.append(f'RMDir "$INSTDIR\\{name}"')
    copy, remove = build / "copy.nsh", build / "remove.nsh"
    copy.write_text("\n".join(install) + "\n", encoding="utf-8")
    remove.write_text("\n".join(uninstall) + "\n", encoding="utf-8")
    return copy, remove


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=None, help="output setup EXE")
    parser.add_argument("--cache", type=Path, help="persistent cache for pinned binary inputs")
    parser.add_argument("--runtime", type=Path, help="reuse runtime already staged by dependencies.py")
    args = parser.parse_args()
    version = (ROOT / "VERSION").read_text(encoding="utf-8").strip()
    if not re.fullmatch(r"\d+\.\d+\.\d+", version):
        parser.error("VERSION must contain major.minor.patch")
    output = (args.output or Path(f"DrivingLab-{version}-windows-x64-setup.exe")).resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    icon = ROOT / "src/driving_lab/assets/driving-lab.ico"
    with tempfile.TemporaryDirectory(prefix="drivinglab-setup-") as temporary:
        build = Path(temporary)
        runtime = args.runtime.resolve() if args.runtime else build / "runtime"
        if not args.runtime:
            command = [sys.executable, str(HERE / "dependencies.py"), "--dest", str(runtime)]
            if args.cache:
                command.extend(("--cache", str(args.cache.resolve())))
            subprocess.run(command, check=True)
        for file in ("python.exe", "pythonw.exe", "python3.dll", "SDL2.dll", "bin/ffmpeg.exe", "bin/vgmstream-cli.exe"):
            if not (runtime / file).is_file():
                parser.error(f"Incomplete Windows runtime, missing {file}")
        python_dlls = sorted(runtime.glob("python3[0-9][0-9].dll"))
        if len(python_dlls) != 1:
            parser.error("Expected the pinned x64 CPython DLL in the Windows runtime")
        launcher = build_launcher(build, icon, version, python_dlls[0].name)
        files = package_files(runtime, launcher)
        kernel = ROOT / "native/road_query.c"
        road = build / "road_query.dll"
        draw = build / "dl_draw.dll"
        for source, target in ((kernel, road), (ROOT / "native/track_draw.c", draw)):
            subprocess.run(["x86_64-w64-mingw32-gcc", "-std=c99", "-O2", "-ffp-contract=off",
                            "-shared", "-s", "-Wl,--no-insert-timestamp", str(source), "-o", str(target)], check=True)
        files[PurePosixPath("app/driving_lab/graphics") / draw.name] = draw
        vulkan = Path(subprocess.check_output(
            ["nix-build", "--no-out-link", str(ROOT / "native/vulkan"), "--arg", "windows", "true"],
            text=True,
        ).strip()) / "lib/dl_vulkan.dll"
        files[PurePosixPath("app/driving_lab/graphics") / vulkan.name] = vulkan
        # Downstream replay tools fingerprint the installed Python and Lua sources.
        identity = build / "_road_build.py"
        identity.write_text(f'SOURCE_SHA256 = "{hashlib.sha256(kernel.read_bytes()).hexdigest()}"\n', encoding="ascii")
        tracks = PurePosixPath("app/driving_lab/tracks")
        files[tracks / road.name] = road
        files[tracks / identity.name] = identity
        copy, remove = write_manifests(build, files)
        size_kib = math.ceil(sum(p.stat().st_size for p in files.values()) / 1024)
        staged_exe = build / f"DrivingLab-{version}-windows-x64-setup.exe"
        subprocess.run(["makensis", "-V2", "-INPUTCHARSET", "UTF8",
                        f"-DVERSION={version}", f"-DSIZE_KIB={size_kib}",
                        f"-DSETUP_OUT={nsis_string(staged_exe.as_posix())}",
                        f"-DAPP_ICON={nsis_string(icon.as_posix())}",
                        f"-DCOPY_FILES={copy}", f"-DREMOVE_FILES={remove}", str(HERE / "setup.nsi")], check=True)
        # Only replace the requested artifact when the complete installer is ready.
        with tempfile.TemporaryDirectory(prefix=".drivinglab-output-", dir=output.parent) as target_dir:
            finished = Path(target_dir) / output.name
            shutil.copyfile(staged_exe, finished)
            finished.replace(output)
    print(output)


if __name__ == "__main__":
    main()
