"""Assemble the pinned Windows x64 runtime and optional corresponding codec source archive."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tarfile
import tempfile
import urllib.request
import zipfile


HERE = Path(__file__).resolve().parent
MANIFEST = json.loads((HERE / "dependencies.json").read_text(encoding="utf-8"))
FFMPEG_RECIPE = HERE / "dependencies-ffmpeg.nix"


def sha256(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def download(entry, cache):
    path = cache / entry["name"]
    if path.is_file() and sha256(path) == entry["sha256"]:
        return path
    request = urllib.request.Request(entry["url"], headers={"User-Agent": "DrivingLab-release-builder"})
    with tempfile.NamedTemporaryFile(dir=cache, delete=False) as tmp:
        partial = Path(tmp.name)
    try:
        with urllib.request.urlopen(request, timeout=90) as response, partial.open("wb") as stream:
            shutil.copyfileobj(response, stream)
        if sha256(partial) != entry["sha256"]:
            raise ValueError(f"SHA-256 mismatch for {path.name}")
        partial.replace(path)
        return path
    finally:
        partial.unlink(missing_ok=True)


def fetch_all(entries, cache):
    entries = list(entries)
    with ThreadPoolExecutor(max_workers=5) as workers:
        paths = list(workers.map(lambda entry: download(entry, cache), entries))
    return {entry["name"]: path for entry, path in zip(entries, paths)}


def add_tk(msi, runtime, work):
    """The CPython installer publishes Tcl/Tk in a separate matching MSI."""
    tree = work / "tcltk"
    tree.mkdir()
    subprocess.run(["msiextract", "-C", str(tree), str(msi)], check=True, stdout=subprocess.DEVNULL)
    for binary in (tree / "DLLs").iterdir():
        shutil.copy2(binary, runtime / binary.name)
    shutil.copytree(tree / "Lib" / "tkinter", runtime / "Lib" / "tkinter")
    for folder in ("tcl8", "tcl8.6", "tk8.6", "dde1.4", "reg1.3"):
        shutil.copytree(tree / "tcl" / folder, runtime / "tcl" / folder)


def assemble(dest, cache):
    if dest.exists() and (not dest.is_dir() or any(dest.iterdir())):
        raise ValueError(f"Runtime destination must be empty: {dest}")
    dest.parent.mkdir(parents=True, exist_ok=True)
    entries = MANIFEST["runtime"]
    vgm_src = next(e for e in MANIFEST["codec_sources"] if e["name"] == "vgmstream-tag.tar.gz")
    files = fetch_all([*entries.values(), vgm_src], cache)
    ffmpeg = Path(subprocess.check_output(["nix-build", "--no-out-link", str(FFMPEG_RECIPE)],
                                         text=True).strip())
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        work = Path(tmp)
        runtime = work / "runtime"
        runtime.mkdir()
        licenses = runtime / "licenses"
        licenses.mkdir()
        for key, subdir in (("python", ""), ("sdl", ""), ("vgmstream", "bin"),
                            ("numpy", "Lib/site-packages"), ("pillow", "Lib/site-packages"),
                            ("lupa", "Lib/site-packages")):
            # Archives are publisher-built and hash-checked above. These three wheels have no .data scheme.
            with zipfile.ZipFile(files[entries[key]["name"]]) as archive:
                archive.extractall(runtime / subdir)
        add_tk(files[entries["tcltk"]["name"]], runtime, work)
        for key in ("tcl_license", "sdl_license"):
            shutil.copy2(files[entries[key]["name"]], licenses / entries[key]["name"])
        with tarfile.open(files[vgm_src["name"]], "r:gz") as archive:
            for item in archive:
                if item.isfile() and "/ext_libs/licenses/" in item.name:
                    with archive.extractfile(item) as src, (licenses / Path(item.name).name).open("wb") as out:
                        shutil.copyfileobj(src, out)
        for binary in (ffmpeg / "bin").iterdir():
            shutil.copyfile(binary, runtime / "bin" / binary.name)
        shutil.copyfile(ffmpeg / "share/licenses/FFmpeg.txt", licenses / "FFmpeg.txt")
        shutil.copy2(HERE / "dependencies-notices.txt", licenses / "THIRD-PARTY.txt")
        shutil.copy2(HERE / "dependencies.json", licenses / "sources.json")
        (runtime / "python313._pth").write_text(
            "python313.zip\n.\nLib\nLib/site-packages\n../app\nimport site\n", encoding="ascii")
        runtime.replace(dest)


def corresponding_sources(destination, cache):
    destination.parent.mkdir(parents=True, exist_ok=True)
    files = fetch_all(MANIFEST["codec_sources"], cache)
    with tempfile.TemporaryDirectory(dir=destination.parent) as tmp:
        release = Path(tmp) / "sources.zip"
        with zipfile.ZipFile(release, "w") as archive:
            for path in (FFMPEG_RECIPE, HERE / "dependencies.json", HERE / "dependencies-notices.txt"):
                files[path.name] = path
            # A fresh download and a cached rebuild produce identical release checksums.
            for name, path in sorted(files.items()):
                member = zipfile.ZipInfo(name)
                member.create_system = 3
                member.external_attr = 0o100644 << 16
                with path.open("rb") as src, archive.open(member, "w") as out:
                    shutil.copyfileobj(src, out)
        release.replace(destination)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dest", type=Path, help="empty runtime staging directory")
    parser.add_argument("--source-archive", type=Path, help="write matching offline codec sources ZIP")
    parser.add_argument("--cache", type=Path, default=Path.home() / ".cache/driving-lab/windows-build")
    args = parser.parse_args()
    if not (args.dest or args.source_archive):
        parser.error("provide --dest or --source-archive")
    cache = args.cache.resolve()
    cache.mkdir(parents=True, exist_ok=True)
    if args.dest:
        assemble(args.dest.resolve(), cache)
    if args.source_archive:
        corresponding_sources(args.source_archive.resolve(), cache)


if __name__ == "__main__":
    main()
