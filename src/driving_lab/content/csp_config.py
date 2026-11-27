"""Read Static material overrides from repeated SHADER_REPLACEMENT sections."""

from pathlib import Path


def sections(path):
    active = None
    result = []
    if not Path(path).is_file():
        return result
    for line in (
        Path(path).read_text(encoding="utf-8-sig", errors="replace").splitlines()
    ):
        line = line.split(";", 1)[0].strip()
        if line.startswith("[") and line.endswith("]"):
            active = {}
            result.append((line[1:-1].strip().upper(), active))
        elif active is not None and "=" in line:
            k, v = line.split("=", 1)
            active[k.strip().upper()] = v.strip()
    return result


def replacements(path):
    overrides = {}
    for kind, settings in sections(path):
        if (
            not kind.startswith("SHADER_REPLACEMENT_")
            or settings.get("ACTIVE", "1") == "0"
        ):
            continue
        for key, value in settings.items():
            if key.startswith("PROP_"):
                k, sep, v = value.partition(",")
                if sep and k.strip() in ("ksAmbient", "ksDiffuse"):
                    for material in settings.get("MATERIALS", "").split(","):
                        overrides.setdefault(material.strip(), {})[k.strip()] = float(v)
    return overrides

