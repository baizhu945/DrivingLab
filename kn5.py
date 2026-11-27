"""Read ordinary KN5 v5/v6 static geometry, using the public AcTools file layout.
Transforms are serialized as DirectX row-vector matrices. Read user assets in place.
"""

import io
import struct
from pathlib import Path

import numpy as np
from PIL import Image


class Reader:
    def __init__(self, path):
        self.f = path.open("rb")
        self.size = path.stat().st_size

    def read(self, n):
        if not 0 <= n <= self.size - self.f.tell():
            raise ValueError("Truncated KN5")
        return self.f.read(n)

    def skip(self, n):
        if not 0 <= n <= self.size - self.f.tell():
            raise ValueError("Truncated KN5")
        self.f.seek(n, io.SEEK_CUR)

    def u32(self, maximum=10000000):
        (value,) = struct.unpack("<I", self.read(4))
        if value > maximum:
            raise ValueError(f"Invalid KN5 field at {self.f.tell() - 4}: {value}")
        return value

    def string(self):
        return self.read(self.u32(1048576)).decode("utf-8", errors="replace")


def diffuse(raw):
    if not raw:
        return None, None
    try:
        with Image.open(io.BytesIO(raw)) as im:
            im.thumbnail((2048, 2048))
            image = im.convert("RGBA")
        rgb = np.asarray(image.convert("RGB").resize((16, 16)))
        return tuple(int(v) for v in rgb.mean(axis=(0, 1))), image
    except (OSError, ValueError, NotImplementedError):
        return None, None


def cockpit_glazing(shader, names, blended):
    """Glass panes with transmissive shaders need a clear view from inside."""
    if "windscreen" in shader.casefold():
        return True
    name = names.casefold()
    return blended and any(part in name for part in ("glass", "windscreen", "windshield", "window"))


def load_kn5(
    filename, geometry=True, textured=False, texture_dir=None, material_overrides=None
):
    """Read ordinary static KN5 meshes and node transforms; optional diffuse UV/skin."""
    r = Reader(Path(filename))
    mats, textures, images, meshes, nodes = [], {}, {}, [], {}
    overrides = (
        {p.name.casefold(): p for p in Path(texture_dir).iterdir() if p.is_file()}
        if texture_dir and Path(texture_dir).is_dir()
        else {}
    )
    info = dict(static=0, skinned=0, triangles=0)
    try:
        if r.read(6) != b"sc6969":
            raise ValueError(f"Unsupported model signature: {filename}")
        version = r.u32(6)
        if version not in (5, 6):
            raise ValueError(f"Unsupported KN5 version: {version}")
        if version == 6:
            r.read(4)
        for _ in range(r.u32(10000)):
            r.read(4)
            name, size = r.string().lower(), r.u32(r.size)
            if geometry:
                textures[name] = r.read(size)
            else:
                r.skip(size)
        for _ in range(r.u32(20000)):
            name, shader = r.string(), r.string()
            blend_mode, alpha = r.read(2)
            r.read(4)
            coefficients = {}
            for _ in range(r.u32(4096)):
                key = r.string()
                values = r.read(40)
                if key in ("ksAmbient", "ksDiffuse"):
                    coefficients[key] = struct.unpack_from("<f", values)[0]
            coefficients.update((material_overrides or {}).get(name, {}))
            slots = {}
            for _ in range(r.u32(256)):
                slot = r.string().lower()
                r.read(4)
                slots[slot] = r.string().lower()
            tex = slots.get("txdiffuse") or slots.get("txdetail")
            if geometry and tex and tex not in images:
                data = (
                    overrides[tex].read_bytes()
                    if tex in overrides
                    else textures.get(tex)
                )
                images[tex] = diffuse(data)
            color, image = images.get(tex, (None, None))
            mats.append(
                (
                    name,
                    color,
                    image,
                    bool(alpha) or "alphatest" in shader.lower(),
                    (
                        coefficients.get("ksAmbient", 0.4),
                        coefficients.get("ksDiffuse", 0.6),
                    ),
                    shader, blend_mode,
                )
            )
        textures.clear()

        def visit(parent, enabled, depth):
            if depth > 180:
                raise ValueError("KN5 scene graph is too deep")
            kind, name, count = r.u32(3), r.string(), r.u32(100000)
            active = bool(r.read(1)[0]) and enabled
            if kind == 1:
                parent = np.frombuffer(r.read(64), dtype="<f4").reshape(4, 4) @ parent
                if not np.isfinite(parent).all():
                    raise ValueError("Invalid node matrix")
                nodes[name] = parent.copy()
            elif kind in (2, 3):
                _, visible, transparent = r.read(3)
                if kind == 3:
                    for _ in range(r.u32(8192)):
                        r.string()
                        r.read(64)
                n = r.u32(2000000)
                stride = 44 if kind == 2 else 76
                if geometry:
                    raw = r.read(n * stride)
                    indices = np.frombuffer(r.read(r.u32(12000000) * 2), dtype="<u2")
                else:
                    r.skip(n * stride)
                    r.skip(r.u32(12000000) * 2)
                mat_id = r.u32()
                r.read(4)
                near, far = struct.unpack("<2f", r.read(8))
                renderable = True
                if kind == 2:
                    r.read(16)
                    renderable = bool(r.read(1)[0])
                info["static" if kind == 2 else "skinned"] += 1
                if (
                    geometry
                    and kind == 2
                    and active
                    and visible
                    and renderable
                    and n
                    and indices.size
                    and near <= 0.01
                ):
                    if (
                        indices.size % 3
                        or int(indices.max()) >= n
                        or mat_id >= len(mats)
                    ):
                        raise ValueError(f"Invalid mesh: {name}")
                    xyz = np.frombuffer(raw, dtype="<f4").reshape(n, stride // 4)[:, :3]
                    xyz = np.ascontiguousarray(
                        xyz @ parent[:3, :3] + parent[3, :3], dtype=np.float32
                    )
                    if not np.isfinite(xyz).all():
                        raise ValueError("Invalid mesh coordinate")
                    matname, color, image, alpha, lighting, shader, blend_mode = mats[mat_id]
                    label = (matname + " " + name).lower()
                    if not color:
                        color = (176, 176, 174)
                        for word, col in [
                            ("tyre", (42, 43, 42)),
                            ("tire", (42, 43, 42)),
                            ("carbon", (66, 67, 65)),
                            ("glass", (88, 127, 148)),
                            ("orange", (218, 108, 36)),
                            ("red", (182, 47, 44)),
                            ("blue", (54, 95, 181)),
                            ("road", (129, 130, 128)),
                            ("grass", (108, 130, 82)),
                        ]:
                            if word in label:
                                color = col
                                break
                    tris = np.ascontiguousarray(indices.reshape(-1, 3), dtype=np.uint32)
                    mesh = (xyz, tris, color)
                    if textured:
                        glazing = cockpit_glazing(shader, label, bool(blend_mode or transparent))
                        uv = None
                        if image is not None:
                            uv = np.ascontiguousarray(
                                np.frombuffer(raw, dtype="<f4").reshape(n, stride // 4)[:, 6:8],
                                dtype=np.float32,
                            )
                        mesh += (uv, image, alpha, lighting, glazing)
                    meshes.append(mesh)
                    info["triangles"] += len(tris)
            else:
                raise ValueError(f"Unknown node type {kind}")
            for _ in range(count):
                visit(parent, active, depth + 1)

        visit(np.eye(4, dtype=np.float32), True, 0)
        return meshes, nodes, info
    finally:
        r.f.close()
