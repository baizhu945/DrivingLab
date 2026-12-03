"""Read ordinary KN5 v5/v6 static geometry, using the public AcTools file layout.
Transforms are serialized as DirectX row-vector matrices. Read user assets in place.
"""

import io
import re
import struct
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from PIL import Image


# Track markers can have textured, visibly enabled proxy meshes beneath their
# transform dummies. The original uses these for placement and timing only.
TRACK_MARKER = re.compile(r"AC_(?:(?:START|PIT|HOTLAP_START)_\d+|TIME_\d+_[LR])", re.I)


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


def diffuse_textures(names, textures, overrides):
    """Decode distinct material images concurrently, retaining authored material order."""
    def decode(name):
        raw = overrides[name].read_bytes() if name in overrides else textures.get(name)
        return diffuse(raw)

    if len(names) < 2:
        return {name: decode(name) for name in names}
    with ThreadPoolExecutor(max_workers=min(4, len(names))) as pool:
        return dict(zip(names, pool.map(decode, names)))


def cockpit_glazing(shader, names, blended):
    """Glass panes with transmissive shaders need a clear view from inside."""
    if "windscreen" in shader.casefold():
        return True
    name = names.casefold()
    return blended and any(part in name for part in ("glass", "windscreen", "windshield", "window"))


@dataclass(frozen=True)
class SurfaceMaterial:
    ambient: float = .4
    diffuse: float = .6
    specular: float = 0.
    shininess: float = 16.
    emissive: tuple = (0., 0., 0.)
    alpha_ref: float = .4


@dataclass(frozen=True)
class MovingPart:
    kind: str
    wheel: int | None
    pivot: tuple
    axis: tuple


def moving_part(name, transform, inherited):
    """Assign meshes to AC's rigid wheel and steering dummies, including descendants."""
    name = name.upper()
    if name in ("STEER_HR", "STEER_LR"):
        kind, wheel, axis_index = "handwheel", None, 2
    else:
        prefix, _, suffix = name.partition("_")
        corners = ("LF", "RF", "LR", "RR")
        if suffix not in corners or prefix not in ("WHEEL", "DISC", "HUB", "SUSP"):
            return inherited
        wheel = corners.index(suffix)
        if inherited and inherited.wheel == wheel and inherited.kind == "wheel":
            # A nested hub/rim/disc belongs to the rolling assembly, once.
            return inherited
        kind = "wheel" if prefix in ("WHEEL", "DISC") else "upright"
        axis_index = 0
    axis = transform[axis_index, :3].astype(float)
    norm = np.linalg.norm(axis)
    if norm < 1e-7:
        return inherited
    axis /= norm
    if axis[axis_index] < 0:
        axis = -axis
    return MovingPart(kind, wheel, tuple(transform[3, :3]), tuple(axis))


def load_kn5(
    filename, geometry=True, textured=False, texture_dir=None, material_overrides=None, *,
    animate=False, physics_meshes=None, car_collider=False, rig=None, node_parts=None
):
    """Read ordinary static KN5 meshes and node transforms; optional diffuse UV/skin."""
    r = Reader(Path(filename))
    mats, textures, meshes, nodes = [], {}, [], {}
    layers = texture_dir if isinstance(texture_dir, (tuple, list)) else (texture_dir,)
    overrides = {p.name.casefold(): p for directory in layers if directory and Path(directory).is_dir()
                 for p in Path(directory).iterdir() if p.is_file()}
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
                if key == "ksEmissive":
                    coefficients[key] = struct.unpack_from("<3f", values, 12)
                elif key in ("ksAmbient", "ksDiffuse", "ksSpecular", "ksSpecularEXP", "ksAlphaRef"):
                    coefficients[key] = struct.unpack_from("<f", values)[0]
            coefficients.update((material_overrides or {}).get(name, {}))
            slots = {}
            for _ in range(r.u32(256)):
                slot = r.string().lower()
                r.read(4)
                slots[slot] = r.string().lower()
            tex = slots.get("txdiffuse") or slots.get("txdetail")
            mats.append(
                (
                    name,
                    tex,
                    bool(alpha) or "alphatest" in shader.lower(),
                    SurfaceMaterial(
                        coefficients.get("ksAmbient", .4), coefficients.get("ksDiffuse", .6),
                        coefficients.get("ksSpecular", 0.), coefficients.get("ksSpecularEXP", 16.),
                        coefficients.get("ksEmissive", (0., 0., 0.)), coefficients.get("ksAlphaRef", .4),
                    ),
                    shader, blend_mode,
                )
            )
        names = dict.fromkeys(m[1] for m in mats if m[1]) if geometry else {}
        images = diffuse_textures(names, textures, overrides)
        textures.clear()

        def visit(parent, enabled, depth, part=None, movable=False, dummy=None, hide_inside=False):
            if depth > 180:
                raise ValueError("KN5 scene graph is too deep")
            kind, name, count = r.u32(3), r.string(), r.u32(100000)
            movable = movable or name.upper().startswith("AC_POBJECT_")
            active = bool(r.read(1)[0]) and enabled and not TRACK_MARKER.fullmatch(name)
            if rig is not None and name.casefold() in rig.hidden:
                hide_inside = True
            if kind == 1:
                local = np.frombuffer(r.read(64), dtype="<f4").reshape(4, 4)
                if rig is not None:
                    rig.nodes[name] = (dummy, local)
                    dummy = name
                parent = local @ parent
                if not np.isfinite(parent).all():
                    raise ValueError("Invalid node matrix")
                nodes[name] = parent.copy()
                if animate:
                    part = moving_part(name, parent, part)
                    if node_parts is not None and part is not None:
                        node_parts[name] = part
            elif kind in (2, 3):
                cast_shadows, visible, transparent = r.read(3)
                bones = []
                if kind == 3:
                    for _ in range(r.u32(8192)):
                        bone_name = r.string()
                        matrix = r.read(64)
                        if rig is not None:
                            bones.append((bone_name, np.frombuffer(matrix, dtype="<f4").reshape(4, 4)))
                n = r.u32(2000000)
                stride = 44 if kind == 2 else 76
                physical = (physics_meshes is not None and kind == 2 and not movable
                            and (active if car_collider else name[:1].isdigit()))
                if geometry or physical:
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
                render = geometry and (kind == 2 or rig is not None) and active and visible and renderable and near <= 0.01
                if (physical or render) and n and indices.size:
                    if indices.size % 3 or int(indices.max()) >= n:
                        raise ValueError(f"Invalid mesh: {name}")
                    xyz = np.frombuffer(raw, dtype="<f4").reshape(n, stride // 4)[:, :3]
                    xyz = np.ascontiguousarray(
                        xyz @ parent[:3, :3] + parent[3, :3], dtype=np.float32
                    )
                    if not np.isfinite(xyz).all():
                        raise ValueError("Invalid mesh coordinate")
                    tris = np.ascontiguousarray(indices.reshape(-1, 3), dtype=np.uint32)
                    if physical:
                        physics_meshes.append((name, xyz, tris))
                if render and n and indices.size:
                    if mat_id >= len(mats):
                        raise ValueError(f"Invalid mesh material: {name}")
                    matname, texture, alpha, lighting, shader, blend_mode = mats[mat_id]
                    color, image = images.get(texture, (None, None))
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
                    mesh = (xyz, tris, color)
                    if textured or animate:
                        glazing = cockpit_glazing(shader, label, bool(blend_mode or transparent))
                        uv = None
                        if textured and image is not None:
                            uv = np.ascontiguousarray(
                                np.frombuffer(raw, dtype="<f4").reshape(n, stride // 4)[:, 6:8],
                                dtype=np.float32,
                            )
                        mesh += (uv, image if textured else None, alpha, lighting, glazing or hide_inside)
                        local_normals = np.frombuffer(raw, dtype="<f4").reshape(n, stride // 4)[:, 3:6]
                        # A row-vector normal uses the inverse transpose; pinv also
                        # handles flattened helper matrices in third-party scenes.
                        normals = np.ascontiguousarray(
                            local_normals @ np.linalg.pinv(parent[:3, :3]).T, dtype=np.float32)
                        mesh += (part, normals, bool(cast_shadows), blend_mode)
                    if rig is not None:
                        stream = np.frombuffer(raw, dtype="<f4").reshape(n, stride // 4)
                        rig.bind(dummy, bones, stream)
                    meshes.append(mesh)
                    info["triangles"] += len(tris)
            else:
                raise ValueError(f"Unknown node type {kind}")
            for _ in range(count):
                visit(parent, active, depth + 1, part, movable, dummy, hide_inside)

        visit(np.eye(4, dtype=np.float32), True, 0)
        return meshes, nodes, info
    finally:
        r.f.close()
