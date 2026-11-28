"""Native readers for an unpacked circuit and its public v7 AI spline."""

import math
import re
import struct
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path, PureWindowsPath

import numpy as np

from driving_lab.content.kn5 import load_kn5
from driving_lab.platform_paths import ac_steam_content
from driving_lab.session_conditions import ac_config_file
from driving_lab.content.csp_config import replacements, sections
from driving_lab.tracks.road_surface import RoadSurface
from driving_lab.tracks.surface_profile import SurfaceProfile
from driving_lab.tracks.track_collision import TrackObstacles


def base_kn5(directory, preferred=None):
    """Find a named base model, or the only model if no name was specified."""
    directory = Path(directory).resolve()
    candidates = [
        path for path in directory.iterdir()
        if path.suffix.lower() == ".kn5" and not path.name.startswith(".") and path.is_file()
    ]
    target = preferred if preferred is not None else directory.name + ".kn5"
    for path in candidates:
        if path.name == target:
            return path
    matches = [path for path in candidates if path.name.casefold() == target.casefold()]
    if len(matches) == 1:
        return matches[0]
    if preferred is not None:
        raise ValueError(f"找不到唯一的主模型 {preferred!r}")
    if len(candidates) == 1:
        return candidates[0]
    raise ValueError("需要与目录同名的主 KN5，或目录中唯一的 KN5")


def read_ai_bytes(stream, count):
    data = stream.read(count)
    if len(data) != count:
        raise ValueError("ai/fast_lane.ai 文件不完整")
    return data


@dataclass(frozen=True)
class TrackModel:
    path: Path
    position: tuple = (0., 0., 0.)
    rotation: tuple = (0., 0., 0.)

    def transform(self):
        # AC manifest rotation is yaw, pitch, roll in degrees. KN5 uses row vectors.
        yaw, pitch, roll = np.radians(self.rotation)
        sy, sx, sz = np.sin([yaw, pitch, roll])
        cy, cx, cz = np.cos([yaw, pitch, roll])
        rz = np.array(((cz, sz, 0), (-sz, cz, 0), (0, 0, 1)))
        rx = np.array(((1, 0, 0), (0, cx, sx), (0, -sx, cx)))
        ry = np.array(((cy, 0, -sy), (0, 1, 0), (sy, 0, cy)))
        transform = np.eye(4, dtype=np.float32)
        transform[:3, :3] = rz @ rx @ ry
        transform[3, :3] = self.position
        return transform


def _manifest_file(root, name):
    path = PureWindowsPath(name.strip().strip('"'))
    if path.anchor or '..' in path.parts or path.suffix.casefold() != '.kn5':
        raise ValueError(f"无效的赛道模型文件名 {name!r}")
    result = root
    for part in path.parts:
        exact = result / part
        if exact.exists():
            result = exact
        else:
            matches = [p for p in result.iterdir() if p.name.casefold() == part.casefold()]
            if len(matches) != 1:
                raise ValueError(f"找不到唯一的赛道模型：{name}")
            result = matches[0]
    result = result.resolve()
    if not result.is_relative_to(root) or not result.is_file():
        raise ValueError(f"赛道模型必须是赛道目录内的文件：{name}")
    return result


def track_models(directory):
    root = Path(directory).resolve()
    manifest = next((p for p in root.iterdir() if p.name.casefold() == 'models.ini'), None)
    if manifest is None:
        return (TrackModel(base_kn5(root)),)
    models = {}
    for section, fields in sections(manifest):
        index = re.fullmatch(r"MODEL_(\d+)", section)
        if not index:
            continue
        number = int(index[1])
        if number in models or not fields.get('FILE'):
            raise ValueError(f"models.ini 中的 {section} 重复或缺少 FILE")
        vectors = []
        for field in ('POSITION', 'ROTATION'):
            try:
                xyz = tuple(map(float, fields.get(field, '0,0,0').split(',')))
                if len(xyz) != 3 or not all(map(math.isfinite, xyz)):
                    raise ValueError
            except ValueError:
                raise ValueError(f"models.ini 中 {section} 的 {field} 需要三个有限数值") from None
            vectors.append(xyz)
        models[number] = TrackModel(_manifest_file(root, fields['FILE']), *vectors)
    if not models:
        raise ValueError("models.ini 缺少 MODEL_n 模型列表")
    return tuple(models[n] for n in sorted(models))


def _load_scene(models, geometry=False, texture_dir=None, overrides=None, physics=None):
    nodes, meshes = {}, []
    info = dict(static=0, skinned=0, triangles=0)
    for model in models:
        physical = [] if physics is not None else None
        parts, transforms, counts = load_kn5(model.path, geometry, textured=geometry,
                                              texture_dir=texture_dir, material_overrides=overrides,
                                              physics_meshes=physical)
        if any(model.position) or any(model.rotation):
            transform = model.transform()
            for i, part in enumerate(parts):
                xyz = part[0] @ transform[:3, :3] + transform[3, :3]
                if len(part) > 9:
                    parts[i] = (xyz, *part[1:9], part[9] @ transform[:3, :3], *part[10:])
                else:
                    parts[i] = (xyz, *part[1:])
            transforms = {name: matrix @ transform for name, matrix in transforms.items()}
            if physical:
                physical = [(name, xyz @ transform[:3, :3] + transform[3, :3], faces)
                            for name, xyz, faces in physical]
        if physical:
            physics.extend(physical)
        for name, matrix in transforms.items():
            nodes.setdefault(name, matrix)
        meshes.extend(parts)
        for key in info:
            info[key] += counts[key]
    return meshes, nodes, info


def _node_starts(nodes):
    starts = {}
    for kind, name in (("grid", "AC_START_0"), ("pits", "AC_PIT_0"),
                       ("hotlap", "AC_HOTLAP_START_0")):
        matrix = nodes.get(name)
        if matrix is not None:
            dx, dz = float(matrix[2, 0]), float(matrix[2, 2])
            if math.hypot(dx, dz) > 1e-8:
                starts[kind] = (float(matrix[3, 0]), float(matrix[3, 2]), math.atan2(dx, dz))
    return starts


@lru_cache(maxsize=64)
def _cached_starts(models, identity):
    # The stat signature in the cache key changes when a mod is edited or replaced.
    _, nodes, _ = _load_scene(models)
    return _node_starts(nodes)


def start_locations(track_dir):
    """Return the available starting positions without decoding textures or meshes."""
    if track_dir is None:
        return {"grid": (0., 0., 0.)}
    models = track_models(track_dir)
    stamps = [m.path.stat() for m in models]
    signature = tuple((s.st_ino, s.st_size, s.st_mtime_ns, s.st_ctime_ns) for s in stamps)
    return dict(_cached_starts(models, signature))


def _select_start(starts, spawn):
    if not starts:
        raise ValueError("赛道没有可用的发车位、维修区或飞驰圈起点")
    if spawn is None:
        return next(iter(starts.values()))
    if spawn not in starts:
        raise ValueError(f"该赛道没有 {spawn} 起点")
    return starts[spawn]


def _perlin_enabled(root, library):
    candidates = [ac_config_file(library, "extension/general.ini")] if library is not None else []
    candidates.append(root.parent.parent.parent / "extension/config/general.ini")
    candidates.extend(content.parent / "extension/config/general.ini" for content in ac_steam_content())
    for config in dict.fromkeys(candidates):
        try:
            section = dict(sections(config)).get("PHYSICS_EXPERIMENTS", {})
        except OSError:
            continue
        value = section.get("TYRE_PERLIN_SURFACE_NOISE", "").strip().lower()
        if value in ("1", "true", "0", "false"):
            return value in ("1", "true")
    return True


class Track:
    def __init__(self, track_dir=None, geometry=False, spawn=None, *, library_root=None):
        self.surface = None
        self.obstacles = TrackObstacles()
        self._height_query = None
        if track_dir is None:
            # Synthetic geometry defined analytically, independent of supplied tracks.
            t = np.arange(192) * (2 * np.pi / 192)
            line = np.column_stack((45 * (1 - np.cos(t)), np.zeros(len(t)), 75 * np.sin(t)))
            widths = np.full((len(t), 2), 4.)
            self.render_mesh, self.cones = [], []
            self.name = "Demo oval"
            self.starts = start_locations(None)
            self.start = _select_start(self.starts, spawn)
            self._set_line(line, widths)
            self.gates = [(self._line[i], self._unit[i], 4.) for i in (0, len(t)//2)]
            return
        self.root = Path(track_dir).resolve()
        models = track_models(self.root)
        self.model_paths = tuple(m.path for m in models)
        self.model_path = self.model_paths[0]
        perlin_enabled = _perlin_enabled(self.root, library_root)
        materials, sounds, section_ids, profiles = {}, {}, {}, {}
        for section, fields in sections(self.root / "data/surfaces.ini"):
            if section.startswith("SURFACE_") and fields.get("KEY") and "FRICTION" in fields:
                grip = float(fields["FRICTION"])
                if not math.isfinite(grip) or grip < 0:
                    raise ValueError(f"Invalid friction for {section}")
                key = fields["KEY"].strip().upper()
                materials[key] = grip
                profiles[key] = SurfaceProfile.from_fields(fields, perlin_enabled)
                index = section.removeprefix("SURFACE_")
                if index.isdigit():
                    section_ids[key] = int(index)
                name = PureWindowsPath(fields.get("WAV", "")).stem.casefold()
                try:
                    pitch = float(fields.get("WAV_PITCH", 1))
                except ValueError:
                    pitch = 1.
                sounds[key] = (name, pitch if math.isfinite(pitch) and pitch > 0 else 1.)
        # Numbered physical barriers can exist without any matching surfaces.ini entry.
        physical = []
        self.render_mesh, nodes, self.mesh_info = _load_scene(
            models, geometry, self.root / "texture", replacements(self.root / "extension/ext_config.ini"), physical)
        if physical:
            self.obstacles = TrackObstacles(physical)
            if materials:
                self.surface = RoadSurface(physical, materials, sounds, section_ids, profiles)
        with (self.root / "ai/fast_lane.ai").open("rb") as f:
            version, n, _, _ = struct.unpack("<4i", read_ai_bytes(f, 16))
            if version != 7 or not 3 <= n <= 100000:
                raise ValueError("Expected a v7 AI line with at least three points")
            points = struct.iter_unpack("<4fi", read_ai_bytes(f, 20 * n))
            line = np.array([point[:3] for point in points])
            (ne,) = struct.unpack("<i", read_ai_bytes(f, 4))
            if ne != n:
                raise ValueError("Missing AI spline lane widths")
            detail = np.frombuffer(read_ai_bytes(f, 72 * n), dtype="<f4").reshape(n, 18)
        if not np.isfinite(line).all():
            raise ValueError("Invalid AI spline coordinates")
        self.name = self.root.name
        self._set_line(line, detail[:, 5:7])
        self.cones = []
        self.starts = _node_starts(nodes)
        self.start = _select_start(self.starts, spawn)
        # Read each numbered timing gate in course order; crossing the start line
        # alone is insufficient to complete a lap on a multi-sector circuit.
        self.gates = []
        gate_no = 0
        while f"AC_TIME_{gate_no}_L" in nodes and f"AC_TIME_{gate_no}_R" in nodes:
            a, b = (
                nodes[f"AC_TIME_{gate_no}_{side}"][3, [0, 2]].astype(float)
                for side in ("L", "R")
            )
            center = (a + b) * 0.5
            v = b - a
            width = float(np.linalg.norm(v))
            if width < 0.01:
                raise ValueError("Degenerate KN5 timing gate")
            unit = np.array([v[1], -v[0]]) / width
            nearest = int(np.argmin(np.sum((self._line - center) ** 2, axis=1)))
            if np.dot(unit, self._unit[nearest]) < 0:
                unit = -unit
            self.gates.append((center, unit, width * 0.5))
            gate_no += 1
        self.segment = None

    def _set_line(self, line, widths):
        self.segment = None
        self.lane_widths = widths
        self._line = line[:, [0, 2]]
        seg = np.roll(self._line, -1, axis=0) - self._line
        self._length = np.linalg.norm(seg, axis=1)
        if min(self._length) <= 0:
            raise ValueError("Zero-length AI segment")
        self.length = float(self._length.sum())
        self._cum = np.concatenate(([0], self._length.cumsum()))
        self._unit = seg / self._length[:, None]
        tangent = np.roll(self._line, -1, axis=0) - np.roll(self._line, 1, axis=0)
        tangent /= np.linalg.norm(tangent, axis=1)[:, None]
        normal = np.column_stack((tangent[:, 1], -tangent[:, 0]))
        self.center = list(map(tuple, self._line))
        self.left = list(map(tuple, self._line + normal * widths[:, :1]))
        self.right = list(map(tuple, self._line - normal * widths[:, 1:2]))
        self._elevation = line[:, 1].copy()

    def road_at(self, x, z, with_sound=False, *, with_material=False):
        j = self.segment
        if j is None:
            j = int(np.argmin((self._line[:, 0]-x)**2 + (self._line[:, 1]-z)**2))
        unit = self._unit[j]
        distance = (x-self._line[j,0])*unit[0] + (z-self._line[j,1])*unit[1]
        slope = (self._elevation[(j+1) % len(self._line)] - self._elevation[j]) / self._length[j]
        height = self._elevation[j] + min(self._length[j], max(0.,distance))*slope
        if self.surface is not None:
            hit = self.surface.sample_details(x, z, height)
            if hit is not None:
                contact = hit[:5 if with_sound else 4]
                return (*contact, hit.key, hit.section_index) if with_material else contact
        if distance < 0 or distance > self._length[j]:
            # Wheels can straddle an AI segment boundary. Clamping all four to the
            # centre's segment would put false ledges in the fallback road plane.
            j, along = self._nearest_segment(x, z)
            unit = self._unit[j]
            slope = (self._elevation[(j+1) % len(self._line)] - self._elevation[j]) / self._length[j]
            height = self._elevation[j] + along*slope
        contact = (float(height), 1., float(slope*unit[0]), float(slope*unit[1]))
        if with_sound:
            contact += (("", 1.),)
        return (*contact, "", -1) if with_material else contact

    def height_at(self, x, z):
        key = (x, z, self.segment)
        if key != self._height_query:
            self._height_query = key
            self._height_value = self.road_at(x,z)[0]
        return self._height_value

    def wheel_contacts(self, state, params, with_sound=False, *, with_materials=False):
        sn, cs = math.sin(state.heading), math.cos(state.heading)
        grips, heights, normals, sounds = [], [], [], []
        keys, sections = [], []
        need_material = with_materials and self.surface is not None
        for track, forward in ((params.front_track_m, params.wheelbase_m*(1-params.front_weight_fraction)),
                               (params.rear_track_m, -params.wheelbase_m*params.front_weight_fraction)):
            for chassis_left in (track/2, -track/2):
                left = chassis_left - params.cg_offset_left_m
                x = state.x + sn*forward + cs*left
                z = state.z + cs*forward - sn*left
                if need_material:
                    contact = self.road_at(x, z, with_sound=with_sound, with_material=True)
                else:
                    contact = self.road_at(x, z, with_sound=with_sound)
                if with_materials:
                    key, section = contact[-2:] if need_material else ("", -1)
                    keys.append(key)
                    sections.append(section)
                height, grip, sx, sz = contact[:4]
                if with_sound:
                    sounds.append(contact[4])
                grips.append(grip)
                heights.append(height)
                norm = math.sqrt(1 + sx*sx + sz*sz)
                normals.append((-sx/norm, 1/norm, -sz/norm))
        # A crest under one wheel can have a steep face. Its local normal belongs to
        # that contact; its height relative to the other wheels determines the support plane.
        fl, fr, rl, rr = heights
        grade = ((fl-rl) + (fr-rr)) / (2*params.wheelbase_m)
        crossfall = .5*((fl-fr)/params.front_track_m + (rl-rr)/params.rear_track_m)
        result = (tuple(grips), (grade, crossfall), tuple(heights), tuple(normals))
        if with_sound:
            result += (tuple(sounds),)
        return (*result, tuple(keys), tuple(sections)) if with_materials else result

    def _nearest_segment(self, x, z):
        n = len(self._line)
        ids = (
            np.arange(n)
            if self.segment is None
            else (self.segment + np.arange(-10, 11)) % n
        )
        delta = np.array([x, z]) - self._line[ids]
        along = np.clip(
            np.einsum("ij,ij->i", delta, self._unit[ids]), 0, self._length[ids]
        )
        residual = delta - self._unit[ids] * along[:, None]
        j = int(np.argmin(np.einsum("ij,ij->i", residual, residual)))
        return int(ids[j]), float(along[j])

    def progress(self, x, z):
        self.segment, along = self._nearest_segment(x, z)
        return float((self._cum[self.segment] + along) / self.length)

    def crossing(self, previous, current, gate=0):
        if not self.gates:
            return None
        center, normal, width = self.gates[gate]
        a = np.array(previous) - center
        b = np.array(current) - center
        u, v = float(a @ normal), float(b @ normal)
        if not u < 0 <= v:
            return None
        fraction = -u / (v - u)
        return fraction if np.linalg.norm(a + (b - a) * fraction) <= width else None
