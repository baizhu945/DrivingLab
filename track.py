"""Native readers for an unpacked circuit and its public v7 AI spline."""

import math
import struct
from functools import lru_cache
from pathlib import Path

import numpy as np

from kn5 import load_kn5
from csp_config import replacements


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
def _cached_starts(model, identity):
    # The stat signature in the cache key changes when a mod is edited or replaced.
    _, nodes, _ = load_kn5(model, geometry=False)
    return _node_starts(nodes)


def start_locations(track_dir):
    """Return the available starting positions without decoding textures or meshes."""
    if track_dir is None:
        return {"grid": (0., 0., 0.)}
    model = base_kn5(track_dir)
    stat = model.stat()
    return dict(_cached_starts(model, (stat.st_ino, stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns)))


def _select_start(starts, spawn):
    if not starts:
        raise ValueError("赛道没有可用的发车位、维修区或飞驰圈起点")
    if spawn is None:
        return next(iter(starts.values()))
    if spawn not in starts:
        raise ValueError(f"该赛道没有 {spawn} 起点")
    return starts[spawn]


class Track:
    def __init__(self, track_dir=None, geometry=False, spawn=None):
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
        model = base_kn5(self.root)
        self.model_path = model
        self.render_mesh, nodes, self.mesh_info = load_kn5(
            model,
            geometry,
            textured=geometry,
            texture_dir=self.root / "texture",
            material_overrides=replacements(self.root / "extension/ext_config.ini"),
        )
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
        self._ground = float(np.median(line[:, 1]))

    def height_at(self, x, z):
        return self._ground

    def progress(self, x, z):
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
        self.segment = int(ids[j])
        return float((self._cum[self.segment] + along[j]) / self.length)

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
