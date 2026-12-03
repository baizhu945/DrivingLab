"""Pose locally installed driver KN5 geometry with its car's KNH and steering clip."""

from dataclasses import dataclass
from pathlib import Path

from driving_lab.platform_paths import ac_steam_content
import sys

import numpy as np

from driving_lab.ui.garage_setup import read_ini
from driving_lab.content.kn5 import Reader, load_kn5
from driving_lab.session_conditions import ac_config_file


def base_pose(path):
    result = {}
    if path.is_file():
        r = Reader(path)
        def node(depth):
            if depth > 180:
                raise ValueError("Driver hierarchy is too deep")
            name = r.string()
            result[name] = np.frombuffer(r.read(64), dtype="<f4").reshape(4, 4)
            for _ in range(r.u32(8192)):
                node(depth + 1)
        try:
            node(0)
        finally:
            r.f.close()
    return result


def clip(path):
    """Read row-vector local transforms from both supported steering clip formats."""
    result = {}
    if not path.is_file():
        return result
    r = Reader(path)
    try:
        version = r.u32(2)
        if version not in (1, 2):
            raise ValueError("Unknown driver animation version")
        for _ in range(r.u32(8192)):
            name, count = r.string(), r.u32(100000)
            stride = 16 if version == 1 else 10
            keys = np.frombuffer(r.read(count * stride * 4), dtype="<f4").reshape(count, stride)
            if not len(keys):
                continue
            if not np.isfinite(keys).all():
                raise ValueError("Invalid driver animation key")
            if version == 1:
                result[name] = keys.reshape(-1, 4, 4)
                continue
            quat = keys[:, :4]
            quat = quat / np.maximum(1e-12, np.linalg.norm(quat, axis=1, keepdims=True))
            x, y, z, w = quat.T
            rotations = np.stack([
                1-2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y),
                2*(x*y-w*z), 1-2*(x*x+z*z), 2*(y*z+w*x),
                2*(x*z+w*y), 2*(y*z-w*x), 1-2*(x*x+y*y),
            ], axis=1).reshape(-1, 3, 3)
            matrices = np.tile(np.eye(4, dtype=np.float32), (count, 1, 1))
            matrices[:, :3, :3] = rotations * keys[:, 7:10, None]
            matrices[:, 3, :3] = keys[:, 4:7]
            result[name] = matrices
    finally:
        r.f.close()
    return result


def asset_directories(library, car, category):
    directories = [Path(library) / category, car.parent.parent / category]
    profile = ac_config_file(library, "controls.ini")
    for parent in profile.parents:
        if parent.name.casefold() == "steamapps":
            directories.append(parent / "common/assettocorsa/content" / category)
            break
    directories.extend(content / category for content in ac_steam_content())
    return list(dict.fromkeys(directories))


def model_path(library, car, name):
    if not name or Path(name).name != name or "\\" in name:
        return None
    filename = (name if name.lower().endswith(".kn5") else name + ".kn5").casefold()
    directories = [car, *asset_directories(library, car, "driver")]
    for directory in directories:
        if directory.is_dir():
            for path in directory.iterdir():
                if path.name.casefold() == filename and path.is_file():
                    return path
    return None


@dataclass
class Binding:
    positions: np.ndarray
    normals: np.ndarray
    # Each entry contains vertices affected by a bone, their weights and inverse bind.
    groups: list


class DriverRig:
    def __init__(self, hidden=(), offset=(0., 0., 0.), lock=360.):
        self.hidden = {name.casefold() for name in hidden}
        self.nodes, self.rest, self.animation, self.bindings = {}, {}, {}, []
        self.base = np.eye(4, dtype=np.float32)
        self.base[3, :3] = offset
        self.lock = lock
        self.skin = None

    @classmethod
    def load(cls, library, car, skin):
        if car is None:
            return None, []
        car = Path(car)
        ini = read_ini(car / "data/driver3d.ini")
        model = ini.get("MODEL", {})
        path = model_path(library, car, model.get("NAME", ""))
        if path is None:
            return None, []
        steer = ini.get("STEER_ANIMATION", {})
        hidden = [fields.get("NAME", "") for key, fields in ini.items() if key.startswith("HIDE_OBJECT_")]
        try:
            offset = tuple(float(c) for c in model.get("POSITION", "0,0,0").split(","))
            lock = float(steer.get("LOCK", 360))
            if len(offset) != 3 or not np.isfinite(offset).all() or not np.isfinite(lock) or lock <= 0:
                raise ValueError("Invalid driver offset or steering lock")
            rig = cls(hidden, offset, lock)
            rig.rest = base_pose(car / "driver_base_pos.knh")
            animation = steer.get("NAME", "steer.ksanim")
            if Path(animation).name == animation:
                rig.animation = clip(car / "animations" / animation)
            meshes, _, _ = load_kn5(path, textured=True, texture_dir=skin, rig=rig)
            if not meshes:
                return None, []
            xyz, normals = rig.pose(0.)
            start = 0
            for i, mesh in enumerate(meshes):
                end = start + len(mesh[0])
                meshes[i] = (xyz[start:end], *mesh[1:9], normals[start:end], *mesh[10:])
                start = end
            return rig, meshes
        except (OSError, ValueError, np.linalg.LinAlgError) as exc:
            print(f"driving-lab: driver model unavailable ({exc})", file=sys.stderr)
            return None, []

    def bind(self, dummy, bones, stream):
        xyz = stream[:, :3].copy()
        normals = stream[:, 3:6].copy()
        if bones:
            weights, indices = stream[:, 11:15], stream[:, 15:19]
            if not np.isfinite(weights).all() or not np.isfinite(indices).all():
                raise ValueError("Invalid skinning weights")
            used = weights > 0
            if np.any(used & ((indices < 0) | (indices >= len(bones)) | (indices != np.floor(indices)))):
                raise ValueError("Invalid skinning bone index")
            weights = np.maximum(weights, 0.)
            total = weights.sum(axis=1, keepdims=True)
            groups = []
            for j, (bone, inverse_bind) in enumerate(bones):
                w = np.where(indices == j, weights, 0.).sum(axis=1)
                vertices = np.flatnonzero(w)
                if len(vertices):
                    groups.append((bone, inverse_bind, vertices, w[vertices, None] / total[vertices]))
            unweighted = np.flatnonzero(total.ravel() <= 0)
            if len(unweighted):
                groups.append((dummy, np.eye(4), unweighted, 1.))
        else:
            groups = [(dummy, np.eye(4), slice(None), 1.)]
        self.bindings.append(Binding(xyz, normals, groups))
        self.skin = None

    def _pack_skin(self):
        """Flatten influences once, ordered by destination vertex for segmented sums."""
        inverse, names, joints, vertices, positions, normals, weights = [], [], [], [], [], [], []
        base = 0
        for binding in self.bindings:
            for bone, inverse_bind, indices, weight in binding.groups:
                dest = np.arange(len(binding.positions))[indices]
                joints.append(np.full(len(dest), len(names), dtype=np.intp))
                vertices.append(base + dest)
                positions.append(binding.positions[indices])
                normals.append(binding.normals[indices])
                weights.append(np.broadcast_to(weight, (len(dest), 1)))
                inverse.append(inverse_bind)
                names.append(bone)
            base += len(binding.positions)
        targets = np.concatenate(vertices)
        order = np.argsort(targets, kind="stable")
        starts = np.r_[0, 1 + np.flatnonzero(np.diff(targets[order]))]
        w = np.concatenate(weights)[order].astype(np.float32)
        return (names, np.asarray(inverse, dtype=np.float32), np.concatenate(joints)[order], starts,
                np.concatenate(positions)[order] * w, np.concatenate(normals)[order] * w, w)

    def palette(self, steering_deg):
        # The first frame steers right. In the simulation left steering is positive.
        progress = np.clip(.5 + steering_deg / (2 * self.lock), 0., 1.)
        world = {None: self.base}
        for name, (parent, local) in self.nodes.items():
            keys = self.animation.get(name)
            if keys is not None:
                pos = min(progress * len(keys), len(keys) - 1)
                lo, hi = int(pos), min(int(pos) + 1, len(keys) - 1)
                local = keys[lo] + (keys[hi] - keys[lo]) * (pos-lo)
            else:
                local = self.rest.get(name, local)
            world[name] = local @ world[parent]
        if self.skin is None:
            self.skin = self._pack_skin()
        names, inverse_bind = self.skin[:2]
        bones = np.array([world.get(name, self.base) for name in names], dtype=np.float32)
        transforms = inverse_bind @ bones
        linear = transforms[:, :3, :3]
        normal_matrices = np.linalg.pinv(linear).transpose(0, 2, 1)
        return transforms, normal_matrices

    def vertex_stream(self):
        """Bind-pose vertices and their four joint/weight slots for the GPU."""
        if self.skin is None:
            self.skin = self._pack_skin()
        _, _, joints, starts, _, _, weights = self.skin
        counts = np.diff(np.append(starts, len(joints)))
        rows = np.repeat(np.arange(len(starts)), counts)
        slots = np.arange(len(joints)) - starts[rows]
        vertices = np.zeros((len(starts), 14), dtype=np.float32)
        vertices[:, :3] = np.concatenate([b.positions for b in self.bindings])
        vertices[:, 3:6] = np.concatenate([b.normals for b in self.bindings])
        vertices[rows, 6 + slots] = joints
        vertices[rows, 10 + slots] = weights[:, 0]
        return vertices

    def pose(self, steering_deg):
        transforms, normal_matrices = self.palette(steering_deg)
        _, _, joints, starts, positions, normals, weights = self.skin
        linear = transforms[:, :3, :3]
        xyz = np.einsum("ni,nij->nj", positions, linear[joints]) + weights * transforms[joints, 3, :3]
        n = np.einsum("ni,nij->nj", normals, normal_matrices[joints])
        return np.add.reduceat(xyz, starts, axis=0), np.add.reduceat(n, starts, axis=0)
