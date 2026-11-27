"""Broad-phase index of static lateral collision faces from a track's physical KN5 meshes."""

import math

import numpy as np


class TrackObstacles:
    """Keep indices into physical meshes; expand only triangles intersecting a swept AABB."""

    base_cell = 2.0
    empty = np.empty((0, 3, 3), dtype=np.float64)

    def __init__(self, meshes=()):
        vertices, faces, low, high = [], [], [], []
        vertex_offset = 0
        for name, points, indices in meshes:
            if not name[:1].isdigit() or not len(indices):
                continue
            surface = name.lstrip("0123456789").upper()
            barrier = surface.startswith(
                ("WALL", "BARRIER", "FENCE", "OBSTACLE", "TYREWALL", "TIREWALL",
                 "GUARDRAIL", "ARMCO", "BOLLARD")
            )
            kept = []
            # Chunking limits temporary XYZ expansion on high-detail rail and fence meshes.
            for first in range(0, len(indices), 65536):
                batch = indices[first : first + 65536]
                tri = points[batch]
                normals = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
                squared = np.einsum("ij,ij->i", normals, normals)
                # Explicit wall meshes can have bevels. A nearly level face cannot
                # provide a lateral reaction in a planar chassis solver.
                upright = normals[:, 1] ** 2 < (0.90 if barrier else 0.10) * squared
                lo, hi = tri.min(axis=1), tri.max(axis=1)
                if not barrier:
                    # A low riser in ordinary road geometry (e.g. the side of a
                    # kerb) belongs to the tyre/road solver, not a fixed wall.
                    upright &= (hi[:, 1] - lo[:, 1]) >= 0.20
                if upright.any():
                    kept.append(batch[upright].astype(np.int32) + vertex_offset)
                    low.append(lo[upright])
                    high.append(hi[upright])
            if kept:
                faces.extend(kept)
                vertices.append(points)
                vertex_offset += len(points)

        self._levels = []
        self.count = sum(len(batch) for batch in faces)
        if not self.count:
            return
        self.vertices = np.concatenate(vertices).astype(np.float32, copy=False)
        self.faces = np.concatenate(faces)
        self._low, self._high = np.concatenate(low), np.concatenate(high)
        # Assign each triangle to one cell containing the centre of its bounds.
        # Its extent is <= the cell size on both axes. Large geometry is indexed
        # at coarser levels, avoiding quadratic duplication of long triangles.
        extent = np.maximum(
            self._high[:, 0] - self._low[:, 0], self._high[:, 2] - self._low[:, 2]
        )
        groups = np.maximum(
            0, np.ceil(np.log2(np.maximum(1.0, extent / self.base_cell)) / 2)
        ).astype(int)
        for group in np.unique(groups):
            size = self.base_cell * 4.0 ** int(group)
            ids = np.flatnonzero(groups == group).astype(np.int32)
            cx = np.floor((self._high[ids, 0] + self._low[ids, 0]) / (2 * size)).astype(
                np.int64
            )
            cz = np.floor((self._high[ids, 2] + self._low[ids, 2]) / (2 * size)).astype(
                np.int64
            )
            order = np.lexsort((cz, cx))
            cx, cz, ids = cx[order], cz[order], ids[order]
            starts = np.r_[
                0, 1 + np.flatnonzero((cx[1:] != cx[:-1]) | (cz[1:] != cz[:-1]))
            ]
            cells = {
                (cx[a], cz[a]): ids[a:b]
                for a, b in zip(starts, np.r_[starts[1:], len(ids)])
            }
            self._levels.append((size, cells))

    def __len__(self):
        return self.count

    def candidates(self, x_min, z_min, x_max, z_max, y_min, y_max):
        """Return world XYZ triangles whose bounds touch this inclusive 3-D box."""
        batches = []
        for size, cells in self._levels:
            xmin, xmax = math.floor(x_min / size - 0.5), math.floor(x_max / size + 0.5)
            zmin, zmax = math.floor(z_min / size - 0.5), math.floor(z_max / size + 0.5)
            if (xmax - xmin + 1) * (zmax - zmin + 1) > len(cells):
                batches.extend(
                    ids
                    for (x, z), ids in cells.items()
                    if xmin <= x <= xmax and zmin <= z <= zmax
                )
            else:
                for x in range(xmin, xmax + 1):
                    for z in range(zmin, zmax + 1):
                        ids = cells.get((x, z))
                        if ids is not None:
                            batches.append(ids)
        if not batches:
            return self.empty
        ids = batches[0] if len(batches) == 1 else np.concatenate(batches)
        lo, hi = self._low[ids], self._high[ids]
        overlap = (
            (lo[:, 0] <= x_max)
            & (hi[:, 0] >= x_min)
            & (lo[:, 2] <= z_max)
            & (hi[:, 2] >= z_min)
            & (lo[:, 1] <= y_max)
            & (hi[:, 1] >= y_min)
        )
        return self.vertices[self.faces[ids[overlap]]].astype(np.float64)
