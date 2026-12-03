"""Sample tyre contact height, slope and grip on the track's physical KN5 surfaces."""
from collections import defaultdict
import math
from typing import NamedTuple

import numpy as np
from driving_lab.tracks.road_query import RoadPlanes, road_hit


class SurfaceContact(NamedTuple):
    height: float
    grip: float
    slope_x: float
    slope_z: float
    sound: tuple
    key: str
    section_index: int
    geometric_height: float


class RoadSurface:
    cell_size = 12.0

    def __init__(self, meshes, definitions, sounds=None, section_ids=None, profiles=None):
        keys = sorted(definitions, key=len, reverse=True)
        triangles, materials = [], []
        self.profiles = [(profiles or {}).get(key) for key in keys]
        self.keys = keys
        self.sections = [(section_ids or {}).get(key, -1) for key in keys]
        self.sounds = [(sounds or {}).get(key, ("", 1.)) for key in keys]
        grip_table = np.array([definitions[key] for key in keys])
        for name, vertices, faces in meshes:
            suffix = name.lstrip("0123456789").upper()
            key = next((k for k in keys if suffix.startswith(k)), None)
            if key is None or not len(faces):
                continue
            mesh = vertices[faces]
            triangles.append(mesh)
            materials.append(np.full(len(mesh), keys.index(key), dtype=np.int32))
        self.cells = {}
        self._body_cells = None
        self._body_indices = np.empty(0, dtype=np.intp)
        self.wide = np.empty(0, dtype=np.intp)
        if not triangles:
            return
        tri = np.concatenate(triangles).astype(float)
        a, b, c = tri[:,0], tri[:,1], tri[:,2]
        ab, ac = b-a, c-a
        normal = np.cross(ab, ac)
        # Ignore degenerate faces and near-vertical barriers.
        valid = abs(normal[:,1]) > np.maximum(1e-10, .2*np.linalg.norm(normal,axis=1))
        tri = np.ascontiguousarray(tri[valid])
        ab, ac, normal = ab[valid], ac[valid], normal[valid]
        self.material = np.concatenate(materials)[valid]
        self.grip = grip_table[self.material]
        self.triangles = tri  # origin already retains this array as a view
        self.low, self.high = tri.min(axis=1), tri.max(axis=1)
        self.origin = tri[:,0]
        denom = -normal[:,1]
        self.bary_u = np.column_stack((ac[:,2], -ac[:,0])) / denom[:,None]
        self.bary_v = np.column_stack((-ab[:,2], ab[:,0])) / denom[:,None]
        self.slopes = np.ascontiguousarray(-normal[:,(0,2)] / normal[:,1,None])
        self._planes = RoadPlanes(*(a.ctypes.data for a in (tri, self.bary_u, self.bary_v, self.slopes)))
        buckets, wide = defaultdict(list), []
        low = np.floor(self.low[:,(0,2)] / self.cell_size).astype(int)
        high = np.floor(self.high[:,(0,2)] / self.cell_size).astype(int)
        for i, ((xmin, zmin), (xmax, zmax)) in enumerate(zip(low, high)):
            if (xmax-xmin+1)*(zmax-zmin+1) > 128:
                wide.append(i)
                continue
            for x in range(xmin, xmax+1):
                for z in range(zmin, zmax+1):
                    buckets[x,z].append(i)
        self.wide = np.array(wide, dtype=np.intp)
        self.cells = {cell: np.array(ids+wide, dtype=np.intp) for cell, ids in buckets.items()}

    def body_candidates(self, low, high):
        """Road faces whose bounds intersect the tilted vehicle's world bounds."""
        x0, z0, x1, z1 = cells = (math.floor(low[0]/self.cell_size), math.floor(low[2]/self.cell_size),
                                  math.floor(high[0]/self.cell_size), math.floor(high[2]/self.cell_size))
        if cells != self._body_cells:
            chunks = [self.cells.get((x,z), self.wide) for x in range(x0,x1+1) for z in range(z0,z1+1)]
            self._body_indices = chunks[0] if len(chunks)==1 else np.unique(np.concatenate(chunks))
            self._body_cells = cells
        ids = self._body_indices
        if not len(ids):
            return ids
        return ids[((self.low[ids] <= high) & (self.high[ids] >= low)).all(axis=1)]

    def geometric_heights(self, points, reference):
        """Vectorised equivalent of the point sampler for physical deck selection."""
        result = np.full(len(points), -np.inf)
        cells = np.floor(points / self.cell_size).astype(int)
        for cell in np.unique(cells, axis=0):
            ids = self.cells.get(tuple(cell), self.wide)
            if not len(ids):
                continue
            mask = np.flatnonzero((cells == cell).all(axis=1))
            # Limit temporary space even for unusually dense cells or tessellated cars.
            for rows in np.array_split(mask, max(1, math.ceil(len(mask)*len(ids)/100000))):
                if not len(rows):
                    continue
                dx = points[rows,0,None] - self.origin[ids,0]
                dz = points[rows,1,None] - self.origin[ids,2]
                u = self.bary_u[ids,0]*dx + self.bary_u[ids,1]*dz
                v = self.bary_v[ids,0]*dx + self.bary_v[ids,1]*dz
                inside = (u >= -1e-7) & (v >= -1e-7) & (u+v <= 1.0000001)
                heights = self.origin[ids,1] + self.slopes[ids,0]*dx + self.slopes[ids,1]*dz
                closest = np.where(inside, abs(heights-reference), np.inf).argmin(axis=1)
                layer = abs(heights - heights[np.arange(len(rows)),closest,None]) < .3
                result[rows] = np.where(inside & layer, heights, -np.inf).max(axis=1)
        return result

    def _array_hit(self, ids, x, z, reference_y):
        dx = x-self.origin[ids,0]
        dz = z-self.origin[ids,2]
        u = self.bary_u[ids,0]*dx + self.bary_u[ids,1]*dz
        v = self.bary_v[ids,0]*dx + self.bary_v[ids,1]*dz
        inside = (u >= -1e-7) & (v >= -1e-7) & (u+v <= 1.0000001)
        if not inside.any():
            return -1
        hits = ids[inside]
        slopes = self.slopes[hits]
        y = self.origin[hits,1] + slopes[:,0]*dx[inside] + slopes[:,1]*dz[inside]
        # Use the local racing line to distinguish bridge decks. Curbs and paint
        # can sit on top of pavement within the same layer; use its highest hit.
        closest = y[np.argmin(abs(y-reference_y))]
        layer = np.flatnonzero(abs(y-closest) < .3)
        return hits[layer[np.argmax(y[layer])]]

    def sample_details(self, x, z, reference_y):
        """Highest intersecting surface on the local deck, in world coordinates."""
        ids = self.cells.get((math.floor(x/self.cell_size), math.floor(z/self.cell_size)), self.wide)
        if not len(ids):
            return None
        hit = (road_hit(self._planes, ids.ctypes.data, len(ids), x, z, reference_y)
               if road_hit is not None else self._array_hit(ids, x, z, reference_y))
        if hit < 0:
            return None
        ox, oy, oz = self.origin[hit]
        sx, sz = self.slopes[hit]
        material = self.material[hit]
        geometry = float(oy + sx*(x-ox) + sz*(z-oz))
        profile = self.profiles[material]
        height = geometry + profile.elevation(x,z) if profile is not None else geometry
        # The procedural displacement affects the contact elevation; AC retains
        # the physical triangle's material and normal at the reported point.
        return SurfaceContact(height, float(self.grip[hit]), float(sx), float(sz),
                              self.sounds[material], self.keys[material], self.sections[material], geometry)

    def sample(self, x, z, reference_y, with_sound=False):
        hit = self.sample_details(x, z, reference_y)
        return hit[:5 if with_sound else 4] if hit is not None else None
