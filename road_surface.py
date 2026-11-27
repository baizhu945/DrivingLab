"""Sample tyre contact height, slope and grip on the track's physical KN5 surfaces."""
from collections import defaultdict
import math

import numpy as np


class RoadSurface:
    cell_size = 12.0

    def __init__(self, meshes, definitions, sounds=None):
        keys = sorted(definitions, key=len, reverse=True)
        triangles, materials = [], []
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
        self.wide = np.empty(0, dtype=np.intp)
        if not triangles:
            return
        tri = np.concatenate(triangles).astype(float)
        a, b, c = tri[:,0], tri[:,1], tri[:,2]
        ab, ac = b-a, c-a
        normal = np.cross(ab, ac)
        # Ignore degenerate faces and near-vertical barriers.
        valid = abs(normal[:,1]) > np.maximum(1e-10, .2*np.linalg.norm(normal,axis=1))
        tri, ab, ac, normal = tri[valid], ab[valid], ac[valid], normal[valid]
        self.material = np.concatenate(materials)[valid]
        self.grip = grip_table[self.material]
        self.origin = tri[:,0]
        denom = -normal[:,1]
        self.bary_u = np.column_stack((ac[:,2], -ac[:,0])) / denom[:,None]
        self.bary_v = np.column_stack((-ab[:,2], ab[:,0])) / denom[:,None]
        self.slopes = -normal[:,(0,2)] / normal[:,1,None]
        buckets, wide = defaultdict(list), []
        low = np.floor(tri.min(axis=1)[:,(0,2)] / self.cell_size).astype(int)
        high = np.floor(tri.max(axis=1)[:,(0,2)] / self.cell_size).astype(int)
        for i, ((xmin, zmin), (xmax, zmax)) in enumerate(zip(low, high)):
            if (xmax-xmin+1)*(zmax-zmin+1) > 128:
                wide.append(i)
                continue
            for x in range(xmin, xmax+1):
                for z in range(zmin, zmax+1):
                    buckets[x,z].append(i)
        self.wide = np.array(wide, dtype=np.intp)
        self.cells = {cell: np.array(ids+wide, dtype=np.intp) for cell, ids in buckets.items()}

    def sample(self, x, z, reference_y, with_sound=False):
        ids = self.cells.get((math.floor(x/self.cell_size), math.floor(z/self.cell_size)), self.wide)
        if not len(ids):
            return None
        dx = x-self.origin[ids,0]
        dz = z-self.origin[ids,2]
        u = self.bary_u[ids,0]*dx + self.bary_u[ids,1]*dz
        v = self.bary_v[ids,0]*dx + self.bary_v[ids,1]*dz
        inside = (u >= -1e-7) & (v >= -1e-7) & (u+v <= 1.0000001)
        if not inside.any():
            return None
        hits = ids[inside]
        slopes = self.slopes[hits]
        y = self.origin[hits,1] + slopes[:,0]*dx[inside] + slopes[:,1]*dz[inside]
        # Use the local racing line to distinguish bridge decks. Curbs and paint
        # can sit on top of pavement within the same layer; use its highest hit.
        closest = y[np.argmin(abs(y-reference_y))]
        layer = np.flatnonzero(abs(y-closest) < .3)
        local = layer[np.argmax(y[layer])]
        hit = hits[local]
        contact = (float(y[local]), float(self.grip[hit]), *map(float, slopes[local]))
        return (*contact, self.sounds[self.material[hit]]) if with_sound else contact
