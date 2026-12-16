"""Unilateral contact between an authored car body and the driveable mesh."""
import math

import numpy as np

from driving_lab.tracks.road_query import above_road


def _cross(a, b):
    return a[...,0]*b[...,1] - a[...,1]*b[...,0]


def _overlap_vertices(subject, clip):
    """Clip all candidate horizontal triangle pairs, preserving edge intersections."""
    vertices = subject
    counts = np.full(len(clip), 3)
    rows = np.arange(len(clip))[:,None]
    sign = np.where(_cross(clip[:,1]-clip[:,0], clip[:,2]-clip[:,0]) >= 0, 1., -1.)
    for edge in range(3):
        origin = clip[:,edge,None,:]
        along = clip[:,(edge+1)%3,None,:] - origin
        slot = np.arange(vertices.shape[1])
        valid = slot < counts[:,None]
        prev = vertices[rows, (slot-1) % np.maximum(counts[:,None],1)]
        before = sign[:,None] * _cross(along, prev-origin)
        after = sign[:,None] * _cross(along, vertices-origin)
        cross = valid & ((before < 0) != (after < 0))
        keep = valid & (after >= 0)
        ends = np.cumsum(cross.astype(int)+keep, axis=1)
        counts = ends[:,-1]
        if not np.any(counts):
            return np.empty(0, dtype=int), np.empty((0,2))
        out = np.zeros((len(clip), int(counts.max()), 2))
        i,j = np.where(cross)
        t = before[i,j] / (before[i,j]-after[i,j])
        out[i, ends[i,j]-1-keep[i,j]] = prev[i,j] + t[:,None]*(vertices[i,j]-prev[i,j])
        i,j = np.where(keep)
        out[i, ends[i,j]-1] = vertices[i,j]
        vertices = out
    pair, index = np.where(np.arange(vertices.shape[1]) < counts[:,None])
    return pair, vertices[pair,index]


class Underbody:
    def __init__(self, triangles, boxes):
        faces = list(triangles)
        box_tops = []
        for box in boxes:
            center = np.array([box["position"][k] for k in "xyz"])
            size = np.array([box["size"][k] for k in "xyz"])
            bottom = center + np.array([[-.5,-.5,-.5], [.5,-.5,-.5], [.5,-.5,.5], [-.5,-.5,.5]])*size
            faces.extend((bottom[[0,1,2]], bottom[[0,2,3]]))
            box_tops.extend(bottom + (0.,size[1],0.))
        self.faces = np.asarray(faces, dtype=float).reshape(-1, 3, 3)
        if len(self.faces):
            vertices = self.faces.reshape(-1,3)
            if box_tops:
                vertices = np.vstack((vertices, box_tops))
            self.radius = float(np.linalg.norm(vertices,axis=1).max())
            self.low = vertices.min(axis=0)
            self.high = vertices.max(axis=0)
            self.center = .5*(self.low+self.high)
            self.half_size = .5*(self.high-self.low)
            self.normals = np.cross(self.faces[:,1]-self.faces[:,0], self.faces[:,2]-self.faces[:,0])

    def contacts(self, surface, position, rotation, reference_height):
        if not len(self.faces):
            return []
        center = position + rotation @ self.center
        span = abs(rotation) @ self.half_size
        ids = surface.body_candidates(center-span, center+span)
        if not len(ids):
            return []
        world = np.ascontiguousarray(self.faces @ rotation.T + position, dtype=np.float64)
        normals = np.ascontiguousarray(self.normals @ rotation.T, dtype=np.float64)
        if above_road and above_road(surface._planes, ids.ctypes.data, len(ids),
                                     world.ctypes.data, normals.ctypes.data, len(world)):
            return []
        road = surface.triangles[ids]
        cl, ch = world.min(axis=1), world.max(axis=1)
        rl, rh = surface.low[ids], surface.high[ids]
        pairs = ((cl[:,None,1] < rh[:,1]) & (rl[:,0]<=ch[:,None,0]) & (rh[:,0]>=cl[:,None,0])
                 & (rl[:,2]<=ch[:,None,2]) & (rh[:,2]>=cl[:,None,2]) & (abs(normals[:,None,1])>1e-8))
        i,j = np.where(pairs)
        if not len(i):
            return []
        pair, point = _overlap_vertices(world[i,:,::2], road[j,:,::2])
        if not len(pair):
            return []
        i,j = i[pair],j[pair]
        n = normals[i]
        body_y = world[i,0,1] - ((point - world[i,0,::2])*n[:,::2]).sum(axis=1)/n[:,1]
        slope = surface.slopes[ids[j]]
        floor = road[j,0,1] + ((point-road[j,0,::2])*slope).sum(axis=1)
        valid = (floor > body_y) & (floor <= center[1]+span[1])
        if not np.any(valid):
            return []
        point, body_y, floor, slope = point[valid], body_y[valid], floor[valid], slope[valid]
        unique, inverse = np.unique(point, axis=0, return_inverse=True)
        active = abs(surface.geometric_heights(unique, reference_height)[inverse] - floor) <= 1e-4
        result = {}
        for pos,y,f,s in zip(point[active],body_y[active],floor[active],slope[active]):
            length = math.sqrt(1 + s @ s)
            depth = (f-y)/length
            key = (round(float(pos[0]),3), round(float(pos[1]),3))
            if key not in result or depth>result[key][0]:
                result[key] = (depth, np.array((pos[0],y,pos[1])), np.array((-s[0],1.,-s[1]))/length)
        return sorted(result.values(), key=lambda hit: -hit[0])

    def resolve(self, surface, vehicle, rotation, reference_height):
        body = vehicle.suspension
        origin = np.array((vehicle.x,body.body_height_m,vehicle.z))
        hits = self.contacts(surface, origin, rotation, reference_height)
        if not hits:
            return None
        p = vehicle.parameters
        sh, ch = math.sin(vehicle.heading), math.cos(vehicle.heading)
        left = np.array((ch,0.,-sh))
        forward = np.array((sh,0.,ch))
        # The yaw/planar model uses the total CG; roll, pitch and heave use
        # the sprung body. Tyre contact forces are already handled by the suspension.
        sprung = origin + rotation @ (body.sprung_y,0.,body.sprung_x)
        inv = np.array((1/p.mass_kg,1/p.mass_kg,1/p.yaw_inertia_kgm2,1/body.ms,1/body.ip,1/body.ir))
        velocity = np.array((vehicle.u,vehicle.v,vehicle.yaw_rate,body.dz,body.dp,body.dr))
        rows, depths = [], []
        for depth, point, n in hits:
            moment = np.cross(point-sprung,n)
            rows.append((n@forward,n@left,np.cross(point-origin,n)[1],n[1],-moment@left,moment@rotation[:,2]))
            depths.append(depth)
        rows = np.asarray(rows)
        effective = (rows**2) @ inv
        peak = max(0., -float((rows @ velocity).min()))
        correction = np.zeros(6)
        impulses = np.zeros(len(rows))
        projections = np.zeros(len(rows))
        # Projected Gauss-Seidel on the contact manifold. Accumulated impulses
        # may decrease as other contacts take over, but may never pull on the road.
        for _ in range(4):
            for i, (row, depth, weight) in enumerate(zip(rows, depths, effective)):
                impulse = max(-impulses[i], -(row @ velocity)/weight)
                impulses[i] += impulse
                velocity += inv*row*impulse
                projection = max(-projections[i], (depth-row @ correction)/weight)
                projections[i] += projection
                correction += inv*row*projection
        vehicle.u,vehicle.v,vehicle.yaw_rate,body.dz,body.dp,body.dr = map(float,velocity)
        du,dv,dh,dz,dp,dr = correction
        vehicle.x += sh*du+ch*dv
        vehicle.z += ch*du-sh*dv
        vehicle.heading += dh
        body.z += dz
        body.pitch_rad += dp
        body.roll_rad += dr
        body.travel_m = tuple(np.asarray(body.travel_m) - dz - np.asarray(body.x)*dp - np.asarray(body.y)*dr)
        return peak
