"""Swept horizontal car contacts against height-clipped static track triangles."""

import itertools
import math
from dataclasses import dataclass

import numpy as np

from driving_lab.tracks.track_rules import vehicle_shape

SKIN = 0.0003  # Metres of separation prevent resting-contact jitter.


def hull(points):
    """Monotone chain in left/forward coordinates; flat faces reduce to line segments."""
    pts = sorted(set(map(tuple, points)))
    if len(pts) < 3:
        return np.asarray(pts, dtype=float).reshape(-1, 2)

    def chain(sequence):
        out = []
        for p in sequence:
            while len(out) >= 2:
                a, b = out[-2:]
                cross = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
                if cross > 1e-10:
                    break
                out.pop()
            out.append(p)
        return out

    return np.asarray(chain(pts)[:-1] + chain(reversed(pts))[:-1])


def slice_height(triangle, low, high):
    """Clip a triangle to the car part's vertical slab before projecting onto X/Z."""
    points = [p for p in triangle if low <= p[1] <= high]
    for i in range(3):
        a, b = triangle[i], triangle[(i + 1) % 3]
        for level in (low, high):
            if (a[1] < level < b[1]) or (b[1] < level < a[1]):
                points.append(a + ((level - a[1]) / (b[1] - a[1])) * (b - a))
    return [p[[0, 2]] for p in points]


def axes_of(polygon):
    if len(polygon) < 2:
        return np.empty((0, 2))
    edge = np.roll(polygon, -1, axis=0) - polygon
    length = np.linalg.norm(edge, axis=1)
    edge = edge[length > 1e-9] / length[length > 1e-9, None]
    return np.column_stack((edge[:, 1], -edge[:, 0]))


@dataclass
class Prism:
    outline: np.ndarray
    bottom: float
    top: float
    wheel: int = -1

    def __post_init__(self):
        self.axes = axes_of(self.outline)
        self.radius = float(np.linalg.norm(self.outline, axis=1).max())
        self.center = (self.outline.min(axis=0) + self.outline.max(axis=0)) / 2
        self.span = float(np.linalg.norm(self.outline - self.center, axis=1).max())

    @classmethod
    def box(cls, x, z, width, length, bottom, top, wheel=-1):
        w, l = width / 2, length / 2
        return cls(
            np.array([[x - w, z - l], [x + w, z - l], [x + w, z + l], [x - w, z + l]]),
            bottom,
            top,
            wheel,
        )


def rotation(heading):
    sn, cs = math.sin(heading), math.cos(heading)
    return np.array([[cs, -sn], [sn, cs]])


@dataclass
class Hit:
    time: float
    normal: np.ndarray
    point: np.ndarray
    depth: float
    half_span: float


def next_plane_entry(vertices, normal, distance, velocity, turn, duration, clearance):
    """Earliest vertex crossing of a fixed separating plane on a rotating trajectory.

    Signed distance is a sinusoid plus a linear translation. Its stationary
    points split the arc into monotone intervals, including an initial touch
    which moves away before a different corner reaches the same plane.
    """
    first = math.inf
    for x, z in vertices:
        a = x * normal[0] + z * normal[1]
        b = z * normal[0] - x * normal[1]
        level = min(0.0, distance + a) - clearance

        def gap(t, a=a, b=b, level=level):
            return distance + velocity * t + a * math.cos(turn * t) + b * math.sin(turn * t) - level

        radius = math.hypot(a, b)
        # No vertex can cover more than its radius in normal projection.
        # After the translation brings that envelope into range, one revolution
        # includes its nearest point. This also bounds work for extreme spin.
        start = max(0.0, (distance - radius - level) / -velocity) if velocity < 0 else 0.0
        length = min(duration, first, start + math.tau / abs(turn))
        if start >= length:
            continue
        critical = [start, length]
        amplitude = radius * turn
        if abs(amplitude) > abs(velocity):
            phase = math.atan2(a, b)
            angle = math.acos(-velocity / amplitude)
            low, high = sorted((turn * start, turn * length))
            for base in (angle - phase, -angle - phase):
                k = math.ceil((low - base) / math.tau)
                while base + k * math.tau < high:
                    when = (base + k * math.tau) / turn
                    if start < when < length:
                        critical.append(when)
                    k += 1
        for lo, hi in itertools.pairwise(sorted(critical)):
            if gap(hi) < 0:
                for _ in range(30):
                    mid = (lo + hi) / 2
                    if gap(mid) < 0:
                        hi = mid
                    else:
                        lo = mid
                first = hi
                break
    return first


def sweep_faces(part, triangles, origin, heading, travel, turn, latest):
    """Conservative SAT advancement of a rotating convex part, batched per face.

    Clipping a triangle to a height slab leaves its projected edges plus cut
    edges parallel to the intersection of its plane with a horizontal plane.
    Testing these normals and the car edge normals covers the clipped polygon,
    including a vertical face which projects to a single segment.
    """
    xz = triangles[:, :, [0, 2]] - origin
    y = triangles[:, :, 1]
    next_y = np.roll(y, -1, axis=1)
    edges = np.roll(xz, -1, axis=1) - xz
    points = [xz]
    present = [(y >= part.bottom) & (y <= part.top)]
    for level in (part.bottom, part.top):
        fraction = np.divide(level - y, next_y - y, out=np.zeros_like(y), where=next_y != y)
        points.append(xz + fraction[:, :, None] * edges)
        present.append((next_y != y) & (fraction >= 0.0) & (fraction <= 1.0))
    points = np.concatenate(points, axis=1)
    present = np.concatenate(present, axis=1)
    edges_normal = np.stack((edges[:, :, 1], -edges[:, :, 0]), axis=2)
    face_normal = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])[
        :, [0, 2]
    ]
    fixed_axes = np.concatenate((edges_normal, face_normal[:, None, :]), axis=1)
    lengths = np.linalg.norm(fixed_axes, axis=2)
    fixed_axes /= np.maximum(lengths[:, :, None], 1e-12)
    indices = np.flatnonzero(present.any(axis=1))
    times = np.zeros(len(indices))
    hits = []
    for iteration in range(32):
        if not len(indices):
            break
        sn, cs = np.sin(heading + times * turn), np.cos(heading + times * turn)
        rot = np.stack((cs, -sn, sn, cs), axis=1).reshape(-1, 2, 2)
        body = part.outline @ rot
        center = times[:, None] * travel
        axes = np.concatenate((part.axes @ rot, fixed_axes[indices]), axis=1)
        transposed = axes.transpose(0, 2, 1)
        car_projection = (body + center[:, None, :]) @ transposed
        face_projection = points[indices] @ transposed
        mask = present[indices, :, None]
        face_low = np.where(mask, face_projection, 1e30).min(axis=1)
        face_high = np.where(mask, face_projection, -1e30).max(axis=1)
        gap_a = car_projection.min(axis=1) - face_high
        gap_b = face_low - car_projection.max(axis=1)
        gaps = np.maximum(gap_a, gap_b)
        gaps[:, len(part.axes) :] = np.where(
            lengths[indices] > 1e-9, gaps[:, len(part.axes) :], -np.inf
        )
        strongest = np.argmax(gaps, axis=1)
        gap = gaps[np.arange(len(times)), strongest]
        touching = gap <= 2e-7
        revisit, revisit_times = [], []
        if touching.any():
            hit_idx = np.flatnonzero(touching)
            axis_idx = strongest[hit_idx]
            normal = (
                axes[hit_idx, axis_idx]
                * np.where(gap_a[hit_idx, axis_idx] >= gap_b[hit_idx, axis_idx], 1.0, -1.0)[:, None]
            )
            tangent = np.column_stack((normal[:, 1], -normal[:, 0]))
            mv = body[hit_idx] + center[hit_idx, None, :]
            fixed = points[indices[hit_idx]]
            fixed_mask = present[indices[hit_idx]]
            mv_n = (mv @ normal[:, :, None])[:, :, 0]
            fixed_n = np.where(fixed_mask, (fixed @ normal[:, :, None])[:, :, 0], -1e30)
            plane = fixed_n.max(axis=1)
            car_support = mv_n <= mv_n.min(axis=1)[:, None] + 2e-5
            wall_support = fixed_n >= plane[:, None] - 2e-5
            mv_t, fixed_t = (mv @ tangent[:, :, None])[:, :, 0], (fixed @ tangent[:, :, None])[:, :, 0]
            lo = np.maximum(
                np.where(car_support, mv_t, 1e30).min(axis=1),
                np.where(wall_support, fixed_t, 1e30).min(axis=1),
            )
            hi = np.minimum(
                np.where(car_support, mv_t, -1e30).max(axis=1),
                np.where(wall_support, fixed_t, -1e30).max(axis=1),
            )
            cg_t = (center[hit_idx] * tangent).sum(axis=1)
            offset = (lo + hi) / 2
            half_span = np.maximum(0.0, (hi - lo) / 2)
            # Even when the centre of a touching bumper moves parallel to a
            # wall, yaw can swing one of its two endpoints through it.
            closing = normal @ travel - turn * (offset - cg_t) - abs(turn) * half_span
            depth = np.maximum(0.0, -gap[hit_idx])
            valid = (closing < -1e-10) | (depth >= SKIN * 0.25)
            if valid.any():
                local_times = times[hit_idx]
                latest = min(latest, local_times[valid].min())
                for i in np.flatnonzero(valid & (local_times <= latest + 1e-5)):
                    point = origin + tangent[i] * offset[i] + normal[i] * plane[i]
                    hits.append(Hit(local_times[i], normal[i], point, depth[i], half_span[i]))
            if turn:
                for i in np.flatnonzero(~valid):
                    row = hit_idx[i]
                    remaining = latest - times[row]
                    if remaining <= 0.0:
                        continue
                    delta = next_plane_entry(
                        body[row],
                        normal[i],
                        center[row] @ normal[i] - plane[i],
                        travel @ normal[i],
                        turn,
                        remaining,
                        1e-6,
                    )
                    if math.isfinite(delta):
                        revisit.append(indices[row])
                        revisit_times.append(times[row] + delta)
        apart = np.flatnonzero(~touching)
        if not len(apart):
            indices = np.array(revisit, dtype=np.intp)
            times = np.array(revisit_times)
            continue
        # For each separating axis every vertex starts on the same side.
        # Linear velocity plus a rotational Taylor bound limits how soon any
        # vertex can reach the face interval, including between solver ticks.
        signs = np.where(gap_a[apart] >= gap_b[apart], 1.0, -1.0)
        if turn:
            outward = transposed[apart] * signs[:, None, :]
            velocity = travel + turn * np.stack((body[apart, :, 1], -body[apart, :, 0]), axis=2)
            closure = (
                -(velocity @ outward)
                + (0.5 * part.radius * turn * turn * (1 - times[apart]))[:, None, None]
            )
            dist = np.where(
                signs[:, None, :] > 0,
                car_projection[apart] - face_high[apart, None, :],
                face_low[apart, None, :] - car_projection[apart],
            )
            bounded = np.divide(
                dist - 1e-8, closure, out=np.full_like(dist, np.inf), where=closure > 1e-12
            )
            axis_time = bounded.min(axis=1)
        else:
            closure = -(axes[apart] @ travel) * signs
            axis_time = np.divide(
                gaps[apart] - 1e-8, closure, out=np.full_like(closure, np.inf), where=closure > 1e-12
            )
        delta = np.where(gaps[apart] > 2e-7, axis_time, 0.0).max(axis=1)
        if turn and iteration >= 5:
            # Near an angular grazing minimum the derivative bound can converge
            # slowly. Advance to the actual crossing of the strongest plane.
            for k, row in enumerate(apart):
                axis = strongest[row]
                side = 1 if gap_a[row, axis] >= gap_b[row, axis] else -1
                normal = side * axes[row, axis]
                plane = face_high[row, axis] if side == 1 else -face_low[row, axis]
                delta[k] = next_plane_entry(
                    body[row],
                    normal,
                    center[row] @ normal - plane,
                    travel @ normal,
                    turn,
                    latest - times[row],
                    1e-8,
                )
        next_t = times[apart] + delta
        feasible = next_t <= latest + 1e-10
        indices = indices[apart[feasible]]
        times = np.minimum(latest, next_t[feasible])
        if revisit:
            indices = np.concatenate((indices, revisit))
            times = np.concatenate((times, revisit_times))
    return [hit for hit in hits if hit.time <= latest + 1e-5]


class CollisionBody:
    def __init__(self, parts):
        self.parts = parts
        self.radius = max(p.radius if p.wheel < 0 else np.linalg.norm(p.center) + p.span for p in parts)
        self.bottom = min(p.bottom for p in parts)
        self.top = max(p.top for p in parts)

    @classmethod
    def from_car(cls, car_dir, params):
        shape, height, triangles = vehicle_shape(car_dir, params, relative_to_cg=True)
        parts = []
        if len(triangles):
            low, high = triangles[:, :, 1].min(axis=1), triangles[:, :, 1].max(axis=1)
            # Recover the hull's actual horizontal outline at each height. A high
            # gantry should miss a low nose even when it overlaps its X/Z footprint.
            levels = np.linspace(low.min(), high.max(), 5)
            for floor, roof in itertools.pairwise(levels):
                points = []
                for tri in triangles[(low <= roof) & (high >= floor)]:
                    points.extend(slice_height(tri, floor, roof))
                poly = hull(points)
                if len(poly) >= 3 and roof > floor:
                    parts.append(Prism(poly, height + floor, height + roof))
        for box in shape["boxes"]:
            center, size = box["position"], box["size"]
            bottom = height + center["y"] - size["y"] / 2
            parts.append(
                Prism.box(center["x"], center["z"], size["x"], size["z"], bottom, bottom + size["y"])
            )
        if not parts:
            wheelbase = params.wheelbase_m
            front, rear = params.front_wheel_radius_m, params.rear_wheel_radius_m
            z = wheelbase * (0.5 - params.front_weight_fraction) + (front - rear) / 2
            parts.append(
                Prism.box(
                    0.0,
                    z,
                    min(params.front_track_m, params.rear_track_m),
                    wheelbase + front + rear,
                    min(front, rear) * 0.4,
                    max(front, rear) * 3.5,
                )
            )
        for i, w in enumerate(shape["wheels"]):
            p, radius = w["position"], w["radius"]
            parts.append(
                Prism.box(
                    p["x"],
                    p["z"],
                    w["width"],
                    2 * radius,
                    height + p["y"] - radius,
                    height + p["y"] + radius,
                    i,
                )
            )
        from driving_lab.physics.ground_contact import Underbody
        result = cls(parts)
        result.underbody = Underbody(triangles, shape["boxes"])
        return result

    def _parts(self, wheel_angles):
        for part in self.parts:
            if part.wheel >= 0 and wheel_angles[part.wheel]:
                rot = rotation(wheel_angles[part.wheel])
                yield Prism((part.outline - part.center) @ rot + part.center, part.bottom, part.top)
            else:
                yield part

    def _cast(self, parts, triangles, origin, heading, travel, turn):
        tris, lows, highs = triangles
        hits = []
        earliest = 1.0
        rot = rotation(heading)
        for part in parts:
            center = part.center @ rot + origin
            # A part's bounds are much tighter than the broad-phase swept car.
            spin = abs(turn) * part.radius
            span = part.span + spin + SKIN
            lo = np.minimum(center, center + travel) - span
            hi = np.maximum(center, center + travel) + span
            candidates = np.flatnonzero(
                (highs[:, 1] >= part.bottom)
                & (lows[:, 1] <= part.top)
                & (highs[:, 0] >= lo[0])
                & (lows[:, 0] <= hi[0])
                & (highs[:, 2] >= lo[1])
                & (lows[:, 2] <= hi[1])
            )
            if not len(candidates):
                continue
            axes = part.axes @ rot
            shape = (part.outline @ rot + origin) @ axes.T
            face = tris[candidates][:, :, [0, 2]] @ axes.T
            delta = axes @ travel
            before = np.maximum(0.0, face.min(axis=1) - shape.max(axis=0) - 2e-7)
            behind = np.maximum(0.0, shape.min(axis=0) - face.max(axis=1) - 2e-7)
            entry = np.maximum(
                before / np.maximum(1e-15, delta + spin), behind / np.maximum(1e-15, -delta + spin)
            ).max(axis=1)
            order = np.argsort(entry)
            for begin in range(0, len(order), 128):
                if entry[order[begin]] > earliest + 1e-5:
                    break
                block = order[begin : begin + 128]
                batch = tris[candidates[block[entry[block] <= earliest + 1e-5]]]
                found = sweep_faces(part, batch, origin, heading, travel, turn, earliest)
                if found:
                    hits.extend(found)
                    earliest = min(earliest, min(h.time for h in found))
        return [h for h in hits if h.time <= earliest + 1e-5]

    def _nearby(self, obstacles, origin, travel, ground_origin, ground_y, gradient):
        radius = self.radius + SKIN
        end = origin + travel
        lo, hi = np.minimum(origin, end) - radius, np.maximum(origin, end) + radius
        rise = (radius + np.linalg.norm(travel)) * np.linalg.norm(gradient)
        y = ground_y + (origin - ground_origin) @ gradient
        tris = obstacles.candidates(
            lo[0], lo[1], hi[0], hi[1], y + self.bottom - rise, y + self.top + rise
        )
        if not len(tris):
            return None
        # Slice in a road-relative vertical frame for banked surfaces.
        tris = np.asarray(tris, dtype=float).copy()
        tris[:, :, 1] -= ground_y + (tris[:, :, [0, 2]] - ground_origin) @ gradient
        return tris, tris.min(axis=1), tris.max(axis=1)

    def resolve(self, vehicle, previous, obstacles, ground_y, dt):
        """Correct the integrated vehicle in-place. Return peak impact speed, or None on free motion."""
        origin = np.array([previous.x, previous.z], dtype=float)
        heading = previous.heading
        travel = np.array([vehicle.x, vehicle.z]) - origin
        turn = vehicle.heading - heading
        grade, crossfall = vehicle.road_gradient
        gradient = np.array([crossfall, grade]) @ rotation(heading)
        ground_origin = origin.copy()
        triangles = self._nearby(obstacles, origin, travel, ground_origin, ground_y, gradient)
        if triangles is None:
            return None
        parts = list(self._parts(vehicle.wheel_steer_rad))
        velocity = np.array([vehicle.v, vehicle.u]) @ rotation(vehicle.heading)
        yaw = vehicle.yaw_rate
        remaining = dt
        peak = None
        m, inertia = vehicle.parameters.mass_kg, vehicle.parameters.yaw_inertia_kgm2
        for _ in range(6):
            hits = (
                self._cast(parts, triangles, origin, heading, travel, turn)
                if triangles is not None
                else []
            )
            if not hits:
                if peak is None:
                    return None
                origin += travel
                heading += turn
                break
            fraction = min(h.time for h in hits)
            origin += fraction * travel
            heading += fraction * turn
            remaining *= 1 - fraction
            # Adjacent wall triangles can split a single bumper contact. Combine
            # coplanar normal constraints before computing the yaw impulse.
            groups = []
            for hit in hits:
                for group in groups:
                    if group[0].normal @ hit.normal > 0.9999:
                        group.append(hit)
                        break
                else:
                    groups.append([hit])
            for group in groups:
                normal = group[0].normal
                tangent = np.array([normal[1], -normal[0]])
                points = np.array([h.point for h in group])
                offsets = (points - origin) @ tangent
                half_spans = np.array([h.half_span for h in group])
                lo = np.min(offsets - half_spans)
                hi = np.max(offsets + half_spans)
                normal_speed = velocity @ normal
                # A distributed impulse along a flat bumper can stop both
                # translation and yaw if its centre of pressure lies on the
                # actual contact span. Otherwise only the closing endpoint acts.
                if normal_speed < -1e-10:
                    offset = np.clip(yaw * inertia / (-m * normal_speed), lo, hi)
                else:
                    offset = hi if yaw > 0 else lo
                arm_n = -float(offset)
                arm_t = float((points[0] - origin) @ normal)
                vn = normal_speed + yaw * arm_n
                peak = max(peak or 0.0, -vn)
                if vn < 0.0:
                    impulse = -vn / (1 / m + arm_n**2 / inertia)
                    velocity += impulse * normal / m
                    yaw += impulse * arm_n / inertia
                    vt = velocity @ tangent + yaw * arm_t
                    drag = float(
                        np.clip(-vt / (1 / m + arm_t**2 / inertia), -0.20 * impulse, 0.20 * impulse)
                    )
                    velocity += drag * tangent / m
                    yaw += drag * arm_t / inertia
                origin += (max(h.depth for h in group) + SKIN) * normal
            travel = remaining * velocity
            turn = remaining * yaw
            # A deflection can lead into a new broad-phase region this same step.
            triangles = self._nearby(obstacles, origin, travel, ground_origin, ground_y, gradient)
        vehicle.x, vehicle.z = map(float, origin)
        vehicle.heading = heading
        vehicle.v, vehicle.u = map(float, velocity @ rotation(heading).T)
        vehicle.yaw_rate = float(yaw)
        return peak
