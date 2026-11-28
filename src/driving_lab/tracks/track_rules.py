"""Run timing callbacks declared by the selected track against the local player."""
import math
from pathlib import Path
import re
import sys

import numpy as np
from lupa.lua54 import LuaError, LuaRuntime

from driving_lab.content.csp_config import sections
from driving_lab.ui.garage_setup import read_ini
from driving_lab.physics.ac_parameters import compound_suffix, graphics_mount, scalar
from driving_lab.content.kn5 import load_kn5


def vector(values):
    return dict(zip(("x", "y", "z"), (float(v) for v in values)))


def ini_vector(raw, default):
    if not raw:
        return np.array(default, dtype=float)
    values = [float(v) for v in raw.split(",")]
    if len(values) != 3 or not all(map(math.isfinite, values)):
        raise ValueError("Invalid car collider vector")
    return np.array(values)


def vehicle_shape(directory, params, *, relative_to_cg=False):
    data = directory / "data" if directory else None
    tyres = read_ini(data / "tyres.ini") if data else {}
    boxes_ini = read_ini(data / "colliders.ini") if data else {}
    car_ini = read_ini(data / "car.ini").get("BASIC", {}) if data else {}
    suffix = compound_suffix(tyres)
    tyre_sections = [tyres.get(axle + suffix, tyres.get(axle, {})) for axle in ("FRONT", "REAR")]
    radii = (params.front_wheel_radius_m, params.rear_wheel_radius_m)
    widths = [scalar(s, "WIDTH", .20) for s in tyre_sections]
    tracks = (params.front_track_m, params.rear_track_m)
    cg = np.array([params.cg_offset_left_m, params.cg_offset_up_m, params.cg_offset_forward_m])
    origin = cg if relative_to_cg else np.zeros(3)
    ground_offset = params.cg_height_m - cg[1] + origin[1]
    wheels, boxes, corners = [], [], []
    for i in range(4):
        axle = i // 2
        track = tracks[axle]
        width = widths[axle] if widths[axle] > 0 else .20
        p = np.array([track * (.5 if i % 2 == 0 else -.5) - origin[0], radii[axle] - ground_offset,
                      params.wheelbase_m * ((1 if axle == 0 else 0) - params.front_weight_fraction)
                      + cg[2] - origin[2]])
        half = np.array([width/2, radii[axle], radii[axle]])
        wheels.append(dict(position=vector(p), radius=radii[axle], width=width))
        corners.extend((p-half, p+half))
    for section, config in boxes_ini.items():
        if not section.startswith("COLLIDER_") or "SIZE" not in config:
            continue
        p = ini_vector(config.get("CENTRE"), (0, 0, 0)) - origin
        size = ini_vector(config["SIZE"], (0, 0, 0))
        if min(size) > 0:
            boxes.append(dict(position=vector(p), size=vector(size)))
            corners.extend((p-size/2, p+size/2))
    hull = []
    if directory and (directory / "collider.kn5").is_file():
        meshes = []
        # A dedicated collision file can have no materials or visible meshes.
        try:
            load_kn5(directory / "collider.kn5", geometry=False, physics_meshes=meshes, car_collider=True)
        except (OSError, ValueError) as error:
            meshes.clear()
            print(f"driving-lab: collider.kn5: {error}; using body boxes and wheel dimensions", file=sys.stderr)
        mount = graphics_mount(car_ini)
        for _, vertices, faces in meshes:
            vertices = vertices @ mount[:3,:3].T + mount[:3,3] - origin
            corners.extend((vertices.min(axis=0), vertices.max(axis=0)))
            hull.append(vertices[faces])
    low, high = np.min(corners,axis=0), np.max(corners,axis=0)
    geometry = dict(wheels=wheels, boxes=boxes, size=vector(high-low), center=vector((high+low)/2))
    return geometry, ground_offset, np.concatenate(hull) if hull else np.empty((0,3,3))


def script_paths(directory):
    if directory is None:
        return []
    path = directory / "ext_config.ini"
    if not path.resolve().is_relative_to(directory):
        raise ValueError("Track configuration points outside its extension directory")
    return [fields["SCRIPT"].strip().strip('"') for key, fields in sections(path)
            if key.startswith("SCRIPT_") and fields.get("ACTIVE","1").strip().lower() not in ("0","false")
            and fields.get("SCRIPT")]


def deny_attributes(obj, name, setting):
    raise AttributeError("Python attributes are unavailable to track scripts")


def storage_field(key):
    return re.split(r"[.:/]", key)[-1]


class TrackRules:
    def __init__(self, track_dir, car_dir, car_id, track_id, vehicle_parameters):
        self.issues = []
        self.events = {}
        self.penalty_s = 0.
        self.last_valid = True
        self.incidents = []
        self.last_incidents = []
        self._tagged_incidents = []
        self._added = []
        self.message = None
        self._run = None
        self._params = vehicle_parameters
        self._origin = np.zeros(3)
        self._axes = np.eye(3)
        self._height = 0.
        self._started = False
        self._ground = 0.
        self._lap_number = 0
        self._active_count = 0
        self._vm = None
        directory = (Path(track_dir)/"extension").resolve() if track_dir else None
        try:
            scripts = script_paths(directory)
            if not scripts:
                return
            geometry, self._height, hull = vehicle_shape(Path(car_dir) if car_dir else None, vehicle_parameters)
            self._a = hull[:,0]
            self._edges1, self._edges2 = hull[:,1]-self._a, hull[:,2]-self._a
            if len(hull):
                self._low, self._high = np.min(hull,axis=(0,1)), np.max(hull,axis=(0,1))
            geometry["scripts"] = scripts
            self._vm = LuaRuntime(register_eval=False, register_builtins=False,
                                  attribute_filter=deny_attributes, max_memory=64*1024**2)
            self._run = self._vm.execute(Path(__file__).with_name("track_host.lua").read_text(),
                                         str(car_id), str(track_id),
                                         self._vm.table_from(geometry, recursive=True), self._raycast)
            for script in scripts:
                try:
                    script_file = (directory/script).resolve(strict=True)
                    if not script_file.is_relative_to(directory) or script_file.suffix.lower() != ".lua":
                        raise ValueError("Invalid track script path")
                    sources = {}
                    size = 0
                    for path in script_file.parent.glob("*.lua"):
                        if path.is_file() and path.resolve().is_relative_to(directory):
                            size += path.stat().st_size
                            if size > 32 * 1024**2:
                                raise ValueError("Track script package is too large")
                            sources[path.stem] = path.read_text(encoding="utf-8-sig", errors="replace")
                    errors = len(self.issues)
                    self._dispatch("install", dict(id=script, sources=sources, entry=script_file.stem))
                    if errors == len(self.issues):
                        self._active_count += 1
                except (OSError, LuaError, ValueError) as exc:
                    self.issues.append(f"{script}: {exc}")
        except (OSError, LuaError, ValueError) as exc:
            self.issues.append(f"Track rules: {exc}")
            self._run = None

    def _raycast(self, x,y,z, dx,dy,dz, length):
        """Intersect a finite world-space ray with the posed collider KN5 triangles."""
        if not len(self._a) or not all(isinstance(v, (int, float)) and math.isfinite(v)
                                       for v in (x, y, z, dx, dy, dz, length)) or length <= 0:
            return -1.
        origin = self._axes @ (np.array((x,y,z)) - self._origin)
        direction = self._axes @ (dx,dy,dz)
        end = origin + direction*length
        if np.any(np.minimum(origin,end)>self._high) or np.any(np.maximum(origin,end)<self._low):
            return -1.
        p = np.cross(direction,self._edges2)
        det = np.einsum("ij,ij->i",self._edges1,p)
        valid = np.abs(det)>1e-10
        inv = np.divide(1.,det,out=np.zeros_like(det),where=valid)
        diff = origin-self._a
        u = np.einsum("ij,ij->i",diff,p)*inv
        q = np.cross(diff,self._edges1)
        v = q@direction*inv
        t = np.einsum("ij,ij->i",self._edges2,q)*inv
        valid &= (u>=0) & (v>=0) & (u+v<=1) & (t>=0) & (t<=length)
        return float(t[valid].min()) if valid.any() else -1.

    def _dispatch(self, op, frame=None, dt=0.):
        self._added = []
        if self._run is None:
            return {}
        try:
            out = self._run(op, self._vm.table_from(frame,recursive=True) if frame else None, dt)
            for name, err in out.errors.items():
                self.issues.append(f"{name}: {str(err).splitlines()[0]}")
            changes = {key:value for key,value in out["values"].items()
                       if isinstance(key,str) and isinstance(value,(bool,int,float,str))}
            self.events.update(changes)
            for key, removed in out.removed.items():
                if removed:
                    self.events.pop(key, None)
            for i in range(1,len(out.penalties)+1):
                entry = out.penalties[i]
                delta = entry.delta
                if delta < 0:
                    self._tagged_incidents = [(k,v) for k,v in self._tagged_incidents if k != entry.key]
                elif math.isfinite(delta):
                    incident = dict(seconds=float(delta), reason=entry.reason or "Track rule")
                    self._tagged_incidents.append((entry.key,incident))
                    self._added.append(incident)
            self.incidents = [incident for _,incident in self._tagged_incidents]
            if out.message:
                self.message = (out.message[1],out.message[2])
            return changes
        except (ValueError, LuaError, TypeError) as exc:
            self.issues.append(f"Track rules: {exc}")
            self._run = None
            return {}

    def _frame(self, state, ground):
        self._ground = ground
        sn, cs = math.sin(state.heading), math.cos(state.heading)
        self._axes[:] = getattr(state, "chassis_axes", ((cs,0,-sn), (0,1,0), (sn,0,cs)))
        dx, dz = self._params.cg_plan_offset(state.heading)
        self._origin[:] = getattr(state, "chassis_world_m", (state.x-dx, ground+self._height, state.z-dz))
        visual = [getattr(state, f"position_ac_world_{axis}_m", fallback)
                  for axis, fallback in zip("xyz", self._origin)]
        return dict(position=vector(visual), chassis=vector(self._origin), time=state.time_s,
                    ballast=getattr(state, "ballast_kg", 0.),
                    side=vector(self._axes[0]), up=vector(self._axes[1]), look=vector(self._axes[2]),
                    speed=state.speed_kmh, heading=state.heading, number=getattr(state,"lap",self._lap_number),
                    steering=getattr(state, "wheel_steer_rad", (0.,)*4),
                    hubs=[vector(hub) for hub in getattr(state, "wheel_hub_positions_m", ())],
                    travel=getattr(state, "wheel_suspension_design_travel_m",
                                   getattr(state, "wheel_suspension_travel_m", (0.,)*4)),
                    sections=getattr(state, "wheel_surface_indices", (-1,)*4),
                    valid=getattr(state,"is_lap_valid",True))

    def _current(self):
        return sum(v for k,v in self.events.items()
                   if storage_field(k) == "currentPenaltySeconds" and isinstance(v,(int,float))
                   and math.isfinite(v) and v>=0)

    def update(self, state, dt, ground):
        if not self._active_count or self._run is None:
            return
        frame = self._frame(state,ground)
        if not self._started:
            self._dispatch("start",frame)
            self._started = True
        self._dispatch("update",frame,dt)
        self.penalty_s = self._current()

    def arm(self, state):
        """Deliver AC's out-lap boundary before starting the first measured lap."""
        if self._run is not None:
            frame = self._frame(state,self._ground)
            frame.update(number=0,raw=max(1,round(state.time_s*1000)))
            self._dispatch("lap",frame)
        self._tagged_incidents.clear()
        self.incidents = []
        self.last_incidents = []
        self.penalty_s = self._current()

    def finish_lap(self, number, raw_ms, state, valid=True):
        """Return the penalty in seconds, including penalties awarded at the line."""
        self.last_valid = bool(valid) and not self.issues
        self._lap_number = int(number)
        self.last_incidents = list(self.incidents)
        before = self.penalty_s
        if self._run is None:
            return before
        frame = self._frame(state,self._ground)
        frame.update(number=int(number), raw=int(raw_ms), valid=bool(valid))
        written = self._dispatch("lap",frame)
        self.last_incidents.extend(self._added)
        self.last_valid &= not self.issues
        self.penalty_s = self._current()
        results = []
        for key,raw in written.items():
            if storage_field(key) != "lastRawMs" or raw != frame["raw"]:
                continue
            prefix = key[:-len("lastRawMs")]
            adjusted = written.get(prefix+"lastAdjustedMs")
            if isinstance(adjusted,(float,int)) and math.isfinite(adjusted) and adjusted>=raw:
                results.append((adjusted-raw)/1000)
                self.last_valid &= bool(written.get(prefix+"lastValid",valid))
        return sum(results) if results else before + sum(e["seconds"] for e in self._added)

    def jumped(self, state, ground):
        if self._run is not None:
            self._dispatch("jump",self._frame(state,ground))
            self.penalty_s=self._current()

    def close(self):
        self._dispatch("release")
        self._run=self._vm=None
