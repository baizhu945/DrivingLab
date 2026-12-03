"""Vertical wheel/hub and sprung-body dynamics about the static ride configuration."""
from bisect import bisect_right
from collections.abc import Mapping
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class AxleSuspension:
    hub_mass_kg: float
    wheel_rate_n_m: float
    bump: tuple
    rebound: tuple
    tyre_damping_ns_m: float = 0.
    roll_link_n_m: float = 0.
    heave_link_n_m: float = 0.
    bump_gap_m: float | None = None
    droop_gap_m: float | None = None
    stop_rate_n_m: float = 0.
    end_taper_mps: float = 0.
    end_release_mps: float = 0.
    rubber_gap_m: float = 0.
    rubber_curve: tuple = ()
    design_preload_n: float | None = None
    camber_per_m: float = 0.
    contact_inboard_per_m: float = 0.
    hub_forward_per_m: float = 0.
    upright_pitch_per_m: float = 0.
    flex_share: float = 0.
    flex_height_over_track: float = 0.
    flex_axis_rake: float = 0.


    @classmethod
    def from_config(cls, spec):
        if not isinstance(spec, Mapping):
            raise ValueError("Expected an axle suspension configuration")
        values = dict(spec)
        for name in ("bump", "rebound", "rubber_curve"):
            if name == "rubber_curve" and not values.get(name):
                continue
            try:
                curve = tuple(tuple(map(float, pair)) for pair in values[name])
            except (ValueError, KeyError, TypeError) as exc:
                raise ValueError("Invalid damper curve") from exc
            if (len(curve) < 2 or curve[0] != (0., 0.) or any(len(pair) != 2 or
                    not all(math.isfinite(x) and x >= 0 for x in pair) for pair in curve)
                    or any(a[0] >= b[0] for a, b in zip(curve, curve[1:]))):
                raise ValueError("Expected a nonnegative force vs piston-speed curve starting at zero")
            values[name] = curve
        try:
            obj = cls(**{k: v if k in ("bump", "rebound", "rubber_curve") or v is None else float(v)
                         for k,v in values.items()})
        except (ValueError, TypeError) as exc:
            raise ValueError("Invalid suspension parameters") from exc
        signed = ("camber_per_m", "contact_inboard_per_m", "hub_forward_per_m",
                  "upright_pitch_per_m", "flex_height_over_track", "flex_axis_rake")
        optional = ("bump_gap_m", "droop_gap_m", "design_preload_n")
        if (not all(math.isfinite(v) for k,v in vars(obj).items()
                    if k in optional and v is not None)
                or not all(v is not None and math.isfinite(v) and v >= 0 for k,v in vars(obj).items()
                    if k not in (*optional, *signed, "bump", "rebound", "rubber_curve"))
                or not all(math.isfinite(getattr(obj, k)) for k in signed)
                or obj.flex_share > 1.
                or min(obj.hub_mass_kg,obj.wheel_rate_n_m) <= 0):
            raise ValueError("Expected positive hub mass and wheel rate, and nonnegative suspension parameters")
        return obj

    def damper_force(self, velocity):
        curve = self.bump if velocity >= 0 else self.rebound
        speed = abs(velocity)
        idx = min(len(curve)-1, max(1, bisect_right(curve, (speed, math.inf))))
        a, b = curve[idx-1], curve[idx]
        # A LUT ends at its last force; scalar dampers have a final linear branch.
        # The importer extends the scalar branch beyond attainable wheel speeds.
        f = a[1] + (b[1]-a[1]) * min(1., (speed-a[0])/(b[0]-a[0]))
        return math.copysign(f, velocity)

    def stop_force(self, travel, velocity):
        """Wheel force and tangent stiffness of end limits and the independent rubber stop."""
        force = stiffness = 0.
        if self.bump_gap_m is not None and travel > self.bump_gap_m:
            overlap = travel - self.bump_gap_m
        elif self.droop_gap_m is not None and travel < -self.droop_gap_m:
            overlap = travel + self.droop_gap_m
        else:
            overlap = 0.
        if overlap:
            stiffness = self.stop_rate_n_m
            unloading = -velocity if overlap > 0 else velocity
            slow, fast = self.end_taper_mps, self.end_release_mps
            if fast > 0 and unloading >= fast:
                stiffness = 0.
            elif fast > slow and unloading > slow:
                stiffness *= (fast-unloading)/(fast-slow)
            force = overlap*stiffness
        gap = travel-self.rubber_gap_m
        if self.rubber_curve and gap > 0:
            curve = self.rubber_curve
            if gap >= curve[-1][0]:
                force += curve[-1][1]
            else:
                i = bisect_right(curve, (gap, math.inf))
                a,b = curve[i-1],curve[i]
                slope = (b[1]-a[1])/(b[0]-a[0])
                force += a[1]+slope*(gap-a[0])
                stiffness += slope
        return force,stiffness

    def static_travel(self, sprung_load):
        """Offset from design geometry at nominal loaded ride height."""
        if self.design_preload_n is None:
            return 0.
        k = self.wheel_rate_n_m + 2*self.heave_link_n_m
        target = sprung_load-self.design_preload_n
        linear = (target-self.stop_force(0.,0.)[0])/k
        lo,hi = sorted((0.,linear))
        for _ in range(40):
            mid = .5*(lo+hi)
            if k*mid+self.stop_force(mid,0.)[0] < target:
                lo = mid
            else:
                hi = mid
        return .5*(lo+hi)


class SuspensionDynamics:
    """One sprung mass (heave, pitch, roll) and four independently moving hub masses.

    Positions and spring forces are measured from the loaded, stationary configuration.
    The compression-only tyre acts between the measured road and the hub. The suspension
    transmits forces between hub and chassis. Pitch raises the nose; roll raises the left.
    """
    def __init__(self, p):
        self.axles = (p.front_suspension, p.rear_suspension)
        self.corners = tuple(a for a in self.axles for _ in range(2))
        self.m = tuple(a.hub_mass_kg for a in self.corners)
        self.ms = p.mass_kg - sum(self.m)
        if self.ms <= 0:
            raise ValueError("The sprung mass must exceed zero")
        self.reference_kt = np.array((p.front_tyre_rate_n_per_m,)*2 + (p.rear_tyre_rate_n_per_m,)*2)
        self.kt = self.reference_kt.copy()
        self.cold_pressure = np.array((p.front_tyre_cold_pressure_psi,)*2 + (p.rear_tyre_cold_pressure_psi,)*2)
        self.pressure_gain = np.array((p.front_tyre_pressure_spring_gain,)*2 + (p.rear_tyre_pressure_spring_gain,)*2)
        self.tyre_damping = np.array([a.tyre_damping_ns_m for a in self.corners])
        self.radii = (p.front_wheel_radius_m,)*2 + (p.rear_wheel_radius_m,)*2
        shares = np.array((p.front_weight_fraction,)*2 + (1-p.front_weight_fraction,)*2)
        self.nominal = .5*p.mass_kg*9.80665*shares
        x = [p.wheelbase_m * (1 - p.front_weight_fraction)]*2 + [-p.wheelbase_m*p.front_weight_fraction]*2
        y = [s*t - p.cg_offset_left_m for t in (p.front_track_m,p.rear_track_m) for s in (.5,-.5)]
        self.sprung_x = -sum(m*u for m,u in zip(self.m,x))/self.ms
        self.sprung_y = -sum(m*u for m,u in zip(self.m,y))/self.ms
        self.x = tuple(u-self.sprung_x for u in x)
        self.y = tuple(u-self.sprung_y for u in y)
        self.ip = p.pitch_inertia_kgm2 or self.ms*p.wheelbase_m**2/4
        self.ir = p.roll_inertia_kgm2 or self.ms*((p.front_track_m+p.rear_track_m)*.5)**2/4
        self.cg = p.cg_height_m
        self.arm = np.column_stack((np.ones(4), self.x, self.y))
        self.B = np.column_stack((-self.arm, np.eye(4)))
        self.mass = np.diag((self.ms, self.ip, self.ir, *self.m))
        self.corner_stiffness = np.diag([a.wheel_rate_n_m for a in self.corners])
        for axle,a in enumerate(self.axles):
            block = np.s_[2*axle:2*axle+2,2*axle:2*axle+2]
            self.corner_stiffness[block] += a.roll_link_n_m*np.array(((1,-1),(-1,1)))+a.heave_link_n_m
        self.base_stiffness = self.B.T @ self.corner_stiffness @ self.B
        self.static_travel = tuple(a.static_travel(f-m*9.80665)
                                   for a,f,m in zip(self.corners,self.nominal,self.m))
        self.static_stops = tuple(a.stop_force(q,0.)[0] for a,q in zip(self.corners,self.static_travel))
        self.max_h = .002
        self.ready = False

    def initialize(self, heights):
        self.datum = sum(heights)/4
        r = np.asarray(heights) - self.datum
        # Static equilibrium even on banked ground or when spawning with one
        # wheel on a kerb. The small linear solve runs once per reset.
        stiffness = self.base_stiffness.copy()
        stiffness[3:,3:] += np.diag(self.kt)
        # The nominal hub positions correspond to the reference (cold) tyre stiffness.
        tyre_preload = self.nominal*(self.kt/self.reference_kt-1.)
        q = np.linalg.solve(stiffness, np.r_[np.zeros(3), self.kt*r+tyre_preload])
        self.z, self.pitch_rad, self.roll_rad = map(float, q[:3])
        self.hub = list(map(float,q[3:]))
        self.dz = self.dp = self.dr = self.vertical_acceleration = 0.
        self.dhub = [0.]*4
        self.travel_m = tuple(map(float, self.B @ q))
        self.loads = tuple(map(float,np.maximum(0.,self.nominal+tyre_preload+self.kt*(r-self.hub))))
        self.road = tuple(map(float,heights))
        self.ready = True

    def set_pressure(self, pressure):
        self.kt = np.maximum(.01*self.reference_kt,
                             self.reference_kt+self.pressure_gain*(pressure-self.cold_pressure))

    def jounce_forces(self, longitudinal, lateral, brake_reaction):
        """Horizontal tyre forces and upright brake moments acting through the linkages."""
        result = []
        for axle, a in enumerate(self.axles):
            i = 2*axle
            left = (a.hub_forward_per_m*longitudinal[i] - a.contact_inboard_per_m*lateral[i]
                    + a.upright_pitch_per_m*brake_reaction[i])
            right = (a.hub_forward_per_m*longitudinal[i+1] + a.contact_inboard_per_m*lateral[i+1]
                     + a.upright_pitch_per_m*brake_reaction[i+1])
            if a.flex_share:
                # Replace the rigid upright's differential contribution with the
                # measured hinge-axis moment for the fraction carried by subframe roll.
                moment = ((lateral[i]+lateral[i+1])*a.flex_height_over_track
                          - .5*a.flex_axis_rake*(longitudinal[i]-longitudinal[i+1]))
                split = a.flex_share*(moment - .5*(left-right))
                left += split
                right -= split
            result.extend((left, right))
        return result

    def step(self, dt, heights, targets, jounce_forces=None):
        if not self.ready:
            self.initialize(heights)
        start = self.road
        speed = [(v-u)/dt for u,v in zip(start,heights)]
        n = max(1, math.ceil(dt/self.max_h))
        h = dt/n
        old_dz = self.body_vertical_velocity_mps
        for i in range(n):
            road = [u-self.datum + (i+1)*h*v for u,v in zip(start,speed)]
            self._step(h, road, speed, targets, jounce_forces)
        self.road = tuple(heights)
        self.vertical_acceleration = (self.body_vertical_velocity_mps-old_dz)/dt
        return self.loads

    def _step(self, h, road, road_speed, targets, jounce_forces=None):
        q = np.array((self.z,self.pitch_rad,self.roll_rad,*self.hub))
        v = np.array((self.dz,self.dp,self.dr,*self.dhub))
        travel = self.B @ q
        relative_speed = self.B @ v
        springs = self.corner_stiffness @ travel
        stiffness = None
        damping = np.empty(4)
        for i,a in enumerate(self.corners):
            speed = relative_speed[i]
            force = a.damper_force(speed)
            # Secant damping stays dissipative across digressive/clamped LUT segments.
            damping[i] = force/speed if abs(speed)>1e-10 else a.bump[1][1]/a.bump[1][0]
            springs[i] += force
            stop,rate = a.stop_force(travel[i]+self.static_travel[i], speed)
            springs[i] += stop - self.static_stops[i]
            if rate:
                if stiffness is None:
                    stiffness = self.corner_stiffness.copy()
                stiffness[i,i] += rate

        compression = self.nominal/self.reference_kt + road-q[3:]
        trial = self.kt*compression + self.tyre_damping*(road_speed-v[3:])
        touching = (trial>0) & (compression>0)
        # Solve the seven coordinates together. Explicit torques from a very stiff
        # torsion bar excite artificial wheel-hop when it alternately lifts each wheel.
        # Backward Euler uses the end-of-step deformations and velocities.
        K = self.base_stiffness if stiffness is None else self.B.T @ stiffness @ self.B
        D = (self.B.T*damping) @ self.B
        external = -self.B.T @ springs
        external[:3] -= self.arm.T @ (targets-self.nominal)
        external[3:] -= self.nominal
        if jounce_forces is not None:
            external += self.B.T @ jounce_forces
        system = self.mass + h*D + h*h*K
        rhs = h*external - h*h*(K @ v)
        for _ in range(5):
            active = touching.astype(float)
            rhs_i = rhs.copy()
            rhs_i[3:] += h*active*(trial-h*self.kt*v[3:])
            matrix = system.copy()
            matrix[3:,3:] += np.diag(active*(h*self.tyre_damping+h*h*self.kt))
            dv = np.linalg.solve(matrix,rhs_i)
            end_compression = compression-h*(v[3:]+dv[3:])
            normal = self.kt*end_compression+self.tyre_damping*(road_speed-v[3:]-dv[3:])
            updated = (normal>0) & (end_compression>0)
            if np.array_equal(updated,touching):
                break
            touching = updated
        v += dv
        q += h*v
        self.z,self.pitch_rad,self.roll_rad = map(float,q[:3])
        self.dz,self.dp,self.dr = map(float,v[:3])
        self.hub,self.dhub = q[3:].tolist(),v[3:].tolist()
        self.loads = tuple(map(float,np.where(updated,normal,0.)))
        self.travel_m = tuple(map(float,self.B @ q))

    @property
    def body_height_m(self):
        return self.datum + self.cg + self.z-self.sprung_x*self.pitch_rad-self.sprung_y*self.roll_rad

    @property
    def body_vertical_velocity_mps(self):
        return self.dz-self.sprung_x*self.dp-self.sprung_y*self.dr

    @property
    def hub_height_m(self):
        return tuple(float(self.datum+r-f/k+y) for r,f,k,y in zip(self.radii,self.nominal,self.reference_kt,self.hub))

    def snapshot(self):
        return dict(suspension_active=True, body_height_m=self.body_height_m, body_pitch_rad=self.pitch_rad,
                    body_roll_rad=self.roll_rad, body_pitch_rate_rad_s=self.dp, body_roll_rate_rad_s=self.dr,
                    body_vertical_velocity_mps=self.body_vertical_velocity_mps,
                    wheel_suspension_travel_m=self.travel_m, wheel_hub_height_m=self.hub_height_m,
                    wheel_suspension_design_travel_m=tuple(q+d for q,d in zip(self.travel_m,self.static_travel)),
                    wheel_load_n=self.loads, acceleration_body_z_g=self.vertical_acceleration/9.80665)
