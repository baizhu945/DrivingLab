"""Four-contact-patch tyre laws, tabulated properties and steering kinematics."""
from bisect import bisect_right
from dataclasses import dataclass
import math


def sample(curve, x):
    """Linearly interpolate a strictly ordered table; hold its two endpoints."""
    if x <= curve[0][0]:
        return curve[0][1:]
    if x >= curve[-1][0]:
        return curve[-1][1:]
    index = bisect_right(curve, (x, math.inf))
    a, b = curve[index-1], curve[index]
    t = (x-a[0]) / (b[0]-a[0])
    return tuple(y + t*(z-y) for y,z in zip(a[1:],b[1:]))


def wheel_angles(p, steer_deg, front_track):
    if p.steering_curve:
        left, right = sample(p.steering_curve, steer_deg)
    else:
        tangent = math.tan(math.radians(steer_deg / p.steering_ratio))
        spread = front_track / (2*p.wheelbase_m) * tangent
        left = math.atan2(tangent, 1-spread)
        right = math.atan2(tangent, 1+spread)
    return left, right, 0., 0.


@dataclass(frozen=True)
class AxleTyre:
    mu_x: float
    mu_y: float
    exp_x: float
    exp_y: float
    reference_load: float
    curve_x: tuple
    curve_y: tuple
    temp_curve: tuple
    stiffness: float
    peak_angle: float
    falloff: float
    relaxation: float
    inertia: float
    cold_pressure: float
    ideal_pressure: float
    pressure_sensitivity: float
    speed_sensitivity: float
    rate: float
    pressure_spring_gain: float
    radius_growth: float
    camber_gain: float
    cx_mult: float
    brake_dx_mod: float
    inverse_peak: float
    area: float
    friction_heat: float
    core_rolling_heat: float
    surface_rolling_heat: float
    cooling: float
    rolling_speed_factor: float
    aligning_scale: float

    @classmethod
    def from_parameters(cls, p, axle, nominal_load):
        def get(name):
            return getattr(p, f"{axle}_{name}")
        peak = math.radians(get("tyre_peak_angle_deg"))
        return cls(get("tyre_mu_x") or p.friction_coefficient,
                   get("tyre_mu_y") or p.friction_coefficient,
                   get("tyre_load_exp_x"), get("tyre_load_exp_y"),
                   get("tyre_reference_load_n") or nominal_load,
                   get("tyre_curve_x"), get("tyre_curve_y"), get("tyre_temp_curve"),
                   getattr(p, f"cornering_stiffness_{axle}_n_per_rad") / 2,
                   peak, get("tyre_falloff"),
                   get("tyre_relaxation_m"), get("wheel_inertia_kgm2"),
                   get("tyre_cold_pressure_psi"), get("tyre_ideal_pressure_psi"),
                   get("tyre_pressure_loss_per_psi"), get("tyre_speed_sensitivity_s_per_m"),
                   get("tyre_rate_n_per_m"), get("tyre_pressure_spring_gain"), get("tyre_radius_growth_m_per_rad_s"),
                   get("tyre_camber_gain"), get("tyre_cx_mult"), get("tyre_brake_dx_mod"),
                   1/math.tan(peak) if peak else 0., get("tyre_tread_area_m2"),
                   get("tyre_friction_heat"), get("tyre_core_rolling_heat"),
                   get("tyre_surface_rolling_heat"), get("tyre_cool_factor"), get("rolling_speed_factor"),
                   get("tyre_aligning_scale"))

    def pressure(self, temperature, ambient):
        if self.cold_pressure <= 0:
            return 0.
        atmospheric_psi = 14.696
        return ((self.cold_pressure + atmospheric_psi) * (temperature+273.15) / (ambient+273.15)
                - atmospheric_psi)

    def aligning_torque(self, fy, roll, nominal, loaded_radius, normalized_slip):
        # In a sticking brush patch the resultant acts one third of the half
        # length behind its centre. Sliding progressively removes that trail.
        half_patch = math.sqrt(max(0., nominal*nominal - loaded_radius*loaded_radius))
        trail = self.aligning_scale*half_patch / (3*(1+normalized_slip*normalized_slip))
        return -fy*trail*max(-1., min(1., roll))

    def temperatures(self, surface, core, ambient, road, speed, slip_work, rolling_work, touching, dt):
        """Two effective rubber layers exchanging heat by conduction.

        Per square metre of tread, use 1 mm of surface rubber, 2 mm of thermally
        active carcass, and 1.5 mm between their centres. Bulk rubber properties
        (1.7 MJ/m³/K and 0.20 W/m/K) are approximations shared by all tyres.
        Imported heat factors apportion friction and hysteresis work; keep the
        deposited heat within the available dissipated energy.
        """
        into_core = min(1., self.core_rolling_heat) * rolling_work
        into_tread = min(rolling_work-into_core, self.surface_rolling_heat*rolling_work)
        into_tread += min(1., self.friction_heat)*slip_work
        transfer = .20/.0015 * (surface-core)
        air_loss = self.cooling * (4.+2.5*math.sqrt(speed)) * (surface-ambient)
        road_loss = 3.*(surface-road) if touching else 0.
        surface += dt*(into_tread/self.area - transfer - air_loss - road_loss)/1700.
        core += dt*(into_core/self.area + transfer)/3400.
        return surface, core

    def loaded_radius(self, nominal, load, pressure):
        if not self.rate:
            return nominal
        rate = self.rate + self.pressure_spring_gain * (pressure - self.cold_pressure)
        return max(0., nominal - load / max(self.rate * .01, rate))

    def capacities(self, load, temperature, track_grip, *, speed=0., pressure=None):
        if load <= 0 or track_grip <= 0:
            return 0., 0.
        ratio = load / self.reference_load
        x = sample(self.curve_x, load)[0] if self.curve_x else self.mu_x * ratio**(self.exp_x-1)
        y = sample(self.curve_y, load)[0] if self.curve_y else self.mu_y * ratio**(self.exp_y-1)
        scale = load * track_grip
        if pressure is not None and self.ideal_pressure > 0 and self.cold_pressure > 0:
            scale *= max(0., 1 - self.pressure_sensitivity*abs(pressure-self.ideal_pressure))
        scale /= 1 + self.speed_sensitivity*abs(speed)
        if self.temp_curve:
            scale *= sample(self.temp_curve, temperature)[0]
        return x*scale, y*scale

    def side_force(self, slip, capacity):
        if capacity <= 0:
            return 0.
        if not self.peak_angle:
            return capacity * math.tanh(self.stiffness * slip / capacity)
        tangent = math.tan(slip)
        ratio = abs(tangent) * self.inverse_peak
        magnitude, _ = self._friction(ratio)
        return math.copysign(capacity*magnitude, tangent)

    def _friction(self, slip):
        """Normalized Magic Formula with a peak at 1 and the declared sliding limit.

        B=sqrt(3), C=3/2 make the maximum occur exactly at unit slip.
        Rescale the descending branch to the tyre's own sliding coefficient.
        Returns both the force and its derivative for the implicit spin solve.
        """
        q = math.sqrt(3.)*slip
        angle = 1.5*math.atan(q)
        magnitude = math.sin(angle)
        slope = 1.5*math.sqrt(3.)*math.cos(angle)/(1+q*q)
        if slip > 1.:
            scale = (1-self.falloff)/(1-math.sqrt(.5))
            magnitude = 1 - (1-magnitude)*scale
            slope *= scale
        return magnitude, slope

    def contact(self, omega, roll, radius, drive, resistance, cap_x, cap_y, side_tangent, dt):
        """Implicit wheel, brake and combined tyre forces in the contact frame."""
        if not (self.peak_angle and self.inertia and cap_x and cap_y):
            fx, spin = longitudinal_contact(omega, roll, radius, self.inertia, drive, resistance, cap_x, dt)
            fy = self.side_force(math.atan(side_tangent), cap_y)
            if cap_x and cap_y:
                usage = math.hypot(fx/cap_x, fy/cap_y)
                if usage > 1:
                    fy /= usage
                    fx, spin = longitudinal_contact(omega, roll, radius, self.inertia, drive, resistance,
                                                    abs(fx)/usage, dt)
            return fx, fy, spin

        # Elastic slip coordinates share a single adhesion/sliding envelope. This
        # also removes cornering authority as the wheel locks or spins up.
        normalizer = self.cx_mult * self.inverse_peak / max(abs(roll), 1.)
        side = side_tangent * self.inverse_peak
        mobility = dt*radius/self.inertia

        def contact_at(long):
            norm = math.hypot(long, side)
            if not norm:
                return 0., 0., cap_x*1.5*math.sqrt(3.)
            capacity = cap_x * (1 + self.brake_dx_mod if long*roll < 0 else 1.)
            magnitude, slope = self._friction(norm)
            tx, ty = long/norm, side/norm
            return (capacity*magnitude*tx, cap_y*magnitude*ty,
                    capacity*(slope*tx*tx + (magnitude/norm)*ty*ty))

        locked = -roll*normalizer
        # Static brake friction may balance exactly at zero angular velocity.
        locked_fx, locked_fy, _ = contact_at(locked)
        imbalance = omega/mobility + drive - locked_fx
        if abs(imbalance) <= resistance:
            return locked_fx, locked_fy, 0.
        free_spin = omega + mobility * (drive - math.copysign(resistance, imbalance))
        free = (radius*free_spin - roll)*normalizer
        factor = mobility*radius*normalizer
        lo, hi = sorted((0., free))
        # Safeguarded Newton for backward Euler at the end-of-step slip.
        long = free
        for _ in range(18):
            fx, fy, derivative = contact_at(long)
            residual = long + factor*fx - free
            if abs(residual) <= 1.e-8*(1.+abs(free)):
                break
            if residual > 0:
                hi = long
            else:
                lo = long
            slope = 1 + factor*derivative
            step = long - residual/slope if slope > 0 else math.inf
            long = step if lo < step < hi else .5*(lo+hi)
        fx, fy, _ = contact_at(long)
        return fx, fy, free_spin-mobility*fx


def longitudinal_contact(omega, velocity, radius, inertia, drive, resistance, cap, dt):
    """Solve wheel inertia with bounded tyre traction and a brake that can hold zero.

    drive/resistance are circumferential forces. The slope of the traction curve
    uses a nominal 10% slip scale. Backward Euler treats the stiff adhesion region
    implicitly, including the zero-speed brake constraint. With no inertia data,
    use the pre-existing ideal rolling/torque-input limit.
    """
    if inertia == 0:
        if abs(velocity) > .005:
            force = drive - math.copysign(resistance, velocity)
        else:
            force = math.copysign(max(0., abs(drive)-resistance), drive)
        return max(-cap, min(cap, force)), velocity / radius

    slope = cap / (.10 * max(abs(velocity), 1.))
    # Evaluate the tyre force at zero spin to determine if the brake can lock.
    locked_force = max(-cap, min(cap, -slope*velocity))
    angular_mobility = dt * radius / inertia
    torque_to_hold = omega / angular_mobility + drive - locked_force
    if abs(torque_to_hold) <= resistance:
        return locked_force, 0.
    free_spin = omega + angular_mobility*(drive - math.copysign(resistance, torque_to_hold))
    k = slope / (1 + slope*angular_mobility*radius)
    force = max(-cap, min(cap, k*(radius*free_spin - velocity)))
    return force, free_spin - angular_mobility*force
