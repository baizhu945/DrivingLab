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
    if len(a) == len(b) == 2:
        return (a[1] + t*(b[1]-a[1]),)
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
    pressure_rolling_coefficient_per_psi: float
    aligning_scale: float
    falloff_speed: float
    dropoff_gain: float
    dropoff_exponent: float
    flex_gain: float
    pressure_flex_gain: float
    combined_exponent: float
    combined_shape: float
    combined_brake_mult: float
    combined_load_gain: float
    camber_curve: tuple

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
                   get("pressure_rolling_coefficient_per_psi"), get("tyre_aligning_scale"),
                   get("tyre_falloff_speed"), get("tyre_dropoff_gain"), get("tyre_dropoff_exponent"),
                   get("tyre_flex_gain"), get("tyre_pressure_flex_gain"), get("tyre_combined_exponent"),
                   get("tyre_combined_shape"), get("tyre_combined_brake_mult"), get("tyre_combined_load_gain"),
                   get("tyre_camber_curve"))

    def pressure(self, temperature, ambient, air_density=None):
        if self.cold_pressure <= 0:
            return 0.
        # Gauge pressure is relative to the local atmosphere. Use the session's
        # density and dry-air gas constant to recover it at the cold temperature.
        ambient_k = ambient + 273.15
        atmospheric_psi = 14.696 if air_density is None else air_density * 287.05 * ambient_k / 6894.757
        return self.cold_pressure + (self.cold_pressure+atmospheric_psi) * (temperature-ambient) / ambient_k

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
            scale /= 1. + self.pressure_sensitivity*abs(pressure-self.ideal_pressure)
        scale /= 1 + self.speed_sensitivity*abs(speed)
        if self.temp_curve:
            scale *= sample(self.temp_curve, temperature)[0]
        return x*scale, y*scale

    def peak_tangent(self, load, pressure):
        if not self.inverse_peak:
            return 0.
        tangent = 1/self.inverse_peak
        if self.flex_gain:
            double_load_angle = min(math.radians(80), self.peak_angle*(1+self.flex_gain))
            tangent += (math.tan(double_load_angle)-tangent)*(load/self.reference_load-1.)
        if self.pressure_flex_gain and self.ideal_pressure:
            tangent *= 1 + self.pressure_flex_gain*(1-pressure/self.ideal_pressure)
        return max(tangent, .05/self.inverse_peak)

    def side_force(self, slip, capacity):
        if capacity <= 0:
            return 0.
        if not self.peak_angle:
            return capacity * math.tanh(self.stiffness * slip / capacity)
        tangent = math.tan(slip)
        ratio = abs(tangent) * self.inverse_peak
        magnitude, _ = self._friction(ratio)
        return math.copysign(capacity*magnitude, tangent)

    def _friction(self, slip, peak_tangent=None):
        """Return the combined-slip force fraction and its derivative w.r.t. normalized slip."""
        if self.falloff_speed >= 0:
            # AC's brush branch reaches the peak with zero slope. The published
            # CSP dropoff model uses excess *physical* slip past that peak.
            if slip <= 1.:
                remaining = 1.-slip
                return 1.-remaining**3, 3.*remaining**2
            peak = 1/self.inverse_peak if peak_tangent is None else peak_tangent
            excess = (slip-1.)*peak
            inverse = 1/(1+self.falloff_speed*excess)
            loss = (1-self.falloff)*(1-inverse)
            gradient = (1-self.falloff)*self.falloff_speed*inverse**2
            if self.dropoff_gain:
                # tanh(x / 2) is numerically stable for the logistic blend.
                # Once tanh rounds to one there is no contribution from its
                # derivative. Bound the logarithm before exponentiating.
                log_power = self.dropoff_exponent * (math.log(self.dropoff_gain)+math.log(excess))
                if log_power >= 4.:
                    return 1.-loss, -peak*gradient
                power = math.exp(log_power)
                blend = math.tanh(.5*power)
                slope = .5*(1-blend**2)*self.dropoff_exponent*power/excess
                return 1.-loss*blend, -peak*(gradient*blend + loss*slope)
            return 1.-loss, -peak*gradient
        # Generic tyres without authored falloff retain the normalized Magic Formula.
        q = math.sqrt(3.)*slip
        angle = 1.5*math.atan(q)
        magnitude = math.sin(angle)
        slope = 1.5*math.sqrt(3.)*math.cos(angle)/(1+q*q)
        if slip > 1.:
            scale = (1-self.falloff)/(1-math.sqrt(.5))
            magnitude = 1 - (1-magnitude)*scale
            slope *= scale
        return magnitude, slope

    def envelope_parameters(self, load):
        exponent = self.combined_exponent * (1+self.combined_load_gain*(load-self.reference_load)/100000.)
        if self.combined_exponent == 2.:
            shape = self.combined_shape
        else:
            shape = self.combined_shape*max(0., (exponent-2.)/(self.combined_exponent-2.))
        return exponent, shape

    @staticmethod
    def envelope_radius(tx, ty, exponent, shape):
        """Radius of the combined-force superellipse in a unit slip direction."""
        if (exponent == 2. and shape == 0.) or tx == 0. or ty == 0.:
            return 1.
        a, b = sorted((abs(tx), abs(ty)))
        # Evaluate the quadrant-dependent exponent on the unit slip direction.
        order = max(1., exponent + shape*(.5-a*b))
        return 1. / (b * (1.+(a/b)**order)**(1./order))

    def contact(self, omega, roll, radius, drive, resistance, cap_x, cap_y, side_tangent, dt, *, arm=None, peak_tangent=None, load=None, slip_gain=1., previous_slip=0.):
        """Implicit wheel, brake and combined tyre forces in the contact frame."""
        arm = radius if arm is None else arm
        if not (self.peak_angle and self.inertia and cap_x and cap_y):
            fx, spin = longitudinal_contact(omega, roll, radius, self.inertia, drive, resistance, cap_x, dt, arm=arm)
            fy = self.side_force(math.atan(side_tangent), cap_y)
            if cap_x and cap_y:
                usage = math.hypot(fx/cap_x, fy/cap_y)
                if usage > 1:
                    fy /= usage
                    fx, spin = longitudinal_contact(omega, roll, radius, self.inertia, drive, resistance,
                                                    abs(fx)/usage, dt, arm=arm)
            return fx, fy, spin

        # Elastic slip coordinates share a single adhesion/sliding envelope. This
        # also removes cornering authority as the wheel locks or spins up.
        peak = 1/self.inverse_peak if peak_tangent is None else peak_tangent
        normalizer = self.cx_mult / (peak*max(abs(roll), 1.))
        side = side_tangent / peak
        mobility = dt/self.inertia
        drive_torque = drive*radius
        resist_torque = resistance*radius

        exponent, shape = self.envelope_parameters(self.reference_load if load is None else load)

        def contact_at(long):
            norm = math.hypot(long, side)
            if not norm:
                return 0., 0., cap_x*(3. if self.falloff_speed >= 0 else 1.5*math.sqrt(3.))
            braking = long*roll < 0
            capacity = cap_x * (1 + self.brake_dx_mod if braking else 1.)
            magnitude, slope = self._friction(norm, peak)
            tx, ty = long/norm, side/norm
            order = exponent*self.combined_brake_mult if braking else exponent
            scale = self.envelope_radius(tx, ty, order, shape)
            # The Newton approximation holds envelope direction fixed. Its
            # bracket still enforces the wheel momentum equation across a lock.
            return (capacity*scale*magnitude*tx, cap_y*scale*magnitude*ty,
                    capacity*scale*(slope*tx*tx + (magnitude/norm)*ty*ty))

        # Retain longitudinal carcass strain while solving the wheel momentum balance
        # at the end of the same step. Relaxation applies to the braking-to-lock branch too.
        memory = (1. - slip_gain) * previous_slip * self.cx_mult / peak
        normalizer *= slip_gain
        locked = memory - roll*normalizer
        # Static brake friction may balance exactly at zero angular velocity.
        locked_fx, locked_fy, _ = contact_at(locked)
        imbalance = omega/mobility + drive_torque - locked_fx*arm
        if abs(imbalance) <= resist_torque:
            return locked_fx, locked_fy, 0.
        free_spin = omega + mobility * (drive_torque - math.copysign(resist_torque, imbalance))
        free = memory + (radius*free_spin - roll)*normalizer
        factor = mobility*arm*radius*normalizer
        lo, hi = sorted((0., free))
        # Safeguarded Newton for backward Euler at the end-of-step slip.
        long = free
        for _ in range(18):
            fx, fy, derivative = contact_at(long)
            residual = long + factor*fx - free
            if abs(residual) <= 1.e-8*(1.+abs(free)):
                return fx, fy, free_spin-mobility*arm*fx
            if residual > 0:
                hi = long
            else:
                lo = long
            slope = 1 + factor*derivative
            step = long - residual/slope if slope > 0 else math.inf
            long = step if lo < step < hi else .5*(lo+hi)
        fx, fy, _ = contact_at(long)
        return fx, fy, free_spin-mobility*arm*fx


def longitudinal_contact(omega, velocity, radius, inertia, drive, resistance, cap, dt, *, arm=None):
    """Solve wheel inertia with bounded tyre traction and a brake that can hold zero.

    Drive and resistance are forces referred to the rolling circumference.
    The patch force acts on the wheel through the loaded moment arm. The slope of the traction curve
    uses a nominal 10% slip scale. Backward Euler treats the stiff adhesion region
    implicitly, including the zero-speed brake constraint. With no inertia data,
    use the pre-existing ideal rolling/torque-input limit.
    """
    arm = radius if arm is None else arm
    if inertia == 0:
        if abs(velocity) > .005:
            force = drive - math.copysign(resistance, velocity)
        else:
            force = math.copysign(max(0., abs(drive)-resistance), drive)
        if arm:
            force *= radius / arm
        elif force:
            force = math.copysign(cap, force)
        return max(-cap, min(cap, force)), velocity / radius

    slope = cap / (.10 * max(abs(velocity), 1.))
    # Evaluate the tyre force at zero spin to determine if the brake can lock.
    locked_force = max(-cap, min(cap, -slope*velocity))
    angular_mobility = dt / inertia
    drive_torque, resist_torque = drive*radius, resistance*radius
    torque_to_hold = omega / angular_mobility + drive_torque - locked_force*arm
    if abs(torque_to_hold) <= resist_torque:
        return locked_force, 0.
    free_spin = omega + angular_mobility*(drive_torque - math.copysign(resist_torque, torque_to_hold))
    k = slope / (1 + slope*angular_mobility*arm*radius)
    force = max(-cap, min(cap, k*(radius*free_spin - velocity)))
    return force, free_spin - angular_mobility*arm*force
