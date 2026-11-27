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

    @classmethod
    def from_parameters(cls, p, axle, nominal_load):
        def get(name):
            return getattr(p, f"{axle}_{name}")
        return cls(get("tyre_mu_x") or p.friction_coefficient,
                   get("tyre_mu_y") or p.friction_coefficient,
                   get("tyre_load_exp_x"), get("tyre_load_exp_y"),
                   get("tyre_reference_load_n") or nominal_load,
                   get("tyre_curve_x"), get("tyre_curve_y"), get("tyre_temp_curve"),
                   getattr(p, f"cornering_stiffness_{axle}_n_per_rad") / 2,
                   math.radians(get("tyre_peak_angle_deg")), get("tyre_falloff"),
                   get("tyre_relaxation_m"), get("wheel_inertia_kgm2"),
                   get("tyre_cold_pressure_psi"), get("tyre_ideal_pressure_psi"),
                   get("tyre_pressure_loss_per_psi"), get("tyre_speed_sensitivity_s_per_m"))

    def pressure(self, temperature, ambient):
        if self.cold_pressure <= 0:
            return 0.
        atmospheric_psi = 14.696
        return ((self.cold_pressure + atmospheric_psi) * (temperature+273.15) / (ambient+273.15)
                - atmospheric_psi)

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
        ratio = abs(math.tan(slip)) / math.tan(self.peak_angle)
        if ratio <= 1:
            # The Fiala brush integrates sticking and sliding portions of the patch.
            # At the declared limiting angle the whole patch starts to slide.
            fraction = 1 - (1-ratio)**3
        else:
            fraction = self.falloff + (1-self.falloff)/(1+(ratio-1)**2)
        return math.copysign(capacity * fraction, slip)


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
