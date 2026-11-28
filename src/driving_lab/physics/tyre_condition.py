"""Tread bands, rotating contact patches and compound wear curves."""
import math

from driving_lab.physics.tyre_model import sample


class TreadRing:
    """Temperature differences around a tyre, relative to its tread mean.

    A sliding wheel deposits its friction work in the rubber touching the road.
    A rotating wheel carries that rubber out of contact, while a locked wheel
    keeps heating the same sector. The shared affine decay avoids updating
    every sector on every solver substep.
    """

    sectors = 12

    def __init__(self):
        self.heat = [0.] * self.sectors
        self.scale = 1.
        self.mean = 0.

    def at(self, rotation):
        sector = math.floor(rotation * (self.sectors / math.tau)) % self.sectors
        return self.scale * (self.heat[sector] - self.mean)

    def advance(self, rotation, distance_rad, mean_heat_c, cooling_rate, dt):
        self.scale *= math.exp(-dt * cooling_rate)
        if self.scale < .125:
            self.heat = [self.scale * (x - self.mean) for x in self.heat]
            self.mean = 0.
            self.scale = 1.
        if mean_heat_c <= 0:
            return
        energy = mean_heat_c * self.sectors / self.scale
        gain = self.sectors / math.tau
        start, distance = rotation * gain, distance_rad * gain
        if distance < 0:
            start, distance = start + distance, -distance
        whole_turns = int(distance / self.sectors)
        if whole_turns:
            # A whole revolution heats every sector equally.
            remainder = distance % self.sectors
            energy *= remainder / distance
            distance = remainder
        if not energy:
            return
        self.mean += energy / self.sectors
        slot = math.floor(start)
        first = slot + 1 - start
        if distance <= first:
            self.heat[slot % self.sectors] += energy
        else:
            # Only iterate the traversed partial revolution, including a crossing of zero.
            self.heat[slot % self.sectors] += energy * (first / distance)
            remaining = distance - first
            while remaining > 0:
                slot += 1
                part = min(1., remaining)
                self.heat[slot % self.sectors] += energy * (part / distance)
                remaining -= part


def compound_window(curve):
    """Contiguous window around the compound peak with at least 99% of peak grip."""
    if not curve:
        return None, (None, None)
    grip = max(y for _, y in curve)
    first = next(i for i, (_, y) in enumerate(curve) if y == grip)
    last = first
    while last + 1 < len(curve) and curve[last+1][1] == grip:
        last += 1
    optimum = .5 * (curve[first][0] + curve[last][0])
    target = .99 * grip

    def edge(index, step):
        while 0 <= index+step < len(curve):
            x, y = curve[index]
            nx, ny = curve[index+step]
            if ny < target:
                return x + (nx-x) * (target-y) / (ny-y)
            index += step
        return curve[index][0]

    return optimum, (edge(first, -1), edge(last, 1))


class TyreCondition:
    """Thermal exchange and abrasion data shared by the two tyres on one axle."""

    def __init__(self, parameters, axle, tyre):
        def get(name):
            return getattr(parameters, axle + "_tyre_" + name)

        self.wear_curve = get("wear_curve")
        self.wear_limit = self.wear_curve[-1][0] if self.wear_curve else 0.
        self.load_wear = parameters.tyre_wear_use_load
        self.optimum, self.window = compound_window(tyre.temp_curve)
        self.thermal_table = get("surface_transfer") >= 0 and tyre.area > 0
        self.surface_transfer = max(0., get("surface_transfer"))
        self.core_transfer = get("core_transfer")
        self.internal_transfer = get("internal_core_transfer")
        self.patch_transfer = get("patch_transfer")
        self.camber_spread = parameters.tyre_camber_temperature_spread
        self.tyre = tyre

    def wear_increment(self, slip_speed, load, dt, multiplier):
        if load <= 0:
            return 0.
        # Frictional sliding distance in km. The load-aware option references a
        # two-kilonewton normal force; free rolling alone consumes no rubber.
        return .001 * slip_speed * (load / 2000. if self.load_wear else 1.) * multiplier * dt

    def wear_grip(self, virtual_km):
        return sample(self.wear_curve, virtual_km)[0] if self.wear_curve else 1.

    def temperatures(self, surface, core, ambient, road, speed, slip_work, rolling_work, touching, dt):
        tyre = self.tyre
        into_core = min(1., tyre.core_rolling_heat) * rolling_work
        into_tread = min(rolling_work-into_core, tyre.surface_rolling_heat*rolling_work)
        into_tread += min(1., tyre.friction_heat) * slip_work
        # Effective rubber heat capacities per unit area. Separate exchange
        # paths allow a recently locked tread to cool while the core still warms.
        heat = into_tread / (1700. * tyre.area)
        air = self.surface_transfer * (.875 + tyre.cooling * speed / 45.)
        ground = .125 * self.surface_transfer if touching else 0.
        carcass = self.core_transfer
        tread_rate = heat + air*(ambient-surface) + ground*(road-surface) + carcass*(core-surface)
        core_rate = (into_core/(3400. * tyre.area) + 36. * self.core_transfer*(surface-core)
                     + self.internal_transfer*(ambient-core))
        cooling = air + ground + carcass + 3. * self.patch_transfer
        return surface + dt*tread_rate, core + dt*core_rate, heat*dt, cooling

    def bands(self, split, crown, surface_heat, cooling_rate, pressure, camber, dt):
        # Inside/outside are returned in the content's wheel-local order.
        # Underinflation heats both shoulders; overinflation concentrates load
        # on the centre. Bound the distribution so no band gets negative heat.
        inclination = max(-.75, min(.75, self.camber_spread*math.sin(camber)))
        ideal = self.tyre.ideal_pressure
        balloon = max(-.25, min(.25, .15*(1.-pressure/ideal))) if ideal > 0 else 0.
        retain = math.exp(-dt * cooling_rate)
        return retain*split + surface_heat*inclination, retain*crown + surface_heat*balloon
