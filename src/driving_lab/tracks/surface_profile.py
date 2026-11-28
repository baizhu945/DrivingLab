"""Procedural contact elevation on CSP track surfaces, in metres and world X/Z."""
from dataclasses import dataclass
import math


# The canonical 256-entry permutation published with Ken Perlin's Improved Noise
# reference (https://mrl.cs.nyu.edu/~perlin/noise/). The eight 2D gradients keep
# projected wheel contact elevations consistent across tiles and simulation rates.
_PERM = (
    151,160,137,91,90,15,131,13,201,95,96,53,194,233,7,225,
    140,36,103,30,69,142,8,99,37,240,21,10,23,190,6,148,
    247,120,234,75,0,26,197,62,94,252,219,203,117,35,11,32,
    57,177,33,88,237,149,56,87,174,20,125,136,171,168,68,175,
    74,165,71,134,139,48,27,166,77,146,158,231,83,111,229,122,
    60,211,133,230,220,105,92,41,55,46,245,40,244,102,143,54,
    65,25,63,161,1,216,80,73,209,76,132,187,208,89,18,169,
    200,196,135,130,116,188,159,86,164,100,109,198,173,186,3,64,
    52,217,226,250,124,123,5,202,38,147,118,126,255,82,85,212,
    207,206,59,227,47,16,58,17,182,189,28,42,223,183,170,213,
    119,248,152,2,44,154,163,70,221,153,101,155,167,43,172,9,
    129,22,39,253,19,98,108,110,79,113,224,232,178,185,112,104,
    218,246,97,228,251,34,242,193,238,210,144,12,191,179,162,241,
    81,51,145,235,249,14,239,107,49,192,214,31,181,199,106,157,
    184,84,204,176,115,121,50,45,127,4,150,254,138,236,205,93,
    222,114,67,29,24,72,243,141,128,195,78,66,215,61,156,180,
) * 2
_GRAD = ((1,1), (1,0), (1,-1), (0,-1), (-1,-1), (-1,0), (-1,1), (0,1))


def _gradient(xi, zi, dx, dz):
    gx, gz = _GRAD[_PERM[_PERM[xi] + zi] & 7]
    return gx*dx + gz*dz


def _noise(x, z):
    floor_x, floor_z = math.floor(x), math.floor(z)
    xi, zi = floor_x & 255, floor_z & 255
    dx, dz = x-floor_x, z-floor_z
    u = dx**3 * (dx*(6*dx-15)+10)
    v = dz**3 * (dz*(6*dz-15)+10)
    a = _gradient(xi, zi, dx, dz)
    b = _gradient(xi, zi+1, dx, dz-1)
    lo = a + u*(_gradient(xi+1, zi, dx-1, dz)-a)
    hi = b + u*(_gradient(xi+1, zi+1, dx-1, dz-1)-b)
    return lo + v*(hi-lo)


@dataclass(frozen=True)
class SurfaceProfile:
    height: float
    frequency: float
    octaves: int
    persistence: float

    @classmethod
    def from_fields(cls, fields, perlin_enabled=True):
        try:
            height = float(fields.get("SIN_HEIGHT", 0))
            length = float(fields.get("SIN_LENGTH", 0))
            default = perlin_enabled and float(fields.get("DIRT_ADDITIVE", 0)) > 0
            use_noise = str(fields.get("_EXT_PERLIN_NOISE", int(default))).strip().casefold() in ("1", "true")
            if not use_noise or not (math.isfinite(height) and math.isfinite(length) and height > 0 and length > 0):
                return None
            octaves = int(fields.get("_EXT_PERLIN_OCTAVES", 5))
            persistence = float(fields.get("_EXT_PERLIN_PERSISTENCE", .5))
        except (TypeError, ValueError, OverflowError):
            return None
        if not 1 <= octaves <= 10 or not 0 <= persistence <= 1:
            return None
        return cls(height, .5*length, octaves, persistence)

    def elevation(self, x, z):
        x, z = self.frequency*x, self.frequency*z
        amplitude, total = 1., 1.
        for _ in range(self.octaves):
            total += amplitude*_noise(x,z)
            # CSP's octave progression uses unsigned coordinates after its base octave.
            x, z = 2*abs(x), 2*abs(z)
            amplitude *= self.persistence
        return self.height*total
