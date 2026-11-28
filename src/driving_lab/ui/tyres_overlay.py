"""Driver-facing tyre monitor. Wheel indices are always FL, FR, RL, RR."""

from dataclasses import dataclass
from functools import lru_cache

from PIL import Image, ImageDraw

from driving_lab import APP_ICON
from driving_lab.graphics.native_view import label, label_mask


FULL_SIZE = (238, 260)
COMPACT_SIZE = (232, 104)
BACKGROUND = (10, 10, 12, 212)
HEADER = (37, 38, 39, 200)
WHITE = (247, 247, 245)
DARK = (20, 21, 23)
GREY = (150, 151, 152)
BLUE, GREEN = (0, 0, 255), (0, 255, 0)
RED, YELLOW = (255, 0, 0), (255, 255, 0)


def thermal_colour(temperature, optimum, grip):
    """Thermal performance sets intensity; practical patch temperature sets cold/hot."""
    if optimum is None or temperature is None or grip is None:
        return GREY
    deficit = min(2., max(0., (1. - grip) * 100.))
    green = round(255 * (1. - .5 * deficit))
    tint = round(255 * min(1., deficit))
    return (0, green, tint) if temperature < optimum else (tint, green, 0)


def pressure_colour(psi, ideal):
    if not ideal or psi <= 0:
        return WHITE
    error = abs(psi - ideal) / ideal
    # The near-pressure colour is reached at 10% from target, and the
    # extreme at 50%. Preserve the green optimum as the centre of the scale.
    if error < .1:
        green, tint = round(255 * (1. - 5. * error)), round(2550 * error)
    else:
        green, tint = round(127.5 * max(0., (.5 - error) / .4)), 255
    return (0, green, tint) if psi < ideal else (tint, green, 0)


def slip_warning(speed_kmh, load, slip, ratio, spin, radius, brake):
    road_speed = abs(speed_kmh) / 3.6
    tread_speed = abs(spin) * radius
    if load <= 0. or max(road_speed, tread_speed) < 5. / 3.6:
        return ""
    # A locked wheel barely turns while the car is still travelling. Absolute
    # speeds also cover reversing; throttle wheelspin must never read as LOCK.
    if brake > 0. and abs(ratio) >= .85 and tread_speed < .15 * road_speed:
        return "LOCK"
    if slip >= 1.2 or abs(ratio) >= .85:
        return "SLIP"
    return ""


@dataclass(frozen=True)
class WheelFace:
    core: str
    bands: tuple
    pressure: str
    pressure_ink: tuple
    rubber: tuple
    remaining: int
    wear_ink: tuple
    warning: str


def wheel_faces(state):
    core = state.wheel_temperature_c
    surface = state.wheel_surface_temperature_c
    inside = getattr(state, "wheel_inside_temperature_c", surface)
    middle = getattr(state, "wheel_middle_temperature_c", surface)
    outside = getattr(state, "wheel_outside_temperature_c", surface)
    practical = getattr(state, "wheel_practical_temperature_c", core)
    unknown = (None,) * 4
    optimum = getattr(state, "wheel_optimal_temperature_c", unknown)
    thermal = getattr(state, "wheel_temperature_grip", unknown)
    ideal = getattr(state, "wheel_optimal_pressure_psi", unknown)
    worn = getattr(state, "wheel_wear_fraction", unknown)
    grip = getattr(state, "wheel_wear_grip", unknown)
    wear_available = getattr(state, "wheel_wear_available", (True,) * 4)
    faces = []
    for i in range(4):
        # CSP exposes the three tread channels in the same left-to-right order
        # at both sides of the car. Only the driver's O/M/I labels are mirrored.
        bands = inside[i], middle[i], outside[i]
        psi = state.wheel_pressure_psi[i]
        wear_ink = RED
        if not wear_available[i] or grip[i] is None:
            wear_ink = GREY
        elif grip[i] > .98:
            wear_ink = GREEN
        elif grip[i] > .95:
            wear_ink = YELLOW
        remaining = 0
        if wear_available[i] and worn[i] is not None:
            # Interior pixels have half-pixel centres along the 35px bordered bar.
            remaining = max(0, min(34, int(35 * (1. - worn[i]) - .5)))
        warning = slip_warning(abs(state.speed_kmh), state.wheel_load_n[i], state.wheel_normalized_slip[i],
                               state.wheel_slip_ratio[i], state.wheel_angular_speed_rad_s[i],
                               state.wheel_rolling_radius_m[i], state.brake_pct)
        faces.append(WheelFace(str(int(core[i])), tuple(str(int(t)) for t in bands),
                               f"{int(psi)}psi" if psi > 0 else "—", pressure_colour(psi, ideal[i]),
                               thermal_colour(practical[i], optimum[i], thermal[i]), remaining, wear_ink, warning))
    return tuple(faces)


def bottom_layout(w, h):
    """Keep both bottom instruments visible across desktop and small window sizes."""
    gap = 8
    dash_w = max(1, min(550, w - 2 * gap))
    dash_h = max(1, round(dash_w * 102 / 550))
    full_side_by_side = FULL_SIZE[0] + dash_w + 3 * gap <= w
    compact = h < 390 or (not full_side_by_side and h < 130 + FULL_SIZE[1] + dash_h)
    tw, th = COMPACT_SIZE if compact else FULL_SIZE
    dash_x = (w - dash_w) // 2
    if tw + dash_w + 3 * gap <= w:
        dash_x = max(dash_x, tw + 2 * gap)
        tyre_x = max(gap, min(round(.14 * w), dash_x - tw - gap))
        tyre_y = h - th - gap
    else:
        tyre_x = gap
        tyre_y = h - th - dash_h - 2 * gap
    return compact, (tyre_x, max(0, tyre_y)), (dash_x, h - gap - dash_h, dash_w, dash_h)


def _center(draw, x, y, text, size, ink=WHITE, bold=False):
    mask, _ = label_mask(text, size, bold)
    if mask is not None:
        label(draw, x - mask.width // 2, y, text, size, color=ink, bold=bold)


def _bar(draw, x, y, face, height):
    draw.rectangle((x, y, x + 5, y + height + 1), fill=DARK, outline=GREY if face.wear_ink == GREY else WHITE)
    filled = round(face.remaining * height / 34)
    if filled:
        draw.rectangle((x + 1, y + height - filled + 1, x + 4, y + height), fill=face.wear_ink)


def _warning(draw, x, y, value):
    if value:
        ink = (255, 104, 82) if value == "LOCK" else (255, 210, 96)
        draw.rounded_rectangle((x - 16, y - 2, x + 16, y + 9), radius=2, fill=DARK, outline=ink)
        _center(draw, x, y, value, 9, ink, bold=True)


class TyresOverlay:
    def __init__(self):
        with Image.open(APP_ICON) as source:
            self.icon = source.convert("RGBA").resize((22, 22), Image.Resampling.LANCZOS)
        # Keep only the last raster per window. Repeated frames reuse its GL
        # texture even while physics continues to update at the fixed tick rate.
        self.cached_panel = lru_cache(maxsize=1)(self._draw)

    def image(self, state, compact):
        return self.cached_panel(wheel_faces(state), str(getattr(state, "tyre_compound_short_name", ""))[:10], compact)

    def _draw(self, wheels, compound, compact):
        panel = Image.new("RGBA", COMPACT_SIZE if compact else FULL_SIZE, BACKGROUND)
        d = ImageDraw.Draw(panel)
        top = 21 if compact else 32
        d.rectangle((0, 0, panel.width, top - 1), fill=HEADER)
        if compact:
            label(d, 5, 3, "Tyres", 14, color=WHITE, bold=True)
            _center(d, 117, 5, "Core °C  /  tread °C", 10)
            label(d, 190, 5, compound[:6], 10, color=WHITE)
            for i, face in enumerate(wheels):
                x, y = 2 + (i % 2) * 116, top + (i // 2) * 42
                d.rounded_rectangle((x + 2, y + 3, x + 13, y + 32), radius=3, fill=face.rubber)
                _bar(d, x + 16, y + 3, face, 27)
                corner = ("FL", "FR", "RL", "RR")[i]
                label(d, x + 26, y + 3, f"{corner} {face.core}°", 11, color=WHITE, bold=True)
                label(d, x + 78, y + 3, face.pressure, 10, color=face.pressure_ink)
                band_keys = "OMI" if i % 2 == 0 else "IMO"
                for j, (key, val) in enumerate(zip(band_keys, face.bands)):
                    label(d, x + 25 + 29*j, y + 24, key + val, 9, color=WHITE)
                _warning(d, x + 15, y + 12, face.warning)
            return panel
        panel.alpha_composite(self.icon, (5, 5))
        _center(d, 119, 9, "Tyres", 15)
        for i, face in enumerate(wheels):
            right, rear = i % 2, i // 2
            x, y = 126 * right, 32 + 181 * rear
            d.rectangle((x, y, x + 111, y + 14), fill=WHITE)
            _center(d, x + 56, y + 3, f"Core  {face.core}°C", 11, DARK)
            d.rectangle((x, y + 15, x + 111, y + 29), fill=(30, 33, 34, 240))
            d.rectangle((x, y + 30, x + 111, y + 44), fill=WHITE)
            for j, (band, reading) in enumerate(zip("IMO" if right else "OMI", face.bands)):
                cx = x + 18 + j * 37
                _center(d, cx, y + 18, band, 10)
                _center(d, cx, y + 33, reading, 11, DARK)
            tx, ty = 68 + 70 * right, 84 + 71 * rear
            d.rounded_rectangle((tx, ty, tx + 30, ty + 50), radius=5, fill=face.rubber)
            _bar(d, 50 + 131 * right, 96 + 60 * rear, face, 34)
            _center(d, 28 + 181 * right, 80 + 120 * rear, face.pressure, 10, face.pressure_ink, bold=True)
            _warning(d, tx + 15, ty + 21, face.warning)
        _center(d, 208, 140, compound, 10)
        return panel
