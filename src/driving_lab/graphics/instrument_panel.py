"""Draw digital_instruments.ini text in its authored cockpit dummy's local plane."""

from dataclasses import dataclass
import math
from pathlib import Path
import re

import numpy as np
from PIL import Image, ImageChops, ImageDraw, ImageFont

from driving_lab.graphics.driver_rig import asset_directories
from driving_lab.ui.garage_setup import read_ini


def atlas(directories, name):
    if name and Path(name).name == name:
        for directory in directories:
            image_path, coords = directory / (name + ".png"), directory / (name + ".txt")
            if not image_path.is_file() or not coords.is_file():
                continue
            try:
                u = np.asarray([float(s) for s in coords.read_text().splitlines()], dtype=float)
                if len(u) < 2 or len(u) > 256 or not np.isfinite(u).all() or np.any(np.diff(u) < 0) or u[0] < 0 or u[-1] > 1:
                    continue
                if len(u) == 95:
                    u = np.append(u, min(1., 2*u[-1]-u[-2]))
                with Image.open(image_path) as im:
                    if im.width * im.height > 16777216:
                        continue
                    rgba = im.convert("RGBA")
                    ink = ImageChops.multiply(rgba.getchannel("A"), rgba.convert("L"))
            except (OSError, ValueError):
                continue
            image = Image.new("RGBA", ink.size, "white")
            image.putalpha(ink)
            return image, u
    # A locally supplied car can still display readings without shared AC font files.
    ink = Image.new("L", (95*24, 32))
    draw = ImageDraw.Draw(ink)
    font = ImageFont.load_default(size=24)
    for i in range(95):
        draw.text((i*24, 0), chr(i+32), fill=255, font=font)
    image = Image.new("RGBA", ink.size, "white")
    image.putalpha(ink)
    return image, np.linspace(0., 1., 96)


@dataclass
class Readout:
    kind: str
    placeholder: str
    lut: tuple
    number_format: str
    mph: bool

    def text(self, state, cmd, script):
        if self.kind == "PLACE_HOLDER":
            return self.placeholder
        if self.kind.startswith("CPHYS_SCRIPT_"):
            index = self.kind.removeprefix("CPHYS_SCRIPT_")
            value = getattr(script, "controller_inputs", {}).get(int(index)) if index.isdigit() else None
        elif self.kind == "SPEED":
            value = abs(state.speed_kmh) * (.621371 if self.mph else 1.)
        elif self.kind == "GEAR":
            value = getattr(state, "transmission_gear", state.gear) if state.gear > 0 else state.gear
        elif self.kind == "RPM":
            value = getattr(state, "engine_rpm", None)
        elif self.kind == "STEER":
            value = state.steering_angle_deg
        else:
            value = cmd.get({"GAS": "throttle", "BRAKE": "brake", "CLUTCH": "clutch"}.get(self.kind))
        if value is None or not math.isfinite(value):
            return ""
        if self.lut:
            value = np.interp(value, *zip(*self.lut))
        if not self.number_format:
            return str(round(value))
        width, _, decimals = self.number_format.partition(".")
        return f"{value:0{len(width) + bool(decimals) + len(decimals)}.{len(decimals)}f}"


class Instruments:
    def __init__(self, sim, textures):
        self.items = []
        self.glyph_cache = {}
        if sim.car_dir is None:
            return
        cfg = read_ini(sim.car_dir / "data/digital_instruments.ini")
        fonts, sources = {}, asset_directories(sim.root, sim.car_dir, "fonts")
        for section, fields in cfg.items():
            parent = fields.get("PARENT")
            if not section.startswith("ITEM_") or parent not in sim.car_nodes:
                continue
            def vector(key, default):
                array = np.array([float(n) for n in fields.get(key, default).split(",")])
                if array.shape != (3,) or not np.isfinite(array).all():
                    raise ValueError(key)
                return array
            try:
                pos = vector("POSITION", "0,0,0")
                color = vector("COLOR", "255,255,255")
                color = np.clip(255*color/max(255., float(np.max(color))), 0, 255).astype(int)
                size = float(fields.get("SIZE", ".01"))
                if not 0. < size < 2.:
                    continue
                lut = []
                for entry in fields.get("INPUT_LUT", "").strip("()| ").split("|"):
                    if "=" in entry:
                        a, b = map(float, entry.split("="))
                        if math.isfinite(a) and math.isfinite(b):
                            lut.append((a, b))
                kind = fields.get("TYPE_EXT", fields.get("TYPE", "")).split("--")[0].strip().upper()
                number = fields.get("NUMBER_FORMAT", "").strip()
                if not re.fullmatch(r"0{1,12}(?:\.0{1,6})?", number):
                    number = ""
            except (TypeError, ValueError):
                continue
            font = fields.get("FONT", "")
            if font not in fonts:
                image, u = atlas(sources, font)
                fonts[font] = (textures.upload(image), u, image.width / image.height)
            readout = Readout(kind, fields.get("TEXT", ""), tuple(sorted(lut)), number,
                              fields.get("UNITS", "").upper() == "MPH")
            matrix = np.ascontiguousarray(sim.car_nodes[parent], dtype=np.float32)
            self.items.append((readout, matrix, sim.car_node_parts.get(parent), pos, color, size,
                               fields.get("ALIGN", "LEFT").upper(), fonts[font]))

    @staticmethod
    def glyphs(text, font, position, size, align):
        _, u, aspect = font
        indices = [ord(c)-32 for c in text if 32 <= ord(c) < 32+len(u)-1]
        x, y, z = position
        widths = [size * aspect * (u[i+1] - u[i]) for i in indices]
        if align in ("RIGHT", "CENTER"):
            x += sum(widths) * (1 if align == "RIGHT" else .5)
        vertices = []
        for i, advance in zip(indices, widths):
            vertices.extend(((x, y, z-.0005, u[i], 1.), (x-advance, y, z-.0005, u[i+1], 1.),
                             (x-advance, y+size, z-.0005, u[i+1], 0.), (x, y+size, z-.0005, u[i], 0.)))
            x -= advance
        return np.asarray(vertices, dtype=np.float32).reshape(-1, 5)

    def readings(self, state, cmd, script):
        for index, (readout, matrix, part, position, color, size, align, font) in enumerate(self.items):
            text = readout.text(state, cmd, script)
            previous, vertices = self.glyph_cache.get(index, (None, None))
            if text != previous:
                vertices = self.glyphs(text, font, position, size, align)
                self.glyph_cache[index] = text, vertices
            if not len(vertices):
                continue
            yield matrix, part, color, font[0], vertices

    def draw(self, g, state, cmd, script, pose_part):
        g.Enable(0x0DE1)
        g.Enable(0x0BE2)
        g.BlendFunc(0x0302, 0x0303)
        g.DepthMask(False)
        g.EnableClientState(0x8074)  # vertex and texture-coordinate arrays
        g.EnableClientState(0x8078)
        for matrix, part, color, texture, vertices in self.readings(state, cmd, script):
            g.PushMatrix()
            if part is not None:
                pose_part(g, part, state)
            g.MultMatrixf(matrix.ctypes.data)
            g.Color4ub(*color, 255)
            g.BindTexture(0x0DE1, texture)
            g.VertexPointer(3, 0x1406, vertices.strides[0], vertices.ctypes.data)
            g.TexCoordPointer(2, 0x1406, vertices.strides[0], vertices.ctypes.data + 3*vertices.itemsize)
            g.DrawArrays(7, 0, len(vertices))
            g.PopMatrix()
        g.DisableClientState(0x8078)
        g.DisableClientState(0x8074)
        g.DepthMask(True)
        g.Disable(0x0BE2)
        g.Disable(0x0DE1)
