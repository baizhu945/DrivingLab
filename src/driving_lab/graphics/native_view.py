"""Shared driving scene, camera and HUD, plus the OpenGL renderer."""

import ctypes as C
import glob
import math
import os
import subprocess
import sys
import textwrap
from functools import lru_cache
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from driving_lab.ui.garage_setup import read_ini
from driving_lab.physics.ac_parameters import graphics_mount, road_rotation
from driving_lab.tracks.lap_timing import lap_text
from driving_lab.graphics.track_draw import TrackDraw
from driving_lab.content.kn5 import SurfaceMaterial
from driving_lab.graphics.driver_rig import DriverRig
from driving_lab.graphics.driver_skin import DriverSkin
from driving_lab.graphics.instrument_panel import Instruments
from driving_lab.graphics.scene_lighting import Daylight, sunlight
from driving_lab.graphics.scene_target import SceneTarget
from driving_lab.session_conditions import ac_config_file


class GL:
    """Compatibility-profile entrypoints resolved through the active SDL context."""

    def __init__(self, sdl):
        i, u, f, d, p, b = (
            C.c_int,
            C.c_uint,
            C.c_float,
            C.c_double,
            C.c_void_p,
            C.c_ubyte,
        )
        specs = {
            "ClearColor": (f, f, f, f),
            "Clear": (u,),
            "Enable": (u,),
            "Disable": (u,),
            "MatrixMode": (u,),
            "LoadIdentity": (),
            "LoadMatrixf": (p,),
            "MultMatrixf": (p,),
            "Ortho": (d, d, d, d, d, d),
            "Frustum": (d, d, d, d, d, d),
            "Viewport": (i, i, i, i),
            "PushMatrix": (),
            "PopMatrix": (),
            "Translatef": (f, f, f),
            "Rotatef": (f, f, f, f),
            "Scalef": (f, f, f),
            "DepthFunc": (u,),
            "DepthMask": (b,),
            "LineWidth": (f,),
            "GenBuffers": (i, p),
            "BindBuffer": (u, u),
            "BufferData": (u, C.c_ssize_t, p, u),
            "DeleteBuffers": (i, p),
            "EnableClientState": (u,),
            "DisableClientState": (u,),
            "VertexPointer": (i, u, i, p),
            "ColorPointer": (i, u, i, p),
            "NormalPointer": (u, i, p),
            "TexCoordPointer": (i, u, i, p),
            "AlphaFunc": (u, f),
            "GetIntegerv": (u, p),
            "DrawElements": (u, i, u, p),
            "DrawArrays": (u, i, i),
            "MultiDrawElements": (u, p, u, p, i),
            "Begin": (u,),
            "End": (),
            "Color4ub": (b, b, b, b),
            "Vertex2f": (f, f),
            "Vertex3f": (f, f, f),
            "TexCoord2f": (f, f),
            "GenTextures": (i, p),
            "DeleteTextures": (i, p),
            "BindTexture": (u, u),
            "TexParameteri": (u, u, i),
            "CopyTexSubImage2D": (u, i, i, i, i, i, i, i),
            "TexSubImage2D": (u, i, i, i, i, i, u, u, p),
            "TexImage2D": (u, i, i, i, i, i, u, u, p),
            "BlendFunc": (u, u),
            "PixelStorei": (u, i),
            "ReadPixels": (i, i, i, i, u, u, p),
        }
        for name, args in specs.items():
            addr = sdl.GL_GetProcAddress(("gl" + name).encode())
            if not addr:
                raise RuntimeError("OpenGL 2.1 function unavailable: " + name)
            setattr(self, name, C.CFUNCTYPE(None, *args)(addr))
        get_string = C.CFUNCTYPE(C.c_char_p, u)(sdl.GL_GetProcAddress(b"glGetString"))
        self.renderer = (get_string(0x1F01) or b"unknown").decode(errors="replace")
        self.version = (get_string(0x1F02) or b"unknown").decode(errors="replace")


class Textures:
    """GL texture objects shared by all batches using the same decoded source image."""

    def __init__(self, gl):
        self.gl = gl
        self.cache = {}
        limit = C.c_int()
        gl.GetIntegerv(0x0D33, C.byref(limit))  # GL_MAX_TEXTURE_SIZE
        self.max_size = max(1, limit.value)

    def upload(self, source):
        key = id(source)
        if key in self.cache:
            return self.cache[key][1]
        gl = self.gl
        handle = C.c_uint()
        gl.GenTextures(1, C.byref(handle))
        gl.BindTexture(0x0DE1, handle.value)
        gl.TexParameteri(0x0DE1, 0x2800, 0x2601)  # linear magnification
        gl.TexParameteri(0x0DE1, 0x2801, 0x2703)  # trilinear minification
        gl.TexParameteri(0x0DE1, 0x2802, 0x2901)  # repeat in S and T
        gl.TexParameteri(0x0DE1, 0x2803, 0x2901)
        # GL 1.4 compatibility contexts generate the mip chain on the initial upload.
        gl.TexParameteri(0x0DE1, 0x8191, 1)
        image = source if source.mode == "RGBA" else source.convert("RGBA")
        if max(image.size) > self.max_size:
            image = image.copy()
            image.thumbnail((self.max_size, self.max_size), Image.Resampling.LANCZOS)
        # The mesh UV convention assigns V=0 to the first image row.
        gl.TexImage2D(
            0x0DE1,
            0,
            0x8058,
            image.width,
            image.height,
            0,
            0x1908,
            0x1401,
            image.tobytes(),
        )
        self.cache[key] = (source, handle.value)
        return handle.value

    def close(self):
        if self.cache:
            handles = (C.c_uint * len(self.cache))(*(h for _, h in self.cache.values()))
            self.gl.DeleteTextures(len(handles), handles)
            self.cache.clear()


class TrackBatches:
    """Cull the static index ranges together and submit each material in one GL call."""

    def __init__(self, groups):
        self.native = None
        cells = [group[2] for group in groups]
        self.global_range = np.fromiter((cell is None for cell in cells), bool)
        centers = np.array([(0., 0.) if cell is None else
                            (35 * (cell[0] + .5), 35 * (cell[1] + .5)) for cell in cells])
        self.x, self.z = centers.T
        self.casters = np.array([group[6] and not group[7] for group in groups])
        self.counts = np.array([group[-2] for group in groups], dtype=np.int32)
        self.offsets = np.array([group[-1] for group in groups], dtype=np.uintp)
        self.materials = []
        ids = []
        for texture, alpha, _, _, _, props, _, blend, _, _ in groups:
            material = (texture, alpha, props, blend)
            if not self.materials or material != self.materials[-1]:
                self.materials.append(material)
            ids.append(len(self.materials) - 1)
        self.ids = np.array(ids, dtype=np.int32)

    def visible(self, camera, shadow_center):
        if shadow_center is not None:
            near = ((np.abs(self.x-shadow_center[0]) <= 250)
                    & (np.abs(self.z-shadow_center[2]) <= 250))
            return self.casters & (self.global_range | near)
        if camera is None:
            return slice(None)
        x, z, sn, cs, aspect = camera
        dx, dz = self.x - x, self.z - z
        depth = dx * sn + dz * cs
        return self.global_range | ((depth >= -58) & (depth <= 300)
                                    & (np.abs(dx*cs - dz*sn) <= np.maximum(0, depth)*aspect + 65))

    def draw(self, geometry, camera, lighting, shadow_center):
        visible = self.visible(camera, shadow_center)
        ids, counts, offsets = self.ids[visible], self.counts[visible], self.offsets[visible]
        if not len(ids):
            return
        if self.native is not None:
            self.native.draw(ids, counts, offsets, lighting is not None)
            return
        boundaries = np.r_[0, np.flatnonzero(np.diff(ids)) + 1, len(ids)]
        counts_ptr, offsets_ptr = counts.ctypes.data, offsets.ctypes.data
        for first, end in zip(boundaries[:-1], boundaries[1:]):
            start = int(first)
            geometry.set_material(*self.materials[ids[start]], lighting)
            geometry.gl.MultiDrawElements(4, counts_ptr + start*counts.itemsize, 0x1405,
                                          offsets_ptr + start*offsets.itemsize, int(end) - start)


def cockpit_outcodes(xyz, eye, pitch, fov):
    """The onboard camera is rigid in model space. Cull only fixed triangles
    wholly outside one plane, leaving horizontal clipping to the resizable view.
    """
    y, z = xyz[:, 1] - eye[1], xyz[:, 2] - eye[2]
    depth = math.cos(pitch)*z - math.sin(pitch)*y
    vertical = math.cos(pitch)*y + math.sin(pitch)*z
    limit = math.tan(math.radians(fov/2)) * depth
    # Leave a margin for the float32 world-to-eye transformation.
    return ((depth < .02).astype(np.uint8)
            | ((vertical > limit + .01).astype(np.uint8) << 1)
            | ((vertical < -limit - .01).astype(np.uint8) << 2))


def cockpit_faces(outside, faces):
    a, b, c = faces.T
    return faces[(outside[a] & outside[b] & outside[c]) == 0]


def shadow_vertices(xyz):
    """Weld opaque caster vertices within 8 mm cells (a high shadow texel
    covers 80 mm). Use original positions and keep the full colour mesh.
    """
    cells = np.floor(xyz.astype(np.float64) / .008).astype(np.int64)
    keys = cells.view(np.dtype((np.void, cells.strides[0]))).ravel()
    _, first, inverse = np.unique(keys, return_index=True, return_inverse=True)
    return first[inverse].astype(np.uint32)


def shadow_faces(remap, faces):
    welded = remap[faces]
    a, b, c = welded.T
    keep = (a != b) & (b != c) & (a != c)
    return welded[keep] if keep.any() else faces


class MeshData:
    """Prepare identical vertex streams and index ranges for both renderers."""

    def __init__(self, meshes, textures, spatial=False, cockpit_view=None, shadow_lod=False):
        self.groups = []
        self.cockpit_groups = self.shadow_groups = self.groups
        self.track_batches = None
        vertices, colors, normal_arrays, uv_arrays, blocks = [], [], [], [], {}
        total = 0
        self.min_y = math.inf
        min_z, max_z = math.inf, -math.inf
        self.length = 1.0
        for mesh in meshes:
            raw_vertices, raw_faces, rgb = mesh[:3]
            xyz = np.ascontiguousarray(raw_vertices, dtype=np.float32)
            face = np.asarray(raw_faces, dtype=np.uint32).reshape(-1, 3)
            if not len(face) or not len(xyz):
                continue
            texture = 0
            alpha_test = False
            if len(mesh) >= 5 and mesh[3] is not None and mesh[4] is not None:
                uv = np.ascontiguousarray(mesh[3], dtype=np.float32)
                if uv.shape != (len(xyz), 2) or not np.isfinite(uv).all():
                    raise ValueError("Invalid mesh texture coordinates")
                texture = textures.upload(mesh[4])
                alpha_test = bool(mesh[5]) if len(mesh) > 5 else False
            else:
                uv = np.zeros((len(xyz), 2), dtype=np.float32)
            uv_arrays.append(uv)
            self.min_y = min(self.min_y, float(xyz[:, 1].min()))
            min_z = min(min_z, float(xyz[:, 2].min()))
            max_z = max(max_z, float(xyz[:, 2].max()))
            tri = xyz[face]
            normals = mesh[9] if len(mesh) > 9 else None
            if normals is None or not np.isfinite(normals).all() or not normals.any():
                normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
                normal[normal[:, 1] < 0] *= -1
                index = face.ravel()
                normals = np.column_stack([
                    np.bincount(index, weights=np.repeat(col, 3), minlength=len(xyz))
                    for col in normal.T])
            normal_arrays.append(np.ascontiguousarray(normals, dtype=np.float32))
            material = mesh[6] if len(mesh) > 6 else SurfaceMaterial()
            casts_shadow = bool(mesh[10]) if len(mesh) > 10 else True
            blend = len(mesh) > 11 and mesh[11] == 1
            if len(mesh) > 11 and mesh[11] == 2:
                alpha_test = True
            color = np.full((len(xyz), 4), 255, np.uint8)
            if not texture:
                color[:, :3] = rgb
            vertices.append(xyz)
            colors.append(color)
            indices = face + total
            total += len(xyz)
            if spatial:
                xz = tri[:, :, [0, 2]]
                tile = np.floor(xz.mean(axis=1) / 35).astype(np.int32)
                # Enormous ground polygons cannot be culled by their centroid.
                large = np.ptp(xz, axis=1).max(axis=1) > 45
                keys = (tile[:, 0].astype(np.int64) << 32) | (
                    tile[:, 1].astype(np.int64) & 0xFFFFFFFF
                )
                keys[large] = np.iinfo(np.int64).max
                order = np.argsort(keys, kind="stable")
                for part in np.split(order, np.flatnonzero(np.diff(keys[order])) + 1):
                    key = None if large[part[0]] else tuple(tile[part[0]])
                    blocks.setdefault((texture, alpha_test, key, False, None, material, casts_shadow, blend), []).append(
                        indices[part]
                    )
            else:
                cockpit_glass = len(mesh) > 7 and mesh[7]
                part = mesh[8] if len(mesh) > 8 else None
                blocks.setdefault((texture, alpha_test, None, cockpit_glass, part, material, casts_shadow, blend), []).append(indices)
        if not vertices:
            self.min_y = 0
            return
        self.length = max(max_z - min_z, 0.5)
        all_faces, offset = [], 0
        positions = np.concatenate(vertices)
        if cockpit_view is not None:
            outside = cockpit_outcodes(positions, *cockpit_view)
            remap = shadow_vertices(positions) if shadow_lod else None
            self.cockpit_groups = []
            self.shadow_groups = []
        for entry, chunks in sorted(
            blocks.items(), key=lambda entry: (bool(entry[0][-1]), entry[0][0], entry[0][1])
        ):
            length = sum(chunk.size for chunk in chunks)
            group = (*entry, length, offset * 4)
            self.groups.append(group)
            all_faces.extend(chunks)
            offset += length
            if cockpit_view is None:
                continue
            # Alternate ranges in the same index buffer address the original
            # vertex data. Keep moving parts out of the fixed-camera cull.
            _, alpha, _, glass, part, _, caster, blend = entry
            faces = chunks[0] if len(chunks) == 1 else np.concatenate(chunks)
            if not glass:
                visible = cockpit_faces(outside, faces) if part is None else faces
                if len(visible) == len(faces):
                    self.cockpit_groups.append(group)
                elif len(visible):
                    self.cockpit_groups.append((*entry, visible.size, offset*4))
                    all_faces.append(visible)
                    offset += visible.size
            if caster and not blend:
                if remap is not None and not alpha and len(faces) >= 1024:
                    reduced = shadow_faces(remap, faces)
                    self.shadow_groups.append((*entry, reduced.size, offset*4))
                    all_faces.append(reduced)
                    offset += reduced.size
                else:
                    self.shadow_groups.append(group)
        if spatial:
            self.track_batches = TrackBatches(self.groups)
        self.upload(positions, np.concatenate(colors), np.concatenate(all_faces),
                    np.concatenate(uv_arrays), np.concatenate(normal_arrays))


class Geometry(MeshData):
    def __init__(self, gl, *args, **kwargs):
        self.gl = gl
        self.ids = (C.c_uint * 5)()
        gl.GenBuffers(5, self.ids)
        super().__init__(*args, **kwargs)

    def upload(self, positions, colors, indices, uv, normals):
        gl = self.gl
        for target, id_, data in (
            (0x8892, self.ids[0], positions),
            (0x8892, self.ids[1], colors),
            (0x8893, self.ids[2], indices),
            (0x8892, self.ids[3], uv),
            (0x8892, self.ids[4], normals),
        ):
            gl.BindBuffer(target, id_)
            gl.BufferData(target, data.nbytes, data.ctypes.data, 0x88E4)
        gl.BindBuffer(0x8892, 0)
        gl.BindBuffer(0x8893, 0)

    def draw(self, camera=None, cockpit=False, state=None, lighting=None, shadow_center=None):
        gl = self.gl
        gl.EnableClientState(0x8074)
        gl.EnableClientState(0x8076)
        gl.BindBuffer(0x8892, self.ids[0])
        gl.VertexPointer(3, 0x1406, 0, None)
        gl.BindBuffer(0x8892, self.ids[1])
        gl.ColorPointer(4, 0x1401, 0, None)
        gl.BindBuffer(0x8893, self.ids[2])
        gl.BindBuffer(0x8892, self.ids[3])
        gl.TexCoordPointer(2, 0x1406, 0, None)
        gl.EnableClientState(0x8078)
        if lighting:
            gl.EnableClientState(0x8075)
            gl.BindBuffer(0x8892, self.ids[4])
            gl.NormalPointer(0x1406, 0, None)
        if self.track_batches is not None:
            self.track_batches.draw(self, camera, lighting, shadow_center)
        else:
            self.draw_parts(cockpit, state, lighting, shadow_center is not None)
        gl.Disable(0x0DE1)
        gl.Disable(0x0BC0)
        gl.DepthMask(True)
        gl.Disable(0x0BE2)
        gl.DisableClientState(0x8075)
        gl.DisableClientState(0x8078)
        gl.DisableClientState(0x8074)
        gl.DisableClientState(0x8076)
        gl.BindBuffer(0x8892, 0)
        gl.BindBuffer(0x8893, 0)

    def set_material(self, texture, alpha_test, props, blend, lighting):
        gl = self.gl
        if lighting:
            lighting.material(texture, props)
        if blend:
            gl.Enable(0x0BE2)
            gl.BlendFunc(0x0302, 0x0303)
            gl.DepthMask(False)
        else:
            gl.Disable(0x0BE2)
            gl.DepthMask(True)
        if texture:
            gl.Enable(0x0DE1)
            gl.BindTexture(0x0DE1, texture)
        else:
            gl.Disable(0x0DE1)
        if alpha_test:
            gl.Enable(0x0BC0)
            gl.AlphaFunc(0x0204, props.alpha_ref)
        else:
            gl.Disable(0x0BC0)

    def draw_parts(self, cockpit, state, lighting, shadow):
        gl = self.gl
        material = None
        groups = self.groups
        if shadow:
            groups = getattr(self, "shadow_groups", self.groups)
        elif cockpit:
            groups = getattr(self, "cockpit_groups", self.groups)
        for texture, alpha_test, _, cockpit_glass, part, props, caster, blend, count, offset in groups:
            if shadow and (not caster or blend):
                continue
            if cockpit and cockpit_glass:
                continue
            if shadow and not alpha_test:
                texture = 0
            if material != (texture, alpha_test, props, blend):
                self.set_material(texture, alpha_test, props, blend, lighting)
                material = texture, alpha_test, props, blend
            if part is not None and state is not None:
                gl.PushMatrix()
                pose_part(gl, part, state)
                gl.DrawElements(4, count, 0x1405, offset)
                gl.PopMatrix()
            else:
                gl.DrawElements(4, count, 0x1405, offset)

    def close(self):
        self.gl.DeleteBuffers(5, self.ids)


def pose_part(gl, part, state):
    """Pose pretransformed vertices about the model-space pivot of their own dummy."""
    x, y, z = part.pivot
    travel = getattr(state, "wheel_suspension_travel_m", None)
    lift = travel[part.wheel] if travel is not None and part.wheel is not None else 0.
    gl.Translatef(x, y + lift, z)
    if part.kind == "handwheel":
        # Positive driver input moves the top of the handwheel to the driver's left (+X).
        gl.Rotatef(-state.steering_angle_deg, *part.axis)
    else:
        gl.Rotatef(math.degrees(state.wheel_steer_rad[part.wheel]), 0, 1, 0)
        if part.kind == "wheel":
            gl.Rotatef(math.degrees(state.wheel_rotation_rad[part.wheel]), *part.axis)
    gl.Translatef(-x, -y, -z)


def heading_marker():
    """Unit arrowhead for a body without a visual mesh; +Z is forward."""
    vertices = [(0, 0, 1), (-0.5, 0, -0.5), (0.5, 0, -0.5), (0, 0.5, 0)]
    faces = [(0, 1, 3), (0, 3, 2), (1, 2, 3), (0, 2, 1)]
    return [(vertices, faces, (234, 172, 60))]


def ribbon(track):
    lr = list(zip(track.left, track.right))
    if len(lr) < 2:
        return []
    vertices = [(x, 0, z) for pair in lr for x, z in pair]
    faces = []
    for i in range(len(lr)):
        j = (i + 1) % len(lr)
        faces.extend([(2 * i, 2 * j, 2 * i + 1), (2 * i + 1, 2 * j, 2 * j + 1)])
    return [(vertices, faces, (89, 94, 95))]


@lru_cache(maxsize=2)
def nix_font_path(name):
    matches = sorted(glob.glob("/nix/store/*dejavu-fonts*/share/fonts/truetype/" + name))
    return matches[0] if matches else None


@lru_cache(maxsize=24)
def font(size, bold=False):
    if sys.platform == "win32":
        windows = Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts"
        for name in (("segoeuib.ttf", "arialbd.ttf") if bold else ("segoeui.ttf", "arial.ttf")):
            try:
                return ImageFont.truetype(str(windows / name), size)
            except OSError:
                continue
    name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
    try:
        return ImageFont.truetype(name, size)
    except OSError:
        path = nix_font_path(name) if sys.platform != "win32" else None
        if path:
            return ImageFont.truetype(path, size)
        return ImageFont.load_default(size=size)


@lru_cache(maxsize=1)
def cjk_font_path():
    if sys.platform == "win32":
        fonts = Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts"
        for name in ("msyh.ttc", "msyh.ttf", "simhei.ttf", "simsun.ttc", "msjh.ttc"):
            if (fonts / name).is_file():
                return str(fonts / name)
        return None
    try:
        return subprocess.check_output(["fc-match", "-f", "%{file}", ":lang=zh-cn"], text=True)
    except (OSError, subprocess.SubprocessError):
        return None


@lru_cache(maxsize=24)
def cjk_font(size):
    path = cjk_font_path()
    if path:
        try:
            return ImageFont.truetype(path, size)
        except OSError:
            pass
    return font(size)


@lru_cache(maxsize=384)
def label_mask(text, size, bold):
    face = cjk_font(size) if any(ord(char) >= 0x2e80 for char in text) else font(size, bold)
    # Captions, units, gears and most numerical readouts repeat across frames.
    # Keep layout offsets with the antialiased mask so bearings remain intact.
    mask, offset = face.getmask2(text, mode="L", anchor="lt")
    if not mask.size[0] or not mask.size[1]:
        return None, offset
    return Image.frombytes("L", mask.size, bytes(mask)), offset


def label(draw, x, y, text, size=14, color=(228, 237, 232), bold=False):
    mask, (dx, dy) = label_mask(str(text), size, bold)
    if mask is not None:
        draw.bitmap((x + dx, y + dy), mask, fill=color)


def cockpit_pose(mesh_path, meshes):
    """Return a model-local eye in metres and a downward camera pitch in radians."""
    graphics = read_ini(Path(mesh_path).parent / "data/car.ini").get("GRAPHICS", {}) if mesh_path else {}
    try:
        pitch = -math.radians(float(graphics.get("ON_BOARD_PITCH_ANGLE", "0")))
    except ValueError:
        pitch = 0.0
    if not math.isfinite(pitch) or abs(pitch) >= math.pi / 2:
        pitch = 0.0
    try:
        eye = tuple(float(v) for v in graphics.get("DRIVEREYES", "").split(","))
    except ValueError:
        eye = ()
    if len(eye) == 3 and all(math.isfinite(v) for v in eye):
        return eye, pitch
    if not meshes:
        return (0., 1.1, 0.), pitch
    low = np.min([np.min(m[0], axis=0) for m in meshes], axis=0)
    high = np.max([np.max(m[0], axis=0) for m in meshes], axis=0)
    return ((low[0] + high[0]) / 2, low[1] + .8 * (high[1] - low[1]),
            (low[2] + high[2]) / 2), pitch


def cockpit_fov(root):
    """Read vertical FOV from a library override or the linked AC player profile."""
    config = ac_config_file(root, "camera_onboard.ini")
    try:
        angle = float(read_ini(config).get("MODE", {}).get("FOV", 56))
    except (OSError, ValueError):
        angle = 56.
    return angle if 1 < angle < 179 else 56.


def body_transform(state, ground, mesh_min_y):
    """Rigid pose tangent to the road below the vehicle; +X left, +Y up, +Z forward."""
    pose = np.eye(4)
    pose[:3, :3] = road_rotation(state.heading, getattr(state, "road_gradient", (0., 0.)))
    # Preserve CG plan position and lift the mesh bottom 15 mm normal to the surface.
    pose[:3, 3] = [state.x, ground + (.015 - mesh_min_y) / pose[1, 1], state.z]
    return pose


class DrivingView:
    """Scene, camera and overlay layout shared by the graphics backends."""

    def init_scene(self, sim):
        from driving_lab.ui.app_overlay import AppOverlay
        from driving_lab.ui.tyres_overlay import TyresOverlay
        self.tyres_overlay = TyresOverlay()
        self.apps_panel = AppOverlay(clipboard=self.sdl.clipboard_text)
        self.sun = sunlight(sim.conditions, sim.args.track_dir)
        track_mesh = getattr(sim.track, "render_mesh", None)
        self.real_track = bool(track_mesh)
        self.track = self.geometry(
            track_mesh if self.real_track else ribbon(sim.track), self.textures, True
        )
        car_mesh = getattr(sim, "car_mesh", None)
        self.has_body = bool(car_mesh)
        self.cockpit_eye, self.cockpit_pitch = cockpit_pose(sim.args.mesh, car_mesh)
        self.cockpit_fov = cockpit_fov(sim.root)
        self.model_mount = None
        if sim.args.mesh:
            data = Path(sim.args.mesh).parent / "data"
            basic = read_ini(data / "car.ini").get("BASIC", {})
            if "GRAPHICS_OFFSET" in basic and (data / "suspensions.ini").is_file() and (data / "tyres.ini").is_file():
                p = sim.vehicle.parameters
                self.model_mount = graphics_mount(basic)
                self.model_mount[:3, 3] -= (p.cg_offset_left_m, p.cg_offset_up_m, p.cg_offset_forward_m)
        self.car = self.geometry(
            car_mesh if car_mesh else heading_marker(), self.textures,
            cockpit_view=(self.cockpit_eye, self.cockpit_pitch, self.cockpit_fov),
            shadow_lod=bool(self.shadow_size),
        )
        self.driver_rig, driver_mesh = DriverRig.load(sim.root, sim.car_dir, sim.skin_dir)
        self.driver = self.geometry(driver_mesh, self.textures, rig=self.driver_rig) if driver_mesh else None
        self.driver_angle = 0.
        self.instruments = Instruments(sim, self.textures)
        self.panel_textures = []
        self.panel_index = 0
        self.hint_image = None
        self.center = np.asarray(sim.track.center, dtype=float)
        self.map_image = Image.new("RGBA", (186, 132), (16, 24, 29, 218))
        self.extent = None
        if len(self.center):
            self.extent = self.center.min(axis=0), self.center.max(axis=0)
            low, high = self.extent
            self.map_scale = min(
                158 / max(1, high[0] - low[0]), 106 / max(1, high[1] - low[1])
            )
            self.map_mid = (low + high) / 2
            points = [self.map_point(x, z) for x, z in self.center]
            if len(points) > 1:
                ImageDraw.Draw(self.map_image).line(
                    points + [points[0]], fill=(167, 180, 176), width=2
                )
        self.size = (0, 0)
        self.cached_title = None
        self.track_name = str(getattr(sim.track, "name", "") or "Course")

    def map_point(self, x, z):
        return (
            93 - (x - self.map_mid[0]) * self.map_scale,
            66 - (z - self.map_mid[1]) * self.map_scale,
        )

    def camera_pose(self, w, h, camera, state):
        x, z, angle = state.x, state.z, state.heading
        sn, cs = math.sin(angle), math.cos(angle)
        ground = (
            self.sim.track.height_at(x, z)
            if hasattr(self.sim.track, "height_at")
            else 0.0
        )
        mount = getattr(self, "model_mount", None)
        if getattr(state, "suspension_active", False):
            body = np.eye(4)
            body[:3, :3] = np.asarray(state.chassis_axes).T
            body[:3, 3] = x, state.body_height_m, z
            if mount is not None:
                body = body @ mount
            else:
                # For a mesh without an authored mount, retain its nominal clearance.
                body[:3, 3] += body[:3, 1] * (.015 - self.car.min_y - self.sim.vehicle.parameters.cg_height_m)
        elif mount is None:
            body = body_transform(state, ground, self.car.min_y)
        else:
            body = body_transform(state, ground, .015 - self.sim.vehicle.parameters.cg_height_m) @ mount
        if camera == "map":
            low, high = (
                self.extent
                if self.extent is not None
                else (np.array([x, z]), np.array([x, z]))
            )
            cx, cz = (low + high) / 2
            half = max(8, (high[1] - low[1]) * 0.57, (high[0] - low[0]) * h / w * 0.57)
            self.map_units_per_pixel = 2 * half / h
            self.frustum = (-half * w / h, half * w / h, -half, half, -1000, 1000)
            # With world +Z at the top, screen right points toward world -X.
            matrix = np.array(
                [[-1, 0, 0, cx], [0, 0, 1, -cz], [0, 1, 0, -ground], [0, 0, 0, 1]],
                np.float32,
            )
            view = None
        else:
            near = 0.03 if camera == "cockpit" else 0.13
            half_fov = math.radians(self.cockpit_fov / 2 if camera == "cockpit" else 30)
            top = near * math.tan(half_fov)
            self.frustum = (-top * w / h, top * w / h, -top, top, near, 550)
            if camera == "cockpit":
                pitch = self.cockpit_pitch
                eye = body[:3, :3] @ self.cockpit_eye + body[:3, 3]
            else:
                length = self.car.length
                dist, up, pitch = (
                    (-0.35 * length, 0.4 * length, 0.08)
                    if camera == "nose"
                    else (1.6 * length, 0.75 * length, 0.18)
                )
                camera_up = body[:3, 1] if camera == "nose" else np.array([0., 1., 0.])
                floor = (state.body_height_m - self.sim.vehicle.parameters.cg_height_m
                         if getattr(state, "suspension_active", False) else ground)
                eye = np.array([x, floor, z]) - dist * body[:3, 2] + up * camera_up
            # AC local +X points left and +Z forward; OpenGL eye +X points right.
            # The chase camera follows grade but keeps a level lateral horizon.
            right = np.array([-cs, 0, sn]) if camera == "chase" else -body[:3, 0]
            camera_up = np.cross(right, body[:3, 2])
            forward = math.cos(pitch)*body[:3, 2] - math.sin(pitch)*camera_up
            upvec = np.cross(right, forward)
            matrix = np.eye(4, dtype=np.float32)
            matrix[:3, :3] = [right, upvec, -forward]
            matrix[:3, 3] = -matrix[:3, :3] @ eye
            view = eye[0], eye[2], sn, cs, (w / h) * math.tan(half_fov)
        self.view_matrix = matrix
        return view, ground, body

    def draw_hud(self, camera, cmd, paused, calibration, help_open, frame_dt):
        w, h = self.size
        st = self.sim.state
        from driving_lab.ui.tyres_overlay import bottom_layout
        compact_tyres, (tx, ty), (hx, hy, hw, hh) = bottom_layout(w, h)
        tyres_image = self.tyres_overlay.image(st, compact_tyres)
        keys = self.key_labels
        timing = self.sim.timing
        if self.cached_title is None:
            im = Image.new("RGBA", (310, 104), (23, 24, 27, 235))
            d = ImageDraw.Draw(im)
            d.rectangle((0, 0, 4, 103), fill=(214, 51, 53))
            label(d, 14, 9, self.track_name.replace("_", " ")[:24], 15, bold=True)
            self.cached_title = im
        title = self.cached_title.copy()
        d = ImageDraw.Draw(title)
        label(d, 235, 10, f'{keys["apps"]} Apps', 12)
        current = round(1000*(st.time_s-timing.started)) if timing.started is not None else None
        label(d, 14, 36, "LAP  " + lap_text(current), 18, bold=True)
        label(d, 178, 37, f"+{timing.rules.penalty_s:g} s", 16, color=(255, 194, 110))
        last = timing.last
        last_text = lap_text(last["adjusted_ms"]) if last else "—"
        if last and not last["valid"]:
            last_text += " INV"
        label(d, 14, 68, "LAST   " + last_text, 13)
        label(d, 158, 68, "BEST   " + lap_text(timing.best), 13)
        if timing.rules.issues or timing.error:
            label(d, 14, 87, str(timing.error or timing.rules.issues[0])[:45], 11, color=(255,180,96))
        elif timing.rules.incidents:
            label(d, 14, 87, timing.rules.incidents[-1]["reason"][:46], 11, color=(255,194,110))
        elif getattr(self, "audio_notice", ""):
            label(d, 14, 87, self.audio_notice[:35], 11, color=(240,184,114))
        title_w = w * .48 if w <= 680 and h < 500 else w - 16
        title_scale = min(1., max(.1, title_w / title.width), max(.1, (ty - 16) / title.height))
        title_size = round(title.width * title_scale), round(title.height * title_scale)
        self.panel(title, 8, 8, title_size)
        show_map = camera != "map" and len(self.center) and w > 560 and h >= 390
        if show_map:
            im = self.map_image.copy()
            d = ImageDraw.Draw(im)
            px, py = self.map_point(st.x, st.z)
            d.ellipse(
                (px - 5, py - 5, px + 5, py + 5),
                fill=(246, 199, 75),
                outline=(255, 254, 235),
                width=1,
            )
            arrow_length = 10 / self.map_scale
            tip = self.map_point(st.x + arrow_length * math.sin(st.heading),
                                 st.z + arrow_length * math.cos(st.heading))
            d.line([(px, py), tip], fill=(255, 255, 255), width=2)
            self.panel(im, w - 204, 16)
        message = self.sim.car_script.message if self.sim.car_script else None
        if self.sim.script_error:
            message = ("Car script unavailable · standard physics", self.sim.script_error, True)
        if message and not (help_open or calibration):
            title, description, warning = message
            message_x, message_y = 16 + title_size[0], 8
            available = (w - 212 if show_map else w - 8) - message_x
            if available < 120:
                message_x, message_y = 8, title_size[1] + 16
                available = w - 16
            box_width = max(240, min(420, available))
            lines = [s for row in description.splitlines()
                     for s in textwrap.wrap(row, max(18, box_width // 9 - 3))][:7]
            panel = Image.new("RGBA", (box_width, 34 + len(lines) * 18), (22, 23, 26, 235))
            d = ImageDraw.Draw(panel)
            d.rectangle((0, 0, 3, panel.height), fill=(241, 158, 35) if warning else (214, 51, 53))
            label(d, 12, 8, title, 15, bold=True)
            for index, line in enumerate(lines):
                label(d, 12, 30 + index * 18, line, 14)
            message_scale = min(1., max(.1, available / box_width))
            if message_x < tx + tyres_image.width and ty > message_y:
                message_scale = min(message_scale, max(.1, (ty - message_y - 4) / panel.height))
            self.panel(panel, message_x, message_y,
                       (round(panel.width * message_scale), round(panel.height * message_scale)))
        hud = Image.new("RGBA", (550, 102), (23, 24, 27, 234))
        d = ImageDraw.Draw(hud)
        label(d, 13, 12, f"{abs(st.speed_kmh):.0f}", 40, bold=True)
        label(d, 14, 65, "km/h", 14, color=(181, 201, 191))
        gear = ("N" if st.gear == 0 else "R" if st.gear < 0
                else str(getattr(st, "transmission_gear", "D")))
        label(d, 105, 14, str(gear), 32, color=(251, 210, 89), bold=True)
        label(d, 105, 65, "GEAR", 11, color=(181, 201, 191))
        enabled = bool(getattr(st, "enabled", cmd.get("enabled", True)))
        label(
            d,
            158,
            13,
            "INPUT ON" if enabled else "INPUT OFF",
            15,
            color=(109, 234, 168) if enabled else (255, 201, 91),
            bold=True,
        )
        label(d, 158, 41, str(getattr(st, "mode", "")), 14)
        lap = getattr(st, "lap", None)
        clock = f"{int(st.time_s // 60):02d}:{st.time_s % 60:05.2f}"
        label(d, 158, 66, clock + (f"   Lap {lap}" if lap is not None else ""), 12)
        for y, key, title, color in [
            (16, "throttle", "GAS", (96, 215, 158)),
            (43, "brake", "BRK", (242, 111, 84)),
        ]:
            label(d, 304, y, title, 11)
            d.rectangle((343, y + 1, 446, y + 8), fill=(64, 78, 78))
            val = max(0, min(1, float(cmd.get(key, 0))))
            if val:
                d.rectangle((343, y + 1, 343 + 103 * val, y + 8), fill=color)
        label(d, 304, 67, f"Steer {float(cmd.get('steer_deg', 0)):+.0f}°", 13)
        if getattr(st, "penalty_s", 0) > 0:
            label(d, 415, 67, f"+{st.penalty_s:g} s", 13, color=(255, 194, 110))
        self.panel(tyres_image, tx, ty)
        self.panel(hud, hx, hy, (hw, hh))
        if w >= 820:
            if self.hint_image is None:
                self.hint_image = Image.new("RGBA", (212, 30), (16, 24, 29, 199))
                label(ImageDraw.Draw(self.hint_image), 9, 9,
                      f'{keys["camera"]}  Camera     {keys["help"]}  Controls', 12)
            hint_x = w - self.hint_image.width - 16
            hint_y = h - 42 if hint_x >= hx + hw + 6 else hy - self.hint_image.height - 6
            self.panel(self.hint_image, hint_x, hint_y)
        if calibration or help_open or paused or (self.sim.use_scripted_input and not message):
            if calibration:
                lines = [
                    "Axis calibration",
                    f"{calibration.stage + 1}/5   "
                    + calibration.prompts[calibration.stage],
                    "Enter  Capture position     F2  Cancel",
                ]
                if calibration.error:
                    lines.append(calibration.error)
            elif help_open:
                lines = [
                    "Driving controls",
                    f'{keys["throttle"]}  Throttle    {keys["brake"]}  Brake',
                    f'{keys["left"]}  Steer left    {keys["right"]}  Steer right',
                    f'{keys["shift_up"]} / {keys["shift_down"]}  Shift up / down    {keys["forward"]}  Select drive',
                    f'{keys["extra_a"]}  Extra A    {keys["extra_c"]}  Extra C    {keys["extra_d"]}  Extra D',
                    f'{keys["camera"]}  Camera    {keys["pause"]}  Pause    {keys["reset"]}  Reset',
                    f'{keys["apps"]}  Apps    F2  Calibrate axes    Esc  {"Pause" if self.ac_pause_menu else "Quit"}',
                    *self.renderer_info(),
                ]
            else:
                lines = (["暂停", "Esc 继续驾驶    Enter 结束会话"] if paused and self.ac_pause_menu
                         else ["Paused" if paused else "Script playback"])
            im = Image.new(
                "RGBA",
                (
                    min(w - 16, max(170, max(len(v) for v in lines) * 8 + 36)),
                    32 + 22 * len(lines),
                ),
                (15, 25, 28, 234),
            )
            d = ImageDraw.Draw(im)
            for i, v in enumerate(lines):
                label(
                    d,
                    14,
                    12 + i * 23,
                    v,
                    17 if i == 0 else 13,
                    color=(133, 240, 181) if i == 0 else (232, 237, 234),
                    bold=i == 0,
                )
            self.panel(im, (w - im.width) // 2, 90 if len(lines) > 1 else 16)
        self.apps_panel.draw(self, self.sim.apps, frame_dt)


class View(DrivingView):
    def __init__(self, sdl, window, sim):
        self.sdl, self.window, self.sim = sdl, window, sim
        self.gl = g = GL(sdl)
        self.scene_target = SceneTarget(sdl, getattr(sim.args, "render_scale", None) or 100)
        self.textures = Textures(g)
        self.daylight = Daylight(sdl, g, getattr(sim.args, "shadows", None) or "high")
        self.shadow_size = self.daylight.resolution
        self.init_scene(sim)
        batches = self.track.track_batches
        if batches is not None:
            batches.native = TrackDraw.create(sdl, self.daylight, batches.materials)
        self.driver_skin = DriverSkin.create(sdl, g, self.daylight, self.driver_rig, self.driver)
        g.Enable(0x0B71)
        g.DepthFunc(0x0203)
        # A map frame reuses the entire AI line at a single ground height.
        self.map_line = C.c_uint()
        if len(self.center):
            line = np.zeros((len(self.center), 3), dtype=np.float32)
            line[:, ::2] = self.center
            g.GenBuffers(1, C.byref(self.map_line))
            g.BindBuffer(0x8892, self.map_line.value)
            g.BufferData(0x8892, line.nbytes, line.ctypes.data, 0x88E4)
            g.BindBuffer(0x8892, 0)

    def geometry(self, *args, rig=None, **kwargs):
        return Geometry(self.gl, *args, **kwargs)

    def renderer_info(self):
        lines = [f"OpenGL  {self.gl.renderer}"]
        if self.driver is not None:
            lines.append("Driver animation  " + ("GPU" if self.driver_skin else "CPU"))
        batches = self.track.track_batches
        if batches is not None:
            lines.append("Track submission  " + ("C" if batches.native else "Python"))
        return lines

    def projection(self, w, h, camera, state):
        view, ground, body = self.camera_pose(w, h, camera, state)
        g = self.gl
        g.MatrixMode(0x1701)
        g.LoadIdentity()
        if camera == "map":
            g.Ortho(*self.frustum)
        else:
            g.Frustum(*self.frustum)
        g.MatrixMode(0x1700)
        g.LoadMatrixf(np.ascontiguousarray(self.view_matrix.T).ctypes.data)
        return view, ground, body

    def panel(self, image, x, y, size=None):
        gl = self.gl
        w, h = image.size
        slot = self.panel_index
        self.panel_index += 1
        if slot == len(self.panel_textures):
            handle = C.c_uint()
            gl.GenTextures(1, C.byref(handle))
            gl.BindTexture(0x0DE1, handle.value)
            for param in (0x2801, 0x2800):
                gl.TexParameteri(0x0DE1, param, 0x2601)
            self.panel_textures.append((handle, None))
        handle, previous = self.panel_textures[slot]
        gl.BindTexture(0x0DE1, handle.value)
        if previous is None or previous.size != image.size:
            gl.TexImage2D(0x0DE1, 0, 0x1908, w, h, 0, 0x1908, 0x1401, image.tobytes())
        elif previous is not image:
            gl.TexSubImage2D(0x0DE1, 0, 0, 0, w, h, 0x1908, 0x1401, image.tobytes())
        self.panel_textures[slot] = (handle, image)
        if size is not None:
            w, h = size
        gl.Begin(7)
        for u, v in ((0, 0), (0, 1), (1, 1), (1, 0)):
            gl.TexCoord2f(u, v)
            gl.Vertex2f(x + u * w, y + v * h)
        gl.End()

    def render(self, camera, cmd, paused, calibration, help_open, frame_dt=0.):
        g = self.gl
        width, height = C.c_int(), C.c_int()
        self.sdl.GL_GetDrawableSize(self.window, C.byref(width), C.byref(height))
        w, h = max(1, width.value), max(1, height.value)
        self.size = w, h
        st = self.sim.state
        render_w, render_h = self.scene_target.begin(w, h)
        g.Viewport(0, 0, render_w, render_h)
        g.ClearColor(0.63, 0.74, 0.79, 1)
        g.Clear(0x4100)
        view, ground, body = self.projection(w, h, camera, st)
        if camera != "map":
            self.daylight.sky(self.view_matrix, self.sun, w/h, view[-1] * h/w)
        if not self.real_track:
            g.Color4ub(122, 137, 111, 255)
            g.Begin(7)
            for dx, dz in ((-1600, -1600), (-1600, 1600), (1600, 1600), (1600, -1600)):
                g.Vertex3f(st.x + dx, ground - 0.35, st.z + dz)
            g.End()
        if self.driver is not None and st.steering_angle_deg != self.driver_angle:
            self.driver_angle = st.steering_angle_deg
            if self.driver_skin is not None:
                self.driver_skin.pose(self.driver_angle)
            else:
                positions, normals = self.driver_rig.pose(self.driver_angle)
                for buffer, data in ((self.driver.ids[0], positions), (self.driver.ids[4], normals)):
                    g.BindBuffer(0x8892, buffer)
                    g.BufferData(0x8892, data.nbytes, data.ctypes.data, 0x88E8)
                g.BindBuffer(0x8892, 0)
        use_shadows = camera != "map" and self.real_track and bool(self.daylight.resolution)
        light = np.eye(4)
        if use_shadows:
            g.MatrixMode(0x1701)
            g.PushMatrix()
            light = self.daylight.shadows(self.track, self.car, self.driver, st, body, ground, self.sun)
            self.scene_target.bind()
            g.Viewport(0, 0, render_w, render_h)
            g.MatrixMode(0x1701)
            g.PopMatrix()
            g.MatrixMode(0x1700)
            g.LoadMatrixf(np.ascontiguousarray(self.view_matrix.T).ctypes.data)
        self.daylight.begin(self.view_matrix, light, self.sun, use_shadows)
        self.track.draw(view, lighting=self.daylight)
        if camera != "nose" and (camera != "cockpit" or self.has_body):
            g.PushMatrix()
            g.MultMatrixf(np.ascontiguousarray(body.T, dtype=np.float32).ctypes.data)
            self.car.draw(cockpit=camera == "cockpit", state=st, lighting=self.daylight)
            if self.driver is not None:
                self.driver.draw(cockpit=camera == "cockpit", lighting=self.daylight)
            g.PopMatrix()
        self.daylight.end()
        if camera in ("cockpit", "chase") and self.instruments.items:
            g.PushMatrix()
            g.MultMatrixf(np.ascontiguousarray(body.T, dtype=np.float32).ctypes.data)
            self.instruments.draw(g, st, cmd, self.sim.car_script, pose_part)
            g.PopMatrix()
        if camera == "map":
            g.Disable(0x0B71)
            g.LineWidth(2.0)
            g.Color4ub(176, 223, 215, 255)
            if self.map_line.value:
                g.PushMatrix()
                g.Translatef(0, ground, 0)
                g.BindBuffer(0x8892, self.map_line.value)
                g.EnableClientState(0x8074)
                g.VertexPointer(3, 0x1406, 0, None)
                g.DrawArrays(2, 0, len(self.center))  # GL_LINE_LOOP
                g.DisableClientState(0x8074)
                g.BindBuffer(0x8892, 0)
                g.PopMatrix()
            g.PushMatrix()
            g.Translatef(st.x, ground, st.z)
            g.Rotatef(math.degrees(st.heading), 0, 1, 0)
            factor = self.map_units_per_pixel
            g.Scalef(factor, 1, factor)
            g.Begin(4)
            g.Color4ub(255, 202, 73, 255)
            for x, z in [(0, 9), (-5, -5), (5, -5)]:
                g.Vertex3f(x, 0, z)
            g.End()
            g.PopMatrix()
        self.scene_target.present(g, w, h)
        g.MatrixMode(0x1701)
        g.LoadIdentity()
        g.Ortho(0, w, h, 0, -1, 1)
        g.MatrixMode(0x1700)
        g.LoadIdentity()
        g.Disable(0x0B71)
        g.Enable(0x0DE1)
        self.panel_index = 0
        g.Enable(0x0BE2)
        g.BlendFunc(0x0302, 0x0303)
        g.Color4ub(255, 255, 255, 255)
        self.draw_hud(camera, cmd, paused, calibration, help_open, frame_dt)
        g.Disable(0x0DE1)
        g.Disable(0x0BE2)
        g.Enable(0x0B71)

    def present(self):
        self.sdl.GL_SwapWindow(self.window)

    def screenshot(self, path):
        w, h = self.size
        image = np.empty((h, w, 3), dtype=np.uint8)
        self.gl.PixelStorei(0x0D05, 1)
        self.gl.ReadPixels(0, 0, w, h, 0x1907, 0x1401, image.ctypes.data)
        p = Path(path).expanduser()
        p.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(np.flipud(image)).save(p)

    def close(self):
        if self.map_line.value:
            self.gl.DeleteBuffers(1, C.byref(self.map_line))
        if self.driver_skin is not None:
            self.driver_skin.close()
        if self.driver is not None:
            self.driver.close()
        self.scene_target.close()
        self.daylight.close()
        self.car.close()
        self.track.close()
        for handle, _ in self.panel_textures:
            self.gl.DeleteTextures(1, C.byref(handle))
        self.textures.close()
