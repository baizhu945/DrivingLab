"""SDL Vulkan driving view. The native renderer owns device memory and presentation."""
import ctypes as C
import math
import os
from pathlib import Path

import numpy as np
from PIL import Image

from driving_lab.graphics.native_view import DrivingView, MeshData
from driving_lab.graphics.scene_lighting import shadow_projection


# GPU input structures in native/vulkan/renderer.cpp.
VERTEX = np.dtype([("position", "3f"), ("normal", "3f"), ("uv", "2f"), ("color", "4u1")])
RANGE = np.dtype([("first", "u4"), ("count", "u4"), ("texture", "u4"),
                  ("blend", "u4"), ("response", "4f"), ("emissive_cutoff", "4f")])
LIT, SKIN, UNLIT, LINE, MARKER = range(5)


class Vulkan:
    def __init__(self, window, shadow_size):
        library = "dl_vulkan.dll" if os.name == "nt" else "libdl_vulkan.so"
        path = Path(__file__).with_name(library)
        if not path.is_file():
            path = os.environ.get("DRIVING_LAB_VULKAN")
        if not path:
            raise RuntimeError("Vulkan backend unavailable in this build. Use --renderer opengl.")
        try:
            api = self.api = C.CDLL(str(path))
        except OSError as error:
            raise RuntimeError(f"Cannot load {library}. Check the Vulkan 1.3 driver. {error}") from error
        ptr, uint, real = C.c_void_p, C.c_uint32, C.c_float
        api.dl_vk_error.argtypes = ()
        api.dl_vk_error.restype = C.c_char_p
        api.dl_vk_create.argtypes = (ptr, uint)
        api.dl_vk_create.restype = ptr
        api.dl_vk_destroy.argtypes = (ptr,)
        api.dl_vk_destroy.restype = None
        api.dl_vk_name.argtypes = (ptr,)
        api.dl_vk_name.restype = C.c_char_p
        api.dl_vk_size.argtypes = (ptr, C.POINTER(C.c_int), C.POINTER(C.c_int))
        api.dl_vk_size.restype = None
        signatures = {
            "mesh": (ptr, uint, ptr, uint), "texture": (uint, uint, ptr),
            "skin": (ptr, uint, uint), "palette": (ptr, C.c_size_t),
            "begin": (uint, uint, uint, uint, ptr), "static_shadow": (),
            "dynamic_shadow": (C.c_int,), "scene": (C.c_int, C.c_int),
            "draw": (uint, ptr, uint, ptr, C.c_int),
            "instrument": (ptr, ptr, uint, uint, ptr),
            "hud": (), "panel": (uint, uint, ptr, real, real, real, real),
            "end": (), "wait": (), "present": (), "read": (ptr,),
        }

        def check(result, function, args):
            if result < 0:
                raise RuntimeError("Vulkan: " + api.dl_vk_error().decode(errors="replace"))
            return result

        for name, signature in signatures.items():
            function = getattr(api, "dl_vk_" + name)
            function.argtypes = (ptr, *signature)
            function.restype = C.c_int
            function.errcheck = check
            setattr(self, name, function)
        self.handle = api.dl_vk_create(window, shadow_size)
        if not self.handle:
            raise RuntimeError("Vulkan: " + api.dl_vk_error().decode(errors="replace"))
        self.name = api.dl_vk_name(self.handle).decode(errors="replace")
        self.textures = {}

    def upload(self, source):
        key = id(source)
        if key not in self.textures:
            image = source.convert("RGBA") if source.mode != "RGBA" else source
            texture = self.texture(self.handle, *image.size, image.tobytes())
            self.textures[key] = source, texture
        return self.textures[key][1]

    def size(self):
        w, h = C.c_int(), C.c_int()
        self.api.dl_vk_size(self.handle, C.byref(w), C.byref(h))
        return max(1, w.value), max(1, h.value)

    def close(self):
        self.api.dl_vk_destroy(self.handle)
        self.handle = None


def packed_matrix(matrix):
    return np.ascontiguousarray(matrix.T, dtype=np.float32)


def projection_matrix(frustum, orthographic):
    _, right, _, top, near, far = frustum
    if orthographic:
        return np.diag((1/right, 1/top, -2/(far-near), 1.))
    return np.array([[near/right, 0, 0, 0], [0, near/top, 0, 0],
                     [0, 0, -(far+near)/(far-near), -2*far*near/(far-near)],
                     [0, 0, -1, 0]])


def part_transform(part, state):
    """Rigid transform around the same wheel or steering pivot used by pose_part."""
    handwheel = part.kind == "handwheel"
    angle = (-math.radians(state.steering_angle_deg) if handwheel else
             state.wheel_rotation_rad[part.wheel] if part.kind == "wheel" else 0.)
    axis = np.asarray(part.axis, dtype=float)
    x, y, z = axis
    sn, cs = math.sin(angle), math.cos(angle)
    rotation = (cs*np.eye(3) + (1-cs)*np.outer(axis, axis)
                + sn*np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]]))
    matrix = np.eye(4)
    if not handwheel:
        angle = state.wheel_steer_rad[part.wheel]
        sn, cs = math.sin(angle), math.cos(angle)
        rotation = np.array([[cs, 0, sn], [0, 1, 0], [-sn, 0, cs]]) @ rotation
    matrix[:3, :3] = rotation
    matrix[:3, 3] = part.pivot - rotation @ part.pivot
    travel = getattr(state, "wheel_suspension_travel_m", None)
    if travel is not None and part.wheel is not None:
        matrix[1, 3] += travel[part.wheel]
    return matrix


def draw_ranges(groups):
    result = np.empty(len(groups), dtype=RANGE)
    for i, (texture, alpha, _, _, _, material, _, blend, count, offset) in enumerate(groups):
        result[i] = (offset//4, count, texture, blend,
                     (material.ambient, material.diffuse, material.specular, material.shininess),
                     (*material.emissive, material.alpha_ref if alpha else -1.))
    return result


class VulkanMesh(MeshData):
    def __init__(self, meshes, textures, *args, rig=None, **kwargs):
        self.vk = textures
        self.rig = rig
        super().__init__(meshes, textures, *args, **kwargs)
        self.ranges = draw_ranges(self.groups)
        self.onboard = draw_ranges([g for g in self.cockpit_groups if not g[3]])
        self.casters = draw_ranges([g for g in self.shadow_groups if g[6] and not g[7]])
        self.parts = [g[4] for g in self.groups]
        self.onboard_parts = [g[4] for g in self.cockpit_groups if not g[3]]
        self.caster_parts = [g[4] for g in self.shadow_groups if g[6] and not g[7]]

    def upload(self, positions, colors, indices, uv, normals):
        vertices = np.empty(len(positions), dtype=VERTEX)
        if self.rig is not None:
            stream = self.rig.vertex_stream()
            positions, normals = stream[:, :3], stream[:, 3:6]
            weights = np.ascontiguousarray(stream[:, 6:])
            self.vk.skin(self.vk.handle, weights.ctypes.data, len(weights), len(self.rig.skin[0]))
        vertices["position"], vertices["normal"] = positions, normals
        vertices["color"], vertices["uv"] = colors, uv
        indices = np.ascontiguousarray(indices, dtype=np.uint32)
        self.id = self.vk.mesh(self.vk.handle, vertices.ctypes.data, len(vertices),
                               indices.ctypes.data, indices.size)

    def draw(self, matrix, ranges=None, kind=LIT):
        if ranges is None:
            ranges = self.ranges
        if len(ranges):
            transform = packed_matrix(matrix)
            self.vk.draw(self.vk.handle, self.id, ranges.ctypes.data, len(ranges), transform.ctypes.data, kind)

    def draw_track(self, matrix, camera=None, center=None):
        if self.track_batches is not None:
            self.draw(matrix, self.ranges[self.track_batches.visible(camera, center)])

    def draw_car(self, matrix, poses, cockpit=False, shadow=False):
        ranges, parts = self.ranges, self.parts
        if shadow:
            ranges, parts = self.casters, self.caster_parts
        elif cockpit:
            ranges, parts = self.onboard, self.onboard_parts
        for index, part in enumerate(parts):
            self.draw(matrix if part is None else matrix @ poses[part], ranges[index:index+1])


class VulkanView(DrivingView):
    def __init__(self, sdl, window, sim):
        self.sdl, self.window, self.sim = sdl, window, sim
        self.scale = (getattr(sim.args, "render_scale", None) or 100) / 100
        self.shadow_size = {"off": 0, "low": 1024, "high": 2048}[getattr(sim.args, "shadows", None) or "high"]
        self.shadow_center = None
        self.light = np.eye(4)
        self.vk = self.textures = Vulkan(window, self.shadow_size)
        try:
            self.init_scene(sim)
            self.driver_angle = None
            self.init_extras()
        except BaseException:
            self.close()
            raise

    geometry = VulkanMesh

    def init_extras(self):
        self.map_line = None
        if len(self.center):
            points = np.zeros((len(self.center)+1, 3), np.float32)
            points[:-1, ::2] = self.center
            points[-1] = points[0]
            # The same sequential index buffer is used as a line strip.
            indices = np.arange(len(points), dtype=np.uint32)
            vertices = np.zeros(len(points), dtype=VERTEX)
            vertices["position"] = points
            vertices["color"] = (176, 223, 215, 255)
            self.map_line = self.vk.mesh(self.vk.handle, vertices.ctypes.data, len(vertices),
                                         indices.ctypes.data, len(indices))
            self.line_range = np.zeros(1, dtype=RANGE)
            self.line_range["count"] = len(indices)
            self.line_range["emissive_cutoff"][:, 3] = -1
        arrow = [(0, 0, 9), (-5, 0, -5), (5, 0, -5)]
        self.marker = VulkanMesh([(arrow, [(0, 1, 2)], (255, 202, 73))], self.vk)
        if not self.real_track:
            plane = [(-1600, 0, -1600), (-1600, 0, 1600), (1600, 0, 1600), (1600, 0, -1600)]
            self.floor = VulkanMesh([(plane, [(0, 1, 2), (0, 2, 3)], (122, 137, 111))], self.vk)

    def renderer_info(self):
        lines = ["Vulkan  " + self.vk.name]
        if self.driver is not None:
            lines.append("Driver animation  GPU")
        return lines

    def update_driver(self, angle):
        transforms, normals = self.driver_rig.palette(angle)
        rows = np.zeros((len(transforms), 6, 4), np.float32)
        rows[:, :3] = transforms[:, :, :3].transpose(0, 2, 1)
        rows[:, 3:, :3] = normals.transpose(0, 2, 1)
        self.vk.palette(self.vk.handle, rows.ctypes.data, rows.nbytes)
        self.driver_angle = angle

    def render(self, camera, cmd, paused, calibration, help_open, frame_dt=0.):
        vk, state = self.vk, self.sim.state
        self.size = w, h = vk.size()
        view, ground, body = self.camera_pose(w, h, camera, state)
        eye = self.view_matrix
        inverse = np.linalg.inv(eye)
        projection = projection_matrix(self.frustum, camera == "map")
        shadows = bool(self.real_track and camera != "map" and self.shadow_size)
        center = np.array([state.x, ground, state.z])
        refresh = shadows and (self.shadow_center is None or math.dist(center, self.shadow_center) > 8.)
        if refresh:
            self.shadow_center = center
            self.light = shadow_projection(center, self.sun, 82.)
            texels = .5*self.shadow_size
            self.light[:2, 3] = np.round(self.light[:2, 3]*texels)/texels
        frame = np.empty(76, np.float32)
        for i, matrix in enumerate((projection, self.light, self.light @ inverse, inverse)):
            frame[16*i:16*(i+1)] = matrix.T.ravel()
        frame[64:68] = (*(eye[:3, :3] @ self.sun), 0.)
        frame[68:72] = (*self.sun, 0.)
        frame[72:] = 0.
        if view is not None:
            frame[72:74] = view[-1], view[-1]*h/w
        if shadows:
            frame[74] = 1/self.shadow_size
        vk.begin(vk.handle, w, h, max(1, round(w*self.scale)), max(1, round(h*self.scale)), frame.ctypes.data)
        if self.driver and self.driver_angle != state.steering_angle_deg:
            self.update_driver(state.steering_angle_deg)
        poses = {part: part_transform(part, state) for part in set(self.car.parts) if part is not None}
        if shadows:
            if refresh:
                vk.static_shadow(vk.handle)
                self.track.draw_track(np.eye(4), center=center)
            vk.dynamic_shadow(vk.handle, refresh)
            self.car.draw_car(body, poses, shadow=True)
            if self.driver:
                self.driver.draw(body, self.driver.casters, SKIN)
        vk.scene(vk.handle, shadows, camera != "map")
        if not self.real_track:
            floor = np.eye(4)
            floor[:3, 3] = state.x, ground-.35, state.z
            self.floor.draw(eye @ floor, kind=UNLIT)
        self.track.draw_track(eye, camera=view)
        car_eye = eye @ body
        if camera != "nose" and (camera != "cockpit" or self.has_body):
            self.car.draw_car(car_eye, poses, cockpit=camera == "cockpit")
            if self.driver:
                ranges = self.driver.onboard if camera == "cockpit" else self.driver.ranges
                self.driver.draw(car_eye, ranges, SKIN)
        if camera in ("cockpit", "chase"):
            for matrix, part, color, texture, vertices in self.instruments.readings(state, cmd, self.sim.car_script):
                if part is not None and part not in poses:
                    poses[part] = part_transform(part, state)
                parent = car_eye if part is None else car_eye @ poses[part]
                transform = packed_matrix(parent @ matrix.T)
                tint = np.array((*color, 255), np.float32) / 255
                vk.instrument(vk.handle, transform.ctypes.data, vertices.ctypes.data, len(vertices),
                              texture, tint.ctypes.data)
        if camera == "map":
            self.draw_map(state, ground)
        vk.hud(vk.handle)
        self.panel_index = 0
        self.draw_hud(camera, cmd, paused, calibration, help_open, frame_dt)
        vk.end(vk.handle)

    def draw_map(self, state, ground):
        model = np.eye(4)
        model[1, 3] = ground
        if self.map_line is not None:
            transform = packed_matrix(self.view_matrix @ model)
            self.vk.draw(self.vk.handle, self.map_line, self.line_range.ctypes.data, 1,
                         transform.ctypes.data, LINE)
        sn, cs = math.sin(state.heading), math.cos(state.heading)
        model[:3, :3] = self.map_units_per_pixel * np.array([[cs, 0, sn], [0, 1, 0], [-sn, 0, cs]])
        model[:3, 3] = state.x, ground, state.z
        self.marker.draw(self.view_matrix @ model, kind=MARKER)

    def panel(self, image, x, y, size=None):
        if image.mode != "RGBA":
            image = image.convert("RGBA")
        slot = self.panel_index
        self.panel_index += 1
        if slot == len(self.panel_textures):
            self.panel_textures.append(None)
        pixels = None if self.panel_textures[slot] is image else image.tobytes()
        self.panel_textures[slot] = image
        self.vk.panel(self.vk.handle, *image.size, pixels, x, y, *(size or image.size))

    def screenshot(self, path):
        w, h = self.size
        pixels = np.empty((h, w, 4), np.uint8)
        self.vk.read(self.vk.handle, pixels.ctypes.data)
        path = Path(path).expanduser()
        path.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(pixels[:, :, 2::-1]).save(path)

    def present(self):
        self.vk.present(self.vk.handle)

    def close(self):
        self.vk.close()
