"""OpenGL 2.1 daylight materials and a local directional depth map."""

import ctypes as C
import math
from pathlib import Path

from driving_lab.ui.garage_setup import read_ini

import numpy as np


VERTEX = """
#version 120
uniform mat4 shadowFromEye, worldFromEye;
uniform int skyPass;
uniform vec2 viewExtents;
varying vec3 skyRay;
varying vec3 normalEye, positionEye, shadowPosition;
void main() {
    if (skyPass != 0) {
        gl_Position = vec4(gl_Vertex.xy, 0.0, 1.0);
        skyRay = mat3(worldFromEye) * vec3(gl_Vertex.xy * viewExtents, -1.);
        return;
    }
    vec4 eye = gl_ModelViewMatrix * gl_Vertex;
    gl_Position = gl_ProjectionMatrix * eye;
    normalEye = gl_NormalMatrix * gl_Normal;
    positionEye = eye.xyz;
    shadowPosition = (shadowFromEye * eye).xyz * 0.5 + 0.5;
    gl_FrontColor = gl_Color;
    gl_TexCoord[0] = gl_MultiTexCoord0;
}
"""

FRAGMENT = """
#version 120
uniform sampler2D albedo, shadowDepth;
uniform int skyPass;
uniform vec3 sunWorld;
varying vec3 skyRay;
uniform vec3 sunEye, emissive;
uniform vec4 response;
uniform float useTexture, shadowTexel;
varying vec3 normalEye, positionEye, shadowPosition;
void main() {
    if (skyPass != 0) {
        vec3 ray = normalize(skyRay);
        float elevation = max(0., ray.y);
        float daylight = smoothstep(-.12, .20, sunWorld.y);
        vec3 sky = mix(vec3(.995, .998, 1.), vec3(.54, .83, .98), pow(elevation, 1.25));
        float sun = pow(max(0., dot(ray, sunWorld)), 120.);
        sky = mix(sky, vec3(1., .96, .83), sun);
        gl_FragColor = vec4(mix(vec3(.02, .035, .07), sky, daylight), 1.);
        return;
    }
    vec4 base = gl_Color;
    if (useTexture > 0.5) base *= texture2D(albedo, gl_TexCoord[0].st);
    vec3 n = normalize(normalEye);
    float cosine = max(dot(n, sunEye), 0.0);
    float visibility = 1.0;
    vec3 uvz = shadowPosition;
    if (shadowTexel > 0.0 && all(greaterThan(uvz, vec3(0.0))) && all(lessThan(uvz, vec3(1.0)))) {
        float receiverDepth = uvz.z - (0.00035 + (1.0 - cosine) * 0.001);
        float lit = 0.0;
        for (int i = -1; i <= 1; ++i) {
            for (int j = -1; j <= 1; ++j) {
                float depth = texture2D(shadowDepth, uvz.xy + vec2(float(i), float(j)) * shadowTexel).r;
                lit += step(receiverDepth, depth);
            }
        }
        visibility = lit / 9.0;
    }
    float ambientDay = mix(.014, 1.0, smoothstep(-.15, .22, sunWorld.y));
    float directDay = smoothstep(-.02, .10, sunWorld.y);
    vec3 light = vec3(2.7, 3.0, 3.5) * response.x * ambientDay;
    light += vec3(36.0, 32.0, 27.0) * response.y * cosine * visibility * directDay;
    vec3 halfDir = normalize(sunEye - normalize(positionEye));
    float spec = directDay * cosine * visibility * response.z * pow(max(0.0, dot(n, halfDir)), max(1.0, response.w));
    vec3 linear = pow(base.rgb, vec3(2.2)) * light + spec * vec3(1.0, .94, .85) + emissive;
    // Filmic shoulder prevents bright materials clipping before the display transform.
    vec3 mapped = (linear * (2.51 * linear + .03)) / (linear * (2.43 * linear + .59) + .14);
    gl_FragColor = vec4(pow(clamp(mapped, 0.0, 1.0), vec3(1.0 / 2.2)), base.a);
}
"""


def sunlight(conditions, track_root):
    """Prefer an observed sun vector; otherwise use the track's solar path and session hour angle."""
    if conditions and conditions.sun_direction is not None:
        return np.array(conditions.sun_direction, dtype=float)
    lighting = read_ini(Path(track_root) / "data/lighting.ini").get("LIGHTING", {}) if track_root else {}
    def angle(key, default):
        try:
            value = float(lighting.get(key, default))
            return math.radians(value if math.isfinite(value) else default)
        except ValueError:
            return math.radians(default)
    tilt = angle("SUN_PITCH_ANGLE", 35)
    north = angle("SUN_HEADING_ANGLE", 0)
    hour = math.radians(conditions.sun_angle_deg if conditions and conditions.sun_angle_deg is not None else 0)
    east, up, forward = -math.sin(hour), math.cos(hour)*math.cos(tilt), math.cos(hour)*math.sin(tilt)
    return np.array([east*math.cos(north) + forward*math.sin(north), up,
                     forward*math.cos(north) - east*math.sin(north)])


def shadow_projection(center, sun, radius):
    """World to directional-light clip space, with smaller depths nearer the sun."""
    sun = np.array(sun, dtype=float)
    sun /= np.linalg.norm(sun)
    right = np.cross((0., 1., 0.), sun)
    if np.linalg.norm(right) < 1e-6:
        right = np.array((1., 0., 0.))
    right /= np.linalg.norm(right)
    rotation = np.stack((right, np.cross(sun, right), -sun))
    projection = np.eye(4)
    projection[:3, :3] = rotation / np.array([[radius], [radius], [150.]])
    projection[:3, 3] = -(projection[:3, :3] @ center)
    return projection


class Daylight:
    """One shadow pass for nearby geometry and one forward colour pass."""

    def __init__(self, sdl, gl, shadows="high"):
        self.gl = gl
        i, u, f, p = C.c_int, C.c_uint, C.c_float, C.c_void_p
        specs = {
            "CreateShader": (u, u), "ShaderSource": (None, u, i, p, p),
            "CompileShader": (None, u), "GetShaderiv": (None, u, u, p),
            "GetShaderInfoLog": (None, u, i, p, p), "DeleteShader": (None, u),
            "CreateProgram": (u,), "AttachShader": (None, u, u), "LinkProgram": (None, u),
            "GetProgramiv": (None, u, u, p), "GetProgramInfoLog": (None, u, i, p, p),
            "UseProgram": (None, u), "DeleteProgram": (None, u),
            "GetUniformLocation": (i, u, C.c_char_p),
            "Uniform2f": (None, i, f, f), "Uniform3f": (None, i, f, f, f), "Uniform4f": (None, i, f, f, f, f),
            "Uniform1i": (None, i, i), "Uniform1f": (None, i, f),
            "UniformMatrix4fv": (None, i, i, C.c_ubyte, p),
            "ActiveTexture": (None, u), "DrawBuffer": (None, u), "ReadBuffer": (None, u),
        }
        for name, sig in specs.items():
            setattr(self, name, C.CFUNCTYPE(*sig)(sdl.GL_GetProcAddress(("gl"+name).encode())))
        self.program = self.CreateProgram()
        for kind, source in ((0x8B31, VERTEX), (0x8B30, FRAGMENT)):
            shader = self.CreateShader(kind)
            ptr = C.c_char_p(source.encode())
            self.ShaderSource(shader, 1, C.byref(ptr), None)
            self.CompileShader(shader)
            try:
                self.check(self.GetShaderiv, self.GetShaderInfoLog, shader, 0x8B81)
                self.AttachShader(self.program, shader)
            finally:
                self.DeleteShader(shader)
        self.LinkProgram(self.program)
        self.check(self.GetProgramiv, self.GetProgramInfoLog, self.program, 0x8B82)
        self.uniform = {n: self.GetUniformLocation(self.program, n.encode()) for n in
                        ("albedo", "shadowDepth", "shadowFromEye", "sunEye", "emissive",
                         "response", "shadowTexel", "useTexture", "worldFromEye", "skyPass", "sunWorld", "viewExtents")}
        self.UseProgram(self.program)
        self.Uniform1i(self.uniform["albedo"], 0)
        self.Uniform1i(self.uniform["shadowDepth"], 1)
        self.UseProgram(0)
        self.resolution = 0
        self.depth, self.fbo = u(), u()
        self.static_depth, self.static_fbo = u(), u()
        self.shadow_center = None
        if shadows == "off":
            return
        # Core OpenGL 3 or the EXT framebuffer extension on older compatibility drivers.
        for name, sig in {"GenFramebuffers": (None, i, p), "DeleteFramebuffers": (None, i, p),
                          "BindFramebuffer": (None, u, u), "CheckFramebufferStatus": (u, u),
                          "FramebufferTexture2D": (None, u, u, u, u, i)}.items():
            proc = sdl.GL_GetProcAddress(("gl"+name).encode()) or sdl.GL_GetProcAddress(("gl"+name+"EXT").encode())
            if not proc:
                return
            setattr(self, name, C.CFUNCTYPE(*sig)(proc))
        size = C.c_int()
        gl.GetIntegerv(0x0D33, C.byref(size))
        resolution = min(size.value, 1024 if shadows == "low" else 2048)
        for depth, fbo in ((self.depth, self.fbo), (self.static_depth, self.static_fbo)):
            gl.GenTextures(1, C.byref(depth))
            gl.BindTexture(0x0DE1, depth.value)
            gl.TexImage2D(0x0DE1, 0, 0x81A6, resolution, resolution, 0, 0x1902, 0x1405, None)
            for pname, value in ((0x2801, 0x2600), (0x2800, 0x2600), (0x2802, 0x812F), (0x2803, 0x812F)):
                gl.TexParameteri(0x0DE1, pname, value)
            self.GenFramebuffers(1, C.byref(fbo))
            self.BindFramebuffer(0x8D40, fbo.value)
            self.FramebufferTexture2D(0x8D40, 0x8D00, 0x0DE1, depth.value, 0)
            self.DrawBuffer(0)
            self.ReadBuffer(0)
            if self.CheckFramebufferStatus(0x8D40) != 0x8CD5:
                break
        else:
            self.resolution = resolution
        self.BindFramebuffer(0x8D40, 0)
        gl.BindTexture(0x0DE1, 0)

    @staticmethod
    def check(get_status, get_log, handle, flag):
        status = C.c_int()
        get_status(handle, flag, C.byref(status))
        if not status.value:
            buf = C.create_string_buffer(2048)
            get_log(handle, len(buf), None, buf)
            raise RuntimeError("OpenGL daylight shader: " + buf.value.decode(errors="replace"))

    def shadows(self, track, car, driver, state, body, ground, sun):
        if not self.resolution:
            return np.eye(4)
        radius = 82.
        center = np.array([state.x, ground, state.z])
        # Track geometry is static for the session. Keep its shadow projection
        # anchored while the car moves inside the central portion of the map.
        refresh = (self.shadow_center is None or np.linalg.norm(center - self.shadow_center) > 8.
                   or not np.array_equal(sun, self.shadow_sun))
        if refresh:
            self.shadow_center, self.shadow_sun = center, np.array(sun)
            self.light = shadow_projection(center, sun, radius)
            texels = self.resolution * .5
            self.light[:2, 3] = np.round(self.light[:2, 3] * texels) / texels
        light = self.light
        g = self.gl
        self.BindFramebuffer(0x8D40, self.static_fbo.value)
        g.Viewport(0, 0, self.resolution, self.resolution)
        g.MatrixMode(0x1701)
        g.LoadMatrixf(np.ascontiguousarray(light.T, dtype=np.float32).ctypes.data)
        g.MatrixMode(0x1700)
        g.LoadIdentity()
        if refresh:
            g.Clear(0x0100)
            track.draw(shadow_center=center)
        # Seed the dynamic map with the static depths, then draw moving casters
        # into it at their current pose. All transfers remain on the GPU.
        g.BindTexture(0x0DE1, self.depth.value)
        g.CopyTexSubImage2D(0x0DE1, 0, 0, 0, 0, 0, self.resolution, self.resolution)
        g.BindTexture(0x0DE1, 0)
        self.BindFramebuffer(0x8D40, self.fbo.value)
        g.PushMatrix()
        g.MultMatrixf(np.ascontiguousarray(body.T, dtype=np.float32).ctypes.data)
        car.draw(state=state, shadow_center=center)
        if driver is not None:
            driver.draw(shadow_center=center)
        g.PopMatrix()
        self.BindFramebuffer(0x8D40, 0)
        return light

    def sky(self, view, sun, aspect, tan_half_fov):
        self.UseProgram(self.program)
        self.Uniform1i(self.uniform["skyPass"], 1)
        world = np.ascontiguousarray(np.linalg.inv(view).T, dtype=np.float32)
        self.UniformMatrix4fv(self.uniform["worldFromEye"], 1, False, world.ctypes.data)
        self.Uniform3f(self.uniform["sunWorld"], *sun)
        self.Uniform2f(self.uniform["viewExtents"], tan_half_fov * aspect, tan_half_fov)
        g = self.gl
        g.Disable(0x0B71)
        g.Begin(7)
        for x, y in ((-1., -1.), (1., -1.), (1., 1.), (-1., 1.)):
            g.Vertex2f(x, y)
        g.End()
        g.Enable(0x0B71)
        self.Uniform1i(self.uniform["skyPass"], 0)
        self.UseProgram(0)

    def begin(self, view, light, sun, shadows):
        self.UseProgram(self.program)
        self.ActiveTexture(0x84C1)
        self.gl.BindTexture(0x0DE1, self.depth.value)
        self.ActiveTexture(0x84C0)
        matrix = np.ascontiguousarray((light @ np.linalg.inv(view)).T, dtype=np.float32)
        self.UniformMatrix4fv(self.uniform["shadowFromEye"], 1, False, matrix.ctypes.data)
        self.Uniform3f(self.uniform["sunEye"], *(view[:3, :3] @ sun))
        self.Uniform3f(self.uniform["sunWorld"], *sun)
        self.Uniform1f(self.uniform["shadowTexel"], 1/self.resolution if shadows and self.resolution else 0.)

    def material(self, texture, material):
        self.Uniform1f(self.uniform["useTexture"], float(bool(texture)))
        self.Uniform4f(self.uniform["response"], material.ambient, material.diffuse,
                       material.specular, material.shininess)
        self.Uniform3f(self.uniform["emissive"], *material.emissive)

    def end(self):
        self.UseProgram(0)
        self.ActiveTexture(0x84C1)
        self.gl.BindTexture(0x0DE1, 0)
        self.ActiveTexture(0x84C0)

    def close(self):
        for fbo in (self.fbo, self.static_fbo):
            if fbo.value:
                self.DeleteFramebuffers(1, C.byref(fbo))
        for depth in (self.depth, self.static_depth):
            if depth.value:
                self.gl.DeleteTextures(1, C.byref(depth))
        self.DeleteProgram(self.program)
