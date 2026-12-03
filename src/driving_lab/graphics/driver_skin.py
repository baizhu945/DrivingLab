"""Pose the driver's mesh once for both the shadow and colour passes."""
import ctypes as C
import sys

import numpy as np


VERTEX = """
#version 130
in vec3 position, normal;
in vec4 joints, weights;
uniform sampler2D palette;
out vec3 posedPosition, posedNormal;
void main() {
    posedPosition = vec3(0.);
    posedNormal = vec3(0.);
    for (int i = 0; i < 4; ++i) {
        float weight = weights[i];
        if (weight == 0.) continue;
        int bone = int(joints[i]);
        vec4 p = vec4(position * weight, weight);
        vec3 n = normal * weight;
        for (int axis = 0; axis < 3; ++axis) {
            posedPosition[axis] += dot(p, texelFetch(palette, ivec2(axis, bone), 0));
            posedNormal[axis] += dot(n, texelFetch(palette, ivec2(axis + 3, bone), 0).xyz);
        }
    }
    gl_Position = vec4(posedPosition, 1.);
}
"""

ARRAY_BUFFER = 0x8892
FEEDBACK_BUFFER = 0x8C8E
RASTERIZER_DISCARD = 0x8C89
TEXTURE_2D = 0x0DE1
RGBA, FLOAT = 0x1908, 0x1406


class DriverSkin:
    """OpenGL 3 transform feedback writes straight into the existing mesh VBOs."""

    @classmethod
    def create(cls, sdl, gl, shaders, rig, geometry):
        major = gl.version.partition(".")[0]
        if geometry is None or not major.isdigit() or int(major) < 3:
            return None
        skin = cls(gl, shaders, rig, geometry)
        try:
            skin.setup(sdl)
        except RuntimeError as exc:
            skin.close()
            print(f"driving-lab: CPU driver animation ({exc})", file=sys.stderr)
            return None
        return skin

    def __init__(self, gl, shaders, rig, geometry):
        self.gl, self.api, self.rig = gl, shaders, rig
        self.outputs = geometry.ids[0], geometry.ids[4]
        self.program = 0
        self.vao, self.input, self.texture = C.c_uint(), C.c_uint(), C.c_uint()

    def setup(self, sdl):
        i, u, p = C.c_int, C.c_uint, C.c_void_p
        functions = {
            "TransformFeedbackVaryings": (u, i, C.POINTER(C.c_char_p), u),
            "BindAttribLocation": (u, u, C.c_char_p),
            "BeginTransformFeedback": (u,), "EndTransformFeedback": (),
            "BindBufferBase": (u, u, u),
            "GenVertexArrays": (i, p), "BindVertexArray": (u,), "DeleteVertexArrays": (i, p),
            "EnableVertexAttribArray": (u,), "VertexAttribPointer": (u, i, u, C.c_ubyte, i, p),
        }
        for name, args in functions.items():
            addr = sdl.GL_GetProcAddress(("gl" + name).encode())
            if not addr:
                raise RuntimeError("missing gl" + name)
            setattr(self, name, C.CFUNCTYPE(None, *args)(addr))
        gl, api = self.gl, self.api
        self.program = api.CreateProgram()
        shader = api.CreateShader(0x8B31)
        try:
            text = C.c_char_p(VERTEX.encode())
            api.ShaderSource(shader, 1, C.byref(text), None)
            api.CompileShader(shader)
            api.check(api.GetShaderiv, api.GetShaderInfoLog, shader, 0x8B81)
            api.AttachShader(self.program, shader)
        finally:
            api.DeleteShader(shader)
        for index, name in enumerate((b"position", b"normal", b"joints", b"weights")):
            self.BindAttribLocation(self.program, index, name)
        varyings = (C.c_char_p * 2)(b"posedPosition", b"posedNormal")
        self.TransformFeedbackVaryings(self.program, 2, varyings, 0x8C8D)  # separate attributes
        api.LinkProgram(self.program)
        api.check(api.GetProgramiv, api.GetProgramInfoLog, self.program, 0x8B82)
        stream = self.rig.vertex_stream()
        self.count = len(stream)
        bones = len(self.rig.skin[0])
        limit = C.c_int()
        gl.GetIntegerv(0x0D33, C.byref(limit))
        if bones > limit.value:
            raise RuntimeError("joint palette exceeds the driver's texture limit")
        self.pixels = np.zeros((bones, 6, 4), dtype=np.float32)
        gl.GenTextures(1, C.byref(self.texture))
        gl.BindTexture(TEXTURE_2D, self.texture.value)
        for param in (0x2800, 0x2801):
            gl.TexParameteri(TEXTURE_2D, param, 0x2600)
        gl.TexImage2D(TEXTURE_2D, 0, 0x8814, 6, bones, 0, RGBA, FLOAT, None)
        gl.BindTexture(TEXTURE_2D, 0)
        self.GenVertexArrays(1, C.byref(self.vao))
        self.BindVertexArray(self.vao.value)
        gl.GenBuffers(1, C.byref(self.input))
        gl.BindBuffer(ARRAY_BUFFER, self.input.value)
        gl.BufferData(ARRAY_BUFFER, stream.nbytes, stream.ctypes.data, 0x88E4)
        for index, (size, offset) in enumerate(((3, 0), (3, 3), (4, 6), (4, 10))):
            self.EnableVertexAttribArray(index)
            self.VertexAttribPointer(index, size, FLOAT, False, stream.strides[0], offset * stream.itemsize)
        self.BindVertexArray(0)
        gl.BindBuffer(ARRAY_BUFFER, 0)

    def pose(self, steering_deg):
        transforms, normals = self.rig.palette(steering_deg)
        self.pixels[:, :3] = transforms[:, :, :3].transpose(0, 2, 1)
        self.pixels[:, 3:, :3] = normals.transpose(0, 2, 1)
        g = self.gl
        # Unit 0 is the default sampler and is active between material passes.
        g.BindTexture(TEXTURE_2D, self.texture.value)
        g.TexSubImage2D(TEXTURE_2D, 0, 0, 0, 6, len(self.pixels), RGBA, FLOAT, self.pixels.ctypes.data)
        self.api.UseProgram(self.program)
        self.BindVertexArray(self.vao.value)
        for index, buffer in enumerate(self.outputs):
            self.BindBufferBase(FEEDBACK_BUFFER, index, buffer)
        g.Enable(RASTERIZER_DISCARD)
        self.BeginTransformFeedback(0)  # GL_POINTS
        g.DrawArrays(0, 0, self.count)
        self.EndTransformFeedback()
        g.Disable(RASTERIZER_DISCARD)
        for index in range(len(self.outputs)):
            self.BindBufferBase(FEEDBACK_BUFFER, index, 0)
        self.BindVertexArray(0)
        self.api.UseProgram(0)
        g.BindTexture(TEXTURE_2D, 0)

    def close(self):
        if self.vao.value:
            self.DeleteVertexArrays(1, C.byref(self.vao))
        if self.input.value:
            self.gl.DeleteBuffers(1, C.byref(self.input))
        if self.texture.value:
            self.gl.DeleteTextures(1, C.byref(self.texture))
        if self.program:
            self.api.DeleteProgram(self.program)
