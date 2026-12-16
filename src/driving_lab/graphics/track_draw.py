"""One native submission per track pass, with context-local GL entry points."""
import ctypes as C
import os
from pathlib import Path
import sys


class DrawAPI(C.Structure):
    functions = ("Enable", "Disable", "DepthMask", "BlendFunc", "BindTexture", "AlphaFunc",
                 "Uniform1f", "Uniform3f", "Uniform4f", "MultiDrawElements")
    uniforms = ("useTexture", "response", "emissive")
    _fields_ = [(name, C.c_void_p) for name in functions] + [(name, C.c_int) for name in uniforms]


class Material(C.Structure):
    _fields_ = [("texture", C.c_uint), ("alpha_test", C.c_int), ("blend", C.c_int),
                ("alpha_ref", C.c_float), ("ambient", C.c_float), ("diffuse", C.c_float),
                ("specular", C.c_float), ("shininess", C.c_float), ("emissive", C.c_float * 3)]


class TrackDraw:
    @classmethod
    def create(cls, sdl, lighting, materials):
        path = Path(__file__).with_name("dl_draw.dll" if os.name == "nt" else "libdl_draw.so")
        if not path.is_file():
            path = os.environ.get("DRIVING_LAB_DRAW")
        if not path:
            return None
        try:
            submit = C.CDLL(str(path)).dl_draw_track
        except (OSError, AttributeError) as error:
            print(f"driving-lab: using Python draw submission ({error})", file=sys.stderr)
            return None
        addresses = [sdl.GL_GetProcAddress(("gl" + name).encode()) for name in DrawAPI.functions]
        if not all(addresses):
            return None
        api = DrawAPI(*addresses, *(lighting.uniform[name] for name in DrawAPI.uniforms))
        return cls(submit, api, materials)

    def __init__(self, submit, api, materials):
        self.api = api
        self.materials = (Material * len(materials))()
        for i, (texture, alpha_test, props, blend) in enumerate(materials):
            self.materials[i] = Material(texture, alpha_test, blend, props.alpha_ref,
                                         props.ambient, props.diffuse, props.specular,
                                         props.shininess, tuple(props.emissive))
        self.submit = submit
        submit.argtypes = (C.POINTER(DrawAPI), C.POINTER(Material), C.c_void_p, C.c_void_p,
                           C.c_void_p, C.c_size_t, C.c_int)
        submit.restype = None

    def draw(self, ids, counts, offsets, lit):
        self.submit(self.api, self.materials, ids.ctypes.data, counts.ctypes.data,
                    offsets.ctypes.data, len(ids), lit)
