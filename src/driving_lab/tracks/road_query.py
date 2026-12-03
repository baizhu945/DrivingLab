"""Optional native point sampler shared by the desktop and headless runtimes."""
import ctypes as C
import os
from pathlib import Path
import sys


class RoadPlanes(C.Structure):
    _fields_ = [(name, C.c_void_p) for name in ("triangles", "bary_u", "bary_v", "slopes")]


def _load():
    filename = "road_query.dll" if os.name == "nt" else "libdl_road.so"
    path = Path(__file__).with_name(filename)
    if not path.is_file():
        path = os.environ.get("DRIVING_LAB_ROAD")
    if not path:
        return None
    try:
        hit = C.CDLL(str(path)).dl_road_hit
    except (OSError, AttributeError) as error:
        print(f"driving-lab: using array road sampler ({error})", file=sys.stderr)
        return None
    hit.argtypes = (C.POINTER(RoadPlanes), C.c_void_p, C.c_size_t, C.c_double, C.c_double, C.c_double)
    hit.restype = C.c_ssize_t
    return hit


road_hit = _load()
