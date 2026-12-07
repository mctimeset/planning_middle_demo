"""Optional locally built kernels; missing/stale binaries use Python normally."""
import ctypes
from functools import lru_cache
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import sys

ROOT=Path(__file__).resolve().parents[2]
SOURCE=ROOT/'planning_middle_demo/native/navigation.c'
_EXACT_HIT=ctypes.CFUNCTYPE(ctypes.c_int,ctypes.c_double,ctypes.c_double)


def library_path():
    fingerprint=hashlib.sha256(SOURCE.read_bytes()).hexdigest()[:20]
    suffix='.dll' if sys.platform=='win32' else '.dylib' if sys.platform=='darwin' else '.so'
    return ROOT/'.work/native_navigation'/(
        f'{sys.platform}-{platform.machine().lower()}-{fingerprint}{suffix}')


@lru_cache(maxsize=1)
def _load():
    if os.environ.get('MARL_NAV_NATIVE')=='off':return None
    try:
        path=library_path()
        manifest=json.loads(path.with_suffix(path.suffix+'.json').read_text(encoding='utf-8'))
        if manifest['sha256']!=hashlib.sha256(path.read_bytes()).hexdigest():return None
        library=ctypes.CDLL(str(path))
        library.nav_version.restype=ctypes.c_int
        if library.nav_version()!=1:return None
        library.nav_astar.argtypes=(ctypes.POINTER(ctypes.c_ubyte),ctypes.c_int,ctypes.c_int,
            ctypes.c_int,ctypes.c_int,ctypes.c_double,ctypes.c_double,
            ctypes.POINTER(ctypes.c_size_t),ctypes.POINTER(ctypes.c_int))
        library.nav_astar.restype=ctypes.POINTER(ctypes.c_int32)
        library.nav_free.argtypes=(ctypes.c_void_p,)
        library.nav_free.restype=None
        library.nav_mark_edge.argtypes=(ctypes.POINTER(ctypes.c_ubyte),ctypes.c_int,ctypes.c_int,
            *([ctypes.c_double]*9),_EXACT_HIT)
        library.nav_mark_edge.restype=ctypes.c_int
        short_calls=ctypes.PyDLL(str(path))
        short_calls.nav_segment_clear.argtypes=(*([ctypes.c_double]*4),
            ctypes.POINTER(ctypes.c_double),ctypes.c_int,ctypes.c_double,ctypes.c_double)
        short_calls.nav_segment_clear.restype=ctypes.c_int
        library.nav_segment_clear=short_calls.nav_segment_clear
        return library
    except (OSError,ValueError,KeyError,AttributeError):
        return None


def find_path(blocked,nx,ny,start,goal):
    """Return cell IDs, [] if unreachable, or None for the Python fallback."""
    library=_load()
    if library is None or not isinstance(blocked,bytearray) or len(blocked)!=nx*ny:
        return None
    memory=(ctypes.c_ubyte*len(blocked)).from_buffer(blocked)
    count,status=ctypes.c_size_t(),ctypes.c_int()
    result=library.nav_astar(memory,nx,ny,start,goal,math.sqrt(2),math.sqrt(2)-2.0,
        ctypes.byref(count),ctypes.byref(status))
    if status.value==1:return []
    if status.value or not result:return None
    try:
        return [result[i] for i in range(count.value)]
    finally:
        library.nav_free(result)


def available():
    return _load() is not None


def rasterize_edge(blocked,nx,ny,x0,y0,cell,margin,first,second):
    library=_load()
    if library is None or not isinstance(blocked,bytearray) or len(blocked)!=nx*ny:
        return False
    from .geometry import point_segment_distance
    threshold=margin+1e-9
    @_EXACT_HIT
    def exact(x,y):
        return int(point_segment_distance((x,y),first,second)<threshold)
    tolerance=max(1e-10,64*math.ulp(max(1.,abs(x0),abs(y0),
        *(abs(float(value)) for point in (first,second) for value in point))))
    memory=(ctypes.c_ubyte*len(blocked)).from_buffer(blocked)
    return bool(library.nav_mark_edge(memory,nx,ny,x0,y0,cell,margin,
        first[0],first[1],second[0],second[1],tolerance,exact))


def segment_clear(start,end,polygon,threshold,buffers):
    """Conservative fast certificate; False means use the original predicate."""
    library=_load()
    if library is None or len(polygon)<3:return False
    key=id(polygon)
    cached=buffers.get(key)
    if cached is None or cached[0] is not polygon:
        values=[float(value) for point in polygon for value in point]
        if not all(math.isfinite(value) and abs(value)<=1e12 for value in values):return False
        memory=(ctypes.c_double*len(values))(*values)
        magnitude=max(1.,*(abs(value) for value in values))
        cached=(polygon,memory,magnitude)
        buffers[key]=cached
    tolerance=max(1e-9,128*math.ulp(max(cached[2],
        *(abs(float(value)) for point in (start,end) for value in point))))
    return bool(library.nav_segment_clear(start[0],start[1],end[0],end[1],
        cached[1],len(polygon),threshold,tolerance))
