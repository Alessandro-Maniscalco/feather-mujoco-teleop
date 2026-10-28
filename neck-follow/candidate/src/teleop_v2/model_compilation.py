"""Release startup compiler storage; retain the unchanged compiled model."""
import ctypes
import mujoco


def compile_model(xml):
    cache = mujoco.mj_getCache()
    capacity = mujoco.mj_getCacheCapacity(cache)
    mujoco.mj_setCacheCapacity(cache, 0)
    spec = None
    try:
        spec = mujoco.MjSpec.from_string(xml)
        return spec.compile()
    finally:
        spec = None
        mujoco.mj_setCacheCapacity(cache, capacity)


def release_startup_heap():
    """Return freed pages on the qualified Linux/glibc host, before control."""
    trim = getattr(ctypes.CDLL(None), 'malloc_trim', None)
    if trim is not None:
        trim.argtypes = [ctypes.c_size_t]
        trim.restype = ctypes.c_int
        trim(0)
