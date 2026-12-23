# SPDX-License-Identifier: MIT
"""thermalnative — finds and loads native/ (Rust, C ABI) for p2thermal.py and uvclite.py.

Both callers keep their pure-Python path; `lib()` returns None whenever the native one should not be used, and they
fall back silently. Not used when:
  * HEATLAYER_NATIVE=0 (the off switch, for a bad build on the headset or an A/B measurement), or
  * no build at HEATLAYER_NATIVE=<path> / native/target/release/libthermal_native.so, or
  * the build is older than its source (a stale .so would silently disagree with the Python it stands in for).
The Rust crate is not part of this repository; without it the Python path runs.
"""
import ctypes as C
import os

HERE = os.path.dirname(os.path.abspath(__file__))
CRATE = os.path.join(HERE, "..", "native")
DEFAULT = os.path.join(CRATE, "target", "release", "libthermal_native.so")
VERSION = 1

_lib, _tried, why = None, False, "not loaded yet"


class Spot(C.Structure):
    _fields_ = [("bres", C.c_double), ("peak", C.c_int32), ("x", C.c_int32), ("y", C.c_int32), ("area", C.c_int32),
                ("bx0", C.c_int32), ("by0", C.c_int32), ("bx1", C.c_int32), ("by1", C.c_int32)]


def _stale(so):
    src = os.path.join(CRATE, "src", "lib.rs")
    return os.path.exists(src) and os.path.getmtime(src) > os.path.getmtime(so)


def lib():
    global _lib, _tried, why
    if _tried:
        return _lib
    _tried = True
    env = os.environ.get("HEATLAYER_NATIVE", "")
    if env == "0":
        why = "off (HEATLAYER_NATIVE=0)"
        return None
    so = env or DEFAULT
    if not os.path.exists(so):
        why = f"no build at {so}"
        return None
    if not env and _stale(so):
        why = f"stale build (src/lib.rs newer than {so}); rebuild it"
        return None
    try:
        L = C.CDLL(so)
        if L.thermal_native_version() != VERSION:
            why = f"version {L.thermal_native_version()} != {VERSION}"
            return None
    except (OSError, AttributeError) as e:
        why = f"load failed: {e}"
        return None
    L.hs_find.restype = C.c_int64
    L.hs_find.argtypes = [C.c_void_p, C.c_size_t, C.c_size_t, C.c_size_t, C.c_double, C.c_double, C.c_double,
                          C.c_int64, C.c_size_t, C.POINTER(C.c_double), C.POINTER(Spot), C.c_size_t]
    L.p2_minmax.restype = C.c_int
    L.p2_minmax.argtypes = [C.c_void_p, C.c_size_t, C.POINTER(C.c_int64)]
    L.uvc_new.restype = C.c_void_p
    L.uvc_new.argtypes = [C.c_void_p, C.c_uint8, C.c_size_t, C.c_size_t, C.c_size_t, C.c_size_t]
    L.uvc_submit.restype = C.c_int
    L.uvc_submit.argtypes = [C.c_void_p]
    L.uvc_pump.restype = C.c_int64
    L.uvc_pump.argtypes = [C.c_void_p, C.c_void_p, C.c_int64, C.c_void_p, C.c_size_t, C.POINTER(C.c_double)]
    L.uvc_feed.restype = None
    L.uvc_feed.argtypes = [C.c_void_p, C.c_char_p, C.c_size_t]
    L.uvc_test_xfer.restype = None
    L.uvc_test_xfer.argtypes = [C.c_void_p, C.c_void_p]
    L.uvc_stats.restype = None
    L.uvc_stats.argtypes = [C.c_void_p, C.POINTER(C.c_uint64)]
    L.uvc_stop.restype = None
    L.uvc_stop.argtypes = [C.c_void_p]
    L.uvc_close.restype = C.c_int64
    L.uvc_close.argtypes = [C.c_void_p, C.c_void_p]
    _lib, why = L, f"native ({so})"
    return L
