"""footprint radii and aim headings take the core's correctly rounded hypot and
atan2, the bits Java and C++ hand the planner."""

from __future__ import annotations

import ctypes
import struct

from tempo import _core_math, _native
from tempo._aim import Aim
from tempo.config import RobotFootprint
from tempo._geometry import _Point

from .conftest import requires_native


def _bits(v: float) -> int:
    return struct.unpack("<Q", struct.pack("<d", v))[0]


@requires_native
def test_circumradius_is_the_cores_correctly_rounded_hypot() -> None:
    # hypot(0.4, 0.4): glibc on x86-64 returns the next double up
    assert _bits(RobotFootprint.square(0.8).circumradius_m) == 0x3FE21A1851FF630A


@requires_native
def test_a_baked_aim_heading_is_the_cores_correctly_rounded_atan2() -> None:
    # atan2(4, 5): Java's StrictMath returns the next double up
    heading = Aim.toward(_Point(5.0, 4.0)).baked_heading_rad(_Point(0.0, 0.0))
    assert _bits(heading) == 0x3FE5977A5103EA92


@requires_native
def test_the_math_symbols_come_from_the_gil_keeping_handle() -> None:
    # live aims call atan2 every tick; a CDLL call releases the GIL, and taking
    # it back can wait out the interpreter's switch interval while another
    # thread is busy
    assert _core_math._fast is _native._fast
    for name in (
        "tempo_math_hypot_v1",
        "tempo_math_atan2_v1",
        "tempo_math_sin_v1",
        "tempo_math_cos_v1",
    ):
        assert getattr(_native._fast, name)._flags_ & ctypes._FUNCFLAG_PYTHONAPI
        assert not getattr(_native._lib, name)._flags_ & ctypes._FUNCFLAG_PYTHONAPI
