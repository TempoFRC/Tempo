"""hypot, atan2, sin and cos from tempo_core, correctly rounded, the values the
planner computes. Robot radii, footprint outlines and aim headings go through
these so Python, Java and C++ hand the planner the same bits on every target:
``math`` rounds some arguments to the neighboring double, and differently by
platform."""

from __future__ import annotations

from ._native import _fast


def hypot(x: float, y: float) -> float:
    """``sqrt(x**2 + y**2)``, correctly rounded."""
    return _fast.tempo_math_hypot_v1(x, y)


def atan2(y: float, x: float) -> float:
    """the angle of (``x``, ``y``), correctly rounded."""
    return _fast.tempo_math_atan2_v1(y, x)


def sin(x: float) -> float:
    """``sin(x)``, correctly rounded."""
    return _fast.tempo_math_sin_v1(x)


def cos(x: float) -> float:
    """``cos(x)``, correctly rounded."""
    return _fast.tempo_math_cos_v1(x)
