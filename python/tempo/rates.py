"""
Angular rate factories for the turn-rate caps of rotation and aim targets
(``Composer.rotation_target``, ``Composer.aim_target``).

the core ``tempo`` package is WPILib-free, so, unlike the Java ``Rates`` class
that returns ``AngularVelocity``, these are plain free functions returning
**radians per second**. Keeps call sites unit-explicit::

    .rotation_target(0.5, angle, deg_per_sec(180))

a rate is a magnitude, so nothing here is wrapped: ``rot_per_sec(2)`` is two
full turns per second. Headings live in :mod:`tempo.angles`, which the core
wraps into ``[-pi, pi]``.
"""

from __future__ import annotations
import math

_TAU = 2.0 * math.pi


def deg_per_sec(degrees_per_second: float) -> float:
    """an angular velocity in degrees/sec, returned in radians/sec.

    :param degrees_per_second: the rate, in degrees per second

    :returns: the rate, in radians per second
    """
    return math.radians(degrees_per_second)


def rad_per_sec(radians_per_second: float) -> float:
    """an angular velocity in radians/sec (identity).

    :param radians_per_second: the rate, in radians per second

    :returns: the rate, in radians per second
    """
    return float(radians_per_second)


def rot_per_sec(rotations_per_second: float) -> float:
    """an angular velocity in rotations/sec, returned in radians/sec.

    :param rotations_per_second: the rate, in rotations per second

    :returns: the rate, in radians per second
    """
    return rotations_per_second * _TAU
