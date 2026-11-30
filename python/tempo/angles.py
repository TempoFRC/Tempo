"""
heading factories for rotation and aim targets
(``Composer.rotation_target``, ``Composer.aim_target``, ``to(x, y, heading)``).

the core ``tempo`` package is WPILib-free, so, unlike the Java ``Angles`` class
that returns ``Rotation2d``, these are plain free functions returning
**radians**. Keeps call sites unit-explicit::

    .rotation_target(0.5, deg(90))

every angle here names a heading to face, never an amount to spin. The core
wraps each commanded heading into ``[-pi, pi]`` before the follower reads it, so
``deg(450)`` and ``deg(90)`` are the same target. Angular rates live in
:mod:`tempo.rates`, which wraps nothing.
"""

from __future__ import annotations
import math

_TAU = 2.0 * math.pi


def deg(degrees: float) -> float:
    """a heading from degrees, returned in radians.

    :param degrees: the heading, in degrees

    :returns: the heading, in radians
    """
    return math.radians(degrees)


def rad(radians: float) -> float:
    """a heading in radians (identity; for symmetry with :func:`deg`).

    :param radians: the heading, in radians

    :returns: the heading, in radians
    """
    return float(radians)


def turn_fraction(fraction: float) -> float:
    """a heading from a fraction of a full turn, returned in radians.

    ``0.25`` faces a quarter turn counter-clockwise, ``-0.5`` faces the opposite
    direction. The value is returned unwrapped: ``0.75`` gives ``1.5 * pi``. A
    route faces the same heading as it does for ``-0.25``.

    :param fraction: the heading as a fraction of a full turn, counter-clockwise

    :returns: the heading, in radians
    """
    return fraction * _TAU
