"""
AvoidZone: custom keep-out regions for the Composer ``avoid(...)`` API.

mirrors the Java/C++ ``AvoidZone``: a region the robot routes around. Three
shapes, rectangle, circle, square, analogous to (and the opposite of) the
:class:`~tempo.KeepIn` regions used by ``stay_within``.

all avoid zones apply to all robots; there is no per-alliance filtering.
"""

from __future__ import annotations
from dataclasses import dataclass


class AvoidZone:
    """Factory + variant container for custom avoid zones.

    ``AvoidZone.rectangle(min_x, min_y, max_x, max_y)`` /
    ``AvoidZone.circle(cx, cy, r)`` / ``AvoidZone.square(cx, cy, side)``.
    """

    @dataclass(frozen=True)
    class Rectangle:
        """axis-aligned rectangle from ``(min_x_m, min_y_m)`` to ``(max_x_m, max_y_m)``,
        in meters."""
        min_x_m: float
        min_y_m: float
        max_x_m: float
        max_y_m: float

    @dataclass(frozen=True)
    class Circle:
        """circle centered at ``(center_x_m, center_y_m)`` with radius ``radius_m``, in
        meters."""
        center_x_m: float
        center_y_m: float
        radius_m: float

    @dataclass(frozen=True)
    class Square:
        """axis-aligned square centered at ``(center_x_m, center_y_m)`` with side
        ``side_length_m``, in meters."""
        center_x_m: float
        center_y_m: float
        side_length_m: float

    @staticmethod
    def rectangle(min_x: float, min_y: float, max_x: float, max_y: float) -> "AvoidZone.Rectangle":
        """Axis-aligned rectangle from bottom-left ``(min_x, min_y)`` to
        top-right ``(max_x, max_y)``, in meters.

        :param min_x: the smaller x, in meters
        :param min_y: the smaller y, in meters
        :param max_x: the larger x, in meters; greater than ``min_x``
        :param max_y: the larger y, in meters; greater than ``min_y``

        :returns: the rectangular avoid zone
        """
        if min_x >= max_x or min_y >= max_y:
            raise ValueError(
                "rectangle avoid zone: min_x/min_y must be strictly less than max_x/max_y")
        return AvoidZone.Rectangle(min_x, min_y, max_x, max_y)

    @staticmethod
    def circle(center_x: float, center_y: float, radius: float) -> "AvoidZone.Circle":
        """Circle centered at ``(center_x, center_y)`` with the given radius, in meters.

        :param center_x: the center x, in meters
        :param center_y: the center y, in meters
        :param radius: the radius, in meters; positive

        :returns: the circular avoid zone
        """
        if radius <= 0:
            raise ValueError(f"circle avoid zone: radius must be positive; got {radius}")
        return AvoidZone.Circle(center_x, center_y, radius)

    @staticmethod
    def square(center_x: float, center_y: float, side: float) -> "AvoidZone.Square":
        """Axis-aligned square centered at ``(center_x, center_y)`` with the given
        side length, in meters. Equivalent to a rectangle with equal width/height.

        :param center_x: the center x, in meters
        :param center_y: the center y, in meters
        :param side: the side length, in meters; positive

        :returns: the square avoid zone
        """
        if side <= 0:
            raise ValueError(f"square avoid zone: side length must be positive; got {side}")
        return AvoidZone.Square(center_x, center_y, side)
