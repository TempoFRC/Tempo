"""
KeepIn / Zone: keep-in regions for the Composer ``stay_within(...)`` API.

a keep-in region is the convex mirror of an avoid zone: the planned route must
stay inside it. Only rectangles and circles (convex) are representable. The
planner erodes the region by the robot radius to keep the footprint inside
at any heading.
"""

from __future__ import annotations
from dataclasses import dataclass


class KeepIn:
    """Factory + variant container for keep-in regions.

    ``KeepIn.rectangle(min_x, min_y, max_x, max_y)`` / ``KeepIn.circle(cx, cy, r)``.
    """

    @dataclass(frozen=True)
    class Rectangle:
        """axis-aligned rectangle from ``(min_x_m, min_y_m)`` to ``(max_x_m, max_y_m)``,
        in meters."""
        min_x_m: float
        min_y_m: float
        max_x_m: float
        max_y_m: float

        def grown_by(self, margin: float) -> "KeepIn.Rectangle":
            """a copy grown outward by ``margin`` meters.

            :param margin: how far to grow outward, in meters

            :returns: the grown copy
            """
            return KeepIn.Rectangle(
                self.min_x_m - margin, self.min_y_m - margin,
                self.max_x_m + margin, self.max_y_m + margin,
            )

    @dataclass(frozen=True)
    class Circle:
        """disc centered at ``(center_x_m, center_y_m)`` with radius ``radius_m``, in
        meters."""
        center_x_m: float
        center_y_m: float
        radius_m: float

        def grown_by(self, margin: float) -> "KeepIn.Circle":
            """a copy grown outward by ``margin`` meters.

            :param margin: how far to grow outward, in meters

            :returns: the grown copy
            """
            return KeepIn.Circle(self.center_x_m, self.center_y_m, self.radius_m + margin)

    @staticmethod
    def rectangle(min_x: float, min_y: float, max_x: float, max_y: float) -> "KeepIn.Rectangle":
        """a rectangular keep-in region (meters).

        :param min_x: the smaller x, in meters
        :param min_y: the smaller y, in meters
        :param max_x: the larger x, in meters; greater than ``min_x``
        :param max_y: the larger y, in meters; greater than ``min_y``

        :returns: the rectangular keep-in
        """
        if min_x >= max_x or min_y >= max_y:
            raise ValueError("keep-in rectangle: min must be strictly less than max")
        return KeepIn.Rectangle(min_x, min_y, max_x, max_y)

    @staticmethod
    def circle(center_x: float, center_y: float, radius: float) -> "KeepIn.Circle":
        """a circular keep-in region (meters).

        :param center_x: the center x, in meters
        :param center_y: the center y, in meters
        :param radius: the radius, in meters; positive

        :returns: the circular keep-in
        """
        if radius <= 0:
            raise ValueError(f"keep-in circle: radius must be positive; got {radius}")
        return KeepIn.Circle(center_x, center_y, radius)


@dataclass(frozen=True)
class Zone:
    """a reference to a named pack element (zone/obstacle/avoid zone) by id,
    used with the Composer ``stay_within(...)`` API."""

    id: str

    @staticmethod
    def named(id_str: str) -> "Zone":
        """reference the pack element with the given id.

        :param id_str: the pack element's TOML ``id``

        :returns: a reference to the element
        """
        return Zone(id_str)
