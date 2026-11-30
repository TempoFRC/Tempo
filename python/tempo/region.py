"""
Region: an area of the field. The method a region is passed to decides what the
planner does with it::

    .avoid(Region.circle(HUB, 0.6))          # stay out of it
    .stay_within(Region.zone(Zone.named("alliance")))   # stay inside it

one region type serves both uses. The same three shapes and the same
coordinates lower to ``AvoidZone`` or to ``KeepIn`` at the call site, so a
region built once can be passed to either method.

Coordinates are in the authoring alliance's field frame; Tempo mirrors them for
the opposite alliance. Only convex shapes are representable.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, Union

from .avoid_zone import AvoidZone
from .keep_in import KeepIn
from ._geometry import xy_of

if TYPE_CHECKING:
    from wpimath.geometry import Translation2d  # type: ignore[import]


class Region:
    """build one with the factories below; never construct the shapes directly."""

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
        """disc centered at ``(center_x_m, center_y_m)`` with radius ``radius_m``, in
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
    def rectangle(min_x: float, min_y: float, max_x: float, max_y: float) -> "Region.Rectangle":
        """Axis-aligned rectangle, in meters.

        :param min_x: the smaller x, in meters
        :param min_y: the smaller y, in meters
        :param max_x: the larger x, in meters; greater than ``min_x``
        :param max_y: the larger y, in meters; greater than ``min_y``

        :returns: the rectangle
        """
        if min_x >= max_x or min_y >= max_y:
            raise ValueError(
                "region rectangle: min_x/min_y must be strictly less than max_x/max_y")
        return Region.Rectangle(float(min_x), float(min_y), float(max_x), float(max_y))

    @staticmethod
    def circle(center: Union["Translation2d", float], y_or_radius: float,
               radius: float = None) -> "Region.Circle":
        """Disc around a wpimath ``Translation2d`` or an ``(x, y)`` pair
        (``circle(center, radius)``), or around ``(center_x, center_y)``
        (``circle(x, y, radius)``), in meters.

        :param center: the center, a wpimath ``Translation2d`` or an ``(x, y)`` pair; or
            the center x, in meters
        :param y_or_radius: the radius in meters after a center point; or the center y,
            in meters
        :param radius: the radius in meters, after ``x, y``; positive

        :returns: the disc
        """
        xy = None if isinstance(center, (int, float)) else xy_of(center)
        if xy is not None:
            cx, cy, r = xy[0], xy[1], y_or_radius
        else:
            cx, cy, r = center, y_or_radius, radius
        if r is None or not r > 0:
            raise ValueError(f"region circle: radius must be positive; got {r}")
        return Region.Circle(float(cx), float(cy), float(r))

    @staticmethod
    def square(center: Union["Translation2d", float], y_or_side: float,
               side: float = None) -> "Region.Square":
        """Axis-aligned square, same two calling shapes as :meth:`circle`.

        :param center: the center, a wpimath ``Translation2d`` or an ``(x, y)`` pair; or
            the center x, in meters
        :param y_or_side: the side length in meters after a center point; or the center
            y, in meters
        :param side: the side length in meters, after ``x, y``; positive

        :returns: the square
        """
        xy = None if isinstance(center, (int, float)) else xy_of(center)
        if xy is not None:
            cx, cy, s = xy[0], xy[1], y_or_side
        else:
            cx, cy, s = center, y_or_side, side
        if s is None or not s > 0:
            raise ValueError(f"region square: side length must be positive; got {s}")
        return Region.Square(float(cx), float(cy), float(s))

    @staticmethod
    def zone(zone) -> "Region.Rectangle":
        """the bounds of a named game-pack element. Resolved now, so
        ``Tempo.configure(...)`` must have run.

        :param zone: the pack element, a ``Zone``

        :returns: a rectangle covering the element's bounds
        """
        return Region._element(zone.id, 0.0)

    @staticmethod
    def near(zone, margin_m: float) -> "Region.Rectangle":
        """:meth:`zone` grown outward by ``margin_m``: "within this far of it".

        :param zone: the pack element, a ``Zone``
        :param margin_m: how far to grow the bounds outward, in meters

        :returns: a rectangle covering the element's bounds grown by ``margin_m``
        """
        return Region._element(zone.id, float(margin_m))

    @staticmethod
    def _element(element_id: str, margin: float) -> "Region.Rectangle":
        from .tempo_facade import Tempo
        from .types import TempoException

        bounds = Tempo.pack()._element_bounds(element_id)
        if bounds is None:
            raise TempoException(
                f"no field element named '{element_id}' in the game pack")
        return Region.Rectangle(
            bounds[0] - margin, bounds[1] - margin,
            bounds[2] + margin, bounds[3] + margin)


def _as_keep_in(region) -> object:
    """``region`` as a keep-in constraint. A square lowers to its rectangle, the
    planner has no square keep-in case, and they cover the same area."""
    if isinstance(region, Region.Rectangle):
        return KeepIn.rectangle(region.min_x_m, region.min_y_m, region.max_x_m, region.max_y_m)
    if isinstance(region, Region.Circle):
        return KeepIn.circle(region.center_x_m, region.center_y_m, region.radius_m)
    if isinstance(region, Region.Square):
        half = region.side_length_m / 2.0
        return KeepIn.rectangle(
            region.center_x_m - half, region.center_y_m - half,
            region.center_x_m + half, region.center_y_m + half)
    raise TypeError(f"expected a Region shape; got {type(region)}")


def _as_avoid_zone(region) -> object:
    """``region`` as an avoid zone."""
    if isinstance(region, Region.Rectangle):
        return AvoidZone.rectangle(
            region.min_x_m, region.min_y_m, region.max_x_m, region.max_y_m)
    if isinstance(region, Region.Circle):
        return AvoidZone.circle(region.center_x_m, region.center_y_m, region.radius_m)
    if isinstance(region, Region.Square):
        return AvoidZone.square(
            region.center_x_m, region.center_y_m, region.side_length_m)
    raise TypeError(f"expected a Region shape; got {type(region)}")


# attached as methods so `region.as_keep_in()` reads the same as Java's
# `region.asKeepIn()`, without giving the three shapes a common base class.
for _shape in (Region.Rectangle, Region.Circle, Region.Square):
    _shape.as_keep_in = _as_keep_in
    _shape.as_avoid_zone = _as_avoid_zone
