"""Typed handle for a crossable terrain feature from the loaded game pack."""

from __future__ import annotations

import math
from typing import Any, Optional

from ._geometry import _Point, _Pose, point_xy

class Terrain:
    """a crossable terrain feature from the loaded game pack, referenced by its
    TOML ``id``.

    used with :meth:`Composer.cross` to declare an ordered terrain crossing. The
    id is resolved against the game pack when the route is built; an unknown id
    raises there rather than yielding a route with the crossing dropped.

    ::

        .cross(Terrain.named("bumpLeft"))
        .cross(Terrain.named("bumpLeft").crossing_depth(1.0))
    """

    def __init__(self, terrain_id: str, *, _target: Optional[_Point] = None,
                 _heading_rad: Optional[float] = None, _crossing_depth_m: float = 0.0) -> None:
        """a reference to the terrain ``terrain_id``; :meth:`named` is the usual spelling.

        :param terrain_id: the terrain's ``id`` in the game pack
        :param _target: the crossing target, set by :meth:`target`
        :param _heading_rad: the crossing heading in radians, set by :meth:`target`
        :param _crossing_depth_m: the crossing depth in meters, set by :meth:`crossing_depth`
        """
        self._id = terrain_id
        self._target = _target
        self._heading_rad = _heading_rad
        self._crossing_depth_m = _crossing_depth_m

    @staticmethod
    def named(terrain_id: str) -> "Terrain":
        """the terrain with the given game-pack ``id`` (the TOML ``[[terrain]] id`` field).

        :param terrain_id: the terrain's ``id`` in the game pack; not blank

        :returns: a reference to that terrain. Raises ``ValueError`` if the id is blank
        """
        if terrain_id is None:
            raise ValueError("terrain id must not be None")
        if not str(terrain_id).strip():
            raise ValueError("terrain id must not be blank")
        return Terrain(str(terrain_id))

    @property
    def id(self) -> str:
        """the game-pack id this refers to."""
        return self._id

    def crossing_depth(self, depth_m: float) -> "Terrain":
        """move an automatic off-line crossing inward by this distance in meters.

        the depth is measured from the near-edge crossing point toward the
        terrain centroid and clamped there. A direct leg already crossing the
        terrain is unchanged. Positive depth cannot be combined with a target.

        :param depth_m: distance inward from the near edge, in meters; 0 is the edge itself

        :returns: a new ``Terrain`` with the depth set
        """
        depth_m = float(depth_m)
        _validate_crossing_depth(depth_m)
        if depth_m > 0 and self._target is not None:
            raise ValueError("[Tempo] positive crossing depth cannot be combined with a target")
        return Terrain(self._id, _target=self._target, _heading_rad=self._heading_rad,
                       _crossing_depth_m=depth_m)

    def target(self, point: Any, y_m: Any = None, *, heading_rad: Any = None) -> "Terrain":
        """require a field position and an optional fixed crossing heading.

        a pose supplies both position and heading. A point or separate x/y
        coordinates holds the entry heading unless an override is supplied.
        for a point or pose, the second positional argument overrides heading;
        ``heading_rad`` accepts that override for every form. Headings are
        radians or rotation objects exposing ``radians()``. Each call replaces
        the entire target, including any previous heading.

        :param point: the field position the crossing passes through: a ``Translation2d``, a
            ``Pose2d``, an ``(x, y)`` pair, or the x coordinate in meters
        :param y_m: the y coordinate in meters when ``point`` is an x coordinate; with a point or
            pose, a replacement heading
        :param heading_rad: heading held through the crossing, in radians or a rotation; ``None``
            keeps the pose's heading, or the entry heading for a point

        :returns: a new ``Terrain`` with the target set
        """
        if self._crossing_depth_m > 0:
            raise ValueError("[Tempo] positive crossing depth cannot be combined with a target")
        is_point = True
        if isinstance(point, (_Point, _Pose)):
            x, y = float(point.x_m), float(point.y_m)
        elif (xy := point_xy(point)) is not None:
            x, y = xy
        else:
            if y_m is None:
                raise TypeError("[Tempo] crossing target must be a point, pose, or x/y coordinates")
            x, y = float(point), float(y_m)
            is_point = False
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError("[Tempo] crossing target coordinates must be finite")
        if is_point:
            if y_m is not None:
                if heading_rad is not None:
                    raise TypeError("[Tempo] crossing heading must be supplied only once")
                heading_rad = y_m
            if heading_rad is None:
                is_pose = True
                if isinstance(point, _Pose):
                    heading_rad = point.heading_rad
                elif hasattr(point, "rotation"):
                    heading_rad = point.rotation()
                elif hasattr(point, "getRotation"):
                    heading_rad = point.getRotation()
                else:
                    is_pose = False
                if is_pose and heading_rad is None:
                    raise ValueError("[Tempo] crossing pose heading must not be None")
        if heading_rad is not None:
            heading_rad = (float(heading_rad.radians()) if hasattr(heading_rad, "radians")
                           else float(heading_rad))
            if not math.isfinite(heading_rad):
                raise ValueError("[Tempo] crossing heading must be finite")
        return Terrain(self._id, _target=_Point(x, y), _heading_rad=heading_rad,
                       _crossing_depth_m=self._crossing_depth_m)

    def _validate_crossing(self) -> None:
        _validate_crossing_depth(self._crossing_depth_m)
        if self._crossing_depth_m > 0 and self._target is not None:
            raise ValueError("[Tempo] positive crossing depth cannot be combined with a target")
        if self._heading_rad is not None and self._target is None:
            raise ValueError("[Tempo] crossing heading requires a target")

    def __repr__(self) -> str:
        return f"Terrain({self._id})"


def _validate_crossing_depth(depth_m: float) -> None:
    if not math.isfinite(depth_m) or depth_m < 0:
        raise ValueError("[Tempo] crossing depth must be finite and >= 0")
    if not math.isfinite(2 * depth_m):
        raise ValueError("[Tempo] crossing depth is too large")


def _crossing_parts(crossing: tuple) -> tuple[str, float, Optional[_Point], Optional[float]]:
    terrain, allowance = crossing
    if isinstance(terrain, Terrain):
        terrain._validate_crossing()
        return terrain.id, float(allowance), terrain._target, terrain._heading_rad
    return terrain, float(allowance), None, None
