"""The chassis angular limits a route runs under when the robot config names none.

A holonomic robot's wheels turn the chassis about its center, so the fastest
turn is the one that drives the outermost wheel at its top speed: ``v / r``
rad/s for the robot's ``Speed.FULL`` velocity ``v`` and the drive radius ``r``
(the largest swerve module offset; a mecanum drive's largest ``|x| + |y|``
wheel offset; without module offsets the footprint's: its circumradius for
swerve, its largest ``|x| + |y|`` vertex for mecanum, ``sqrt(2)`` times the
robot radius without an outline).

The angular acceleration is the chassis torque over its moment of inertia.
The wheels push with the force that gives ``Speed.FULL``'s acceleration ``a``,
within the drive current limit and grip, through their mean lever arm ``r``
(the swerve module offset, a mecanum wheel's ``|x| + |y|``), against a uniform
plate over the bumper outline (the drivetrain frame grown by its bumper
thicknesses), or over the outline when the footprint names no frame:
``a r / k^2`` rad/s^2 for the squared radius of gyration ``k^2``. Without
wheel positions the drive radius would overstate the lever arm, and the cap is
``a / r`` over the drive radius. A differential drive's turn rate follows its
path's curvature and takes no default. A cap the config names is kept as
named up to the drivetrain's ceiling, and an infinite one runs at that ceiling,
or uncapped where the config has no drive model.

``tests/fixtures/api/defaultAngularLimits.json`` pins the arithmetic for Java,
Python and C++. Mirrors Java ``com.tempo.internal.AngularDefaults``.
"""

from __future__ import annotations

from ._authoring import query
from typing import TYPE_CHECKING, Optional, Sequence, Tuple

from ._geometry import xy_of

if TYPE_CHECKING:
    from .config import _ResolvedConfig


def velocity_radps(config: "_ResolvedConfig") -> float:
    """the turn-rate cap (rad/s) routes run under: the config's, else the
    default; 0 for none."""
    from ._route_config import config_handle
    return config_handle(config).angular()[0]


def acceleration_radps2(config: "_ResolvedConfig") -> float:
    """the angular acceleration cap (rad/s^2) routes run under; 0 for none."""
    from ._route_config import config_handle
    return config_handle(config).angular()[1]


def effective(stated: float, derived: float) -> float:
    """the cap a route runs under given the one the config states and the
    default: a positive finite statement is kept, positive infinity leaves the
    turn uncapped (0), and anything else takes the default."""
    return query({"op": "effectiveAngular", "stated": stated, "derived": derived})


def default_acceleration_radps2(kind: str, module_offsets: Optional[Sequence[Tuple[float, float]]],
                        vertices: Sequence[Tuple[float, float]],
                        frame_and_bumpers_m: Optional[Sequence[float]],
                        mecanum_turn_radius_m: Optional[float], robot_radius_m: float,
                        acceleration_mps2: float) -> float:
    """the default chassis angular acceleration (rad/s^2) for a drive of
    ``kind`` (``"swerve"``, ``"mecanum"`` or ``"differential"``) with linear
    acceleration ``acceleration_mps2``: ``a r / k^2`` for the mean lever arm
    ``r`` of its wheel offsets and the bumper outline's (or the outline's)
    squared radius of gyration, and ``a`` over the drive radius without wheel
    offsets; 0 where that is not a finite positive rate.
    ``frame_and_bumpers_m`` is ``(length, width)`` or ``(length, width, front,
    back, left, right)``, None when no frame is known."""
    return query({"op": "angularAcceleration", "kind": kind,
                  "moduleOffsets": list(module_offsets or []), "vertices": list(vertices),
                  "frame": None if frame_and_bumpers_m is None else list(frame_and_bumpers_m[:2]),
                  "bumpers": (list(frame_and_bumpers_m[2:6])
                              if frame_and_bumpers_m is not None and len(frame_and_bumpers_m) >= 6
                              else None),
                  "mecanumTurnRadius": mecanum_turn_radius_m, "robotRadius": robot_radius_m,
                  "acceleration": acceleration_mps2})


def caps(radius_m: float, velocity_mps: float, acceleration_mps2: float) -> Tuple[float, float]:
    """``(v / r, a / r)``, each 0 when it is not a finite positive rate."""
    return tuple(query({"op": "angularCaps", "radius": radius_m,
                        "velocity": velocity_mps, "acceleration": acceleration_mps2}))


def drive_radius_m(config: "_ResolvedConfig") -> float:
    """the radius the wheels of ``config``'s drivetrain turn the chassis about."""
    if config.drivetrain_type == "differential":
        return 0.0
    if config.drivetrain_type == "mecanum":
        vertices = [(p.x_m, p.y_m) for p in config.resolved_footprint()._vertices]
        mecanum = config.mecanum
        stated = None if mecanum is None else mecanum.turn_radius_m()
        return mecanum_radius_m(stated, vertices, config.robot_radius_m)
    offsets = config.module_offsets_m
    points = None
    if offsets is not None:
        points = [_offset_xy(o) for o in offsets]
    return swerve_radius_m(points, config.robot_radius_m)


def _offset_xy(offset) -> Tuple[float, float]:
    """a module offset as ``(x, y)`` meters: a point, a WPILib translation or a pair."""
    if hasattr(offset, "x_m"):
        return offset.x_m, offset.y_m
    xy = xy_of(offset)
    return xy if xy is not None else (offset[0], offset[1])


def swerve_radius_m(module_offsets: Optional[Sequence[Tuple[float, float]]],
                    robot_radius_m: float) -> float:
    """the largest module offset, or ``robot_radius_m`` without offsets."""
    return query({"op": "radius", "kind": "swerve", "moduleOffsets": module_offsets,
                  "robotRadius": robot_radius_m})


def mecanum_radius_m(stated_m: Optional[float], vertices: Sequence[Tuple[float, float]],
                     robot_radius_m: float) -> float:
    """the stated mecanum turn radius, else the largest ``|x| + |y|`` over the
    outline's vertices, else ``sqrt(2)`` times the robot radius: the core's
    mecanum turn radius."""
    return query({"op": "radius", "kind": "mecanum", "vertices": vertices,
                  "mecanumTurnRadius": stated_m, "robotRadius": robot_radius_m})
