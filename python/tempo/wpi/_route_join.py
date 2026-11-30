"""the test a route after an auto's first runs as it starts: whether the robot
must drive to the route's start before the route runs. The robot counts as at
the start when it is inside the arrival tolerance of the route that just
ended, the tolerance that route itself accepted as arriving; with no route
before the join, the configured default arrival tolerance. After a route that
ended moving into this one, the robot also counts as at the start while it
passes through it within that route's moving handover distance. The Java and
C++ bindings run the same test."""

from __future__ import annotations

import math

# a gap measured at the tolerance itself still meets.
_SLACK = 1e-12


def compares_heading(previous_end_static: bool, next_start_free: bool) -> bool:
    """whether the join compares headings at all: whenever the next route's
    first waypoint names a heading, unless the robot last drove a route that
    ends on a dynamic heading (``previous_end_static`` False). A route whose
    first waypoint names no heading starts from the heading the robot has, so
    it is joined by position alone. ``tests/fixtures/sequencing/routeJoins.json``
    holds the cases all three bindings read."""
    return previous_end_static and not next_start_free


def needs_connector(live, start, compare_heading: bool, differential: bool,
                    translation_tolerance_m: float, heading_tolerance_rad: float,
                    flow=None) -> bool:
    """True when ``live`` misses ``start`` by more than
    ``translation_tolerance_m``, or, with ``compare_heading`` on a holonomic
    drive, by more than ``heading_tolerance_rad`` of heading. A
    ``differential`` drive's connecting drive ends on arriving in position,
    with its heading along its path, so it cannot correct a heading alone and
    the heading is not compared. Both poses are in the route's runtime frame. A
    pose with any component not finite never needs one: there is nothing to
    plan from.

    ``flow`` is how the route before the join flowed into this one, a
    sequence whose first two values are the field-frame velocity it left the
    robot with and whose fourth is its last leg's moving handover distance;
    None where it ended at rest. Such a robot passes through the start while
    it stands within that distance of it along its travel and across it: the
    parts of its offset beyond that distance, along and across, are compared
    with the translation tolerance as one distance. A travel at rest or not
    finite compares as no flow. The core makes the same test (its
    ``route_join``) as the route before chooses whether to end moving."""
    if not (_finite(live) and _finite(start)):
        return False
    dx = live.x_m - start.x_m
    dy = live.y_m - start.y_m
    distance = math.hypot(dx, dy)
    if flow is not None:
        vx, vy, reach = flow[0], flow[1], flow[3]
        speed = math.hypot(vx, vy)
        if math.isfinite(speed) and speed > 0.0 and math.isfinite(reach):
            along = (dx * vx + dy * vy) / speed
            across = (dy * vx - dx * vy) / speed
            excused = max(reach, 0.0)
            distance = math.hypot(max(abs(along) - excused, 0.0),
                                  max(abs(across) - excused, 0.0))
    if distance > translation_tolerance_m + _SLACK:
        return True
    if not compare_heading or differential:
        return False
    error = live.heading_rad - start.heading_rad
    return abs(math.atan2(math.sin(error), math.cos(error))) > heading_tolerance_rad + _SLACK


def _finite(pose) -> bool:
    return (math.isfinite(pose.x_m) and math.isfinite(pose.y_m)
            and math.isfinite(pose.heading_rad))
