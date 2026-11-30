"""The console line a route prints as it freezes when a leg asks for more than
the robot's ``Speed.FULL``: a velocity, acceleration or centripetal
acceleration limit the drivetrain cannot deliver, which the core lowers to
``Speed.FULL``'s.

``tests/fixtures/api/limitsAboveFull.json`` holds the wording and its cases for
Java, Python and C++. Mirrors Java ``com.tempo.internal.LimitsCheck``.
"""

from __future__ import annotations

from typing import Optional, Sequence

from ._authoring import query


def line(route_name: Optional[str], full: Sequence[float],
         legs: Sequence[Sequence[float]]) -> Optional[str]:
    """the line for a route named ``route_name`` (None when unnamed) whose legs
    have the (velocity, acceleration, centripetal) limits ``legs``, against
    ``full``; None when no leg exceeds it."""
    return query({"op": "limits", "route": route_name, "full": full, "legs": legs})
