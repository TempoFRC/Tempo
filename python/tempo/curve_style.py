from __future__ import annotations
from enum import Enum


class CurveStyle(Enum):
    """how a segment's path is shaped between its route nodes, set per segment
    with ``Composer.curve(...)`` (sticky, like the follower).

    - ``SMOOTH``: Catmull-Rom curve through the route (the default).
    - ``STRAIGHT``: straight chord lines through the route nodes (a polyline).

    Spline style only; obstacle routing is unchanged.
    """

    SMOOTH = 0
    STRAIGHT = 1

    @property
    def code(self) -> int:
        """Native curve-mode code: 0 = Smooth, 1 = Straight.

        :returns: 0 for ``SMOOTH``, 1 for ``STRAIGHT``
        """
        return self.value
