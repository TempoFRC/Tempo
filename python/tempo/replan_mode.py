from __future__ import annotations
from enum import Enum


class ReplanMode(Enum):
    """where a mid-leg replan heads after the robot is pushed off its leg's
    path (off the path, behind schedule, or relocalized); set with
    ``ReplanSettings.with_mode(...)`` or ``ReplanningConfigs.mode(...)``.

    - ``REJOIN_PATH``: back onto the planned path at the nearest point ahead
      of where the robot fell behind, then along it with its headings, so a
      path shaped on purpose (a sweep over game pieces) is still driven. When
      no clear way back exists, the robot drives a new path to the leg's end
      and Tempo logs the ``rejoin`` warning. The default.
    - ``NEW_PATH``: a new path from where the robot is to the leg's end, which
      drops any stretch of the planned path not yet driven.

    Replans for a crossing, and the plan that replaces a long leg's opening,
    plan a fresh path in either mode.
    """

    #: back onto the planned path ahead, then along it; a new path to the leg's end when no
    #: clear way back exists. The default.
    REJOIN_PATH = 0
    #: a new path from where the robot is to the leg's end.
    NEW_PATH = 1

    @property
    def code(self) -> int:
        """Native code in ``CReplanSettings.mode``: 0 = rejoin, 1 = new path."""
        return self.value
