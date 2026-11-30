"""how a warmed auto's pre-planning stands while the robot is disabled, the
twin of Java's ``WarmProgress``."""

from __future__ import annotations

from typing import NamedTuple


class WarmProgress(NamedTuple):
    """how a warmed auto's pre-planning stands while the robot is disabled.

    A warm-up plans a route's first leg, where the route starts at its
    authored start, and every later leg whose start the route fixes: a leg
    that starts where the leg before it ends, with that end's authored heading
    and the speed the route carries through the junction. An auto the robot
    then drives as authored plans none of those legs once it runs. Legs whose
    start is known only as the auto runs, such as the first leg after a
    connecting drive or a leg after one that turns with a live aim, still plan
    as they start.

    ``plans_landed`` counts the plans the warm-up asked for that have
    finished, including any that found no route; ``plans_asked`` the plans it
    asked for; ``ready`` whether pre-planning has finished: every runtime is
    built, every plan it asks for has been asked for, and each has landed.
    """
    plans_landed: int
    plans_asked: int
    ready: bool

    def _plus(self, other: "WarmProgress") -> "WarmProgress":
        """this and ``other`` together, ready when both are."""
        return WarmProgress(self.plans_landed + other.plans_landed,
                            self.plans_asked + other.plans_asked,
                            self.ready and other.ready)


# a command whose warm-up has not run, or is still building its runtimes.
NOT_WARMED = WarmProgress(0, 0, False)
