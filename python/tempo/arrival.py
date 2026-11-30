"""Speed and wait behavior at a leg's target."""

from __future__ import annotations

from .junction import Junction


class Arrival:
    """Speed and wait behavior at a leg's target: ``.arrival(Arrival.STOP)``.
    sticky: applies to the leg it follows and every leg after, until changed.
    Composer defaults to ``THROUGH``: the full carry-speed cap of the
    lower adjacent maximum velocity, subject to geometry and trajectory limits.

    ::

        .arrival(Arrival.THROUGH)      # default: full carry-speed cap
        .arrival(Arrival.through(0.9)) # through, carrying 90%
        .arrival(Arrival.STOP)         # come to a full stop
        .arrival(Arrival.pause(1.0))   # stop and hold 1 s before the next leg
    """

    THROUGH: "Arrival"
    STOP: "Arrival"

    def __init__(self, junction) -> None:
        """an arrival from a raw junction; robot code uses ``THROUGH``, ``STOP``,
        :meth:`through` or :meth:`pause`.

        :param junction: the junction it applies
        """
        self._junction = junction

    @staticmethod
    def through(fraction: float) -> "Arrival":
        """Drive through the target carrying ``fraction`` of the speed.

        :param fraction: the share of the carry-speed cap to carry through the target,
            in (0, 1]

        :returns: an Arrival that drives through the target
        """
        return Arrival(Junction.smooth(fraction))

    @staticmethod
    def pause(duration_s: float) -> "Arrival":
        """stop at the target and hold for ``duration_s`` before the next leg starts.

        :param duration_s: how long to hold at the target, in seconds; non-negative

        :returns: an Arrival that stops and holds
        """
        if duration_s is None:
            raise ValueError("duration must not be None")
        return Arrival(Junction.wait(float(duration_s)))


# THROUGH carries full velocity into the next leg, subject to cornering limits.
Arrival.THROUGH = Arrival(Junction.smooth(1.0))
Arrival.STOP = Arrival(Junction.STOP)
