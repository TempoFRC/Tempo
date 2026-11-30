"""
Condition: a moment along a route, or a state the robot is in. One type serves
every place a route waits on something: firing a command mid-leg with
:meth:`tempo.composer.Composer.run` (``.run(Condition.progress(0.75), deploy)``),
running one while a state holds with :meth:`tempo.composer.Composer.run_while`,
and starting an aim target inside a leg
(``.aim_target(Condition.entered("shootingZone"), HUB)``).

not every leaf makes sense in every place, and each side says so at authoring
time. ``run`` fires on :meth:`Condition.progress`, :meth:`Condition.remaining`,
:meth:`Condition.match_time`, the field events (:meth:`Condition.passed`,
:meth:`Condition.entered`, :meth:`Condition.exited`, :meth:`Condition.inside`),
:meth:`Condition.near`, :meth:`Condition.when` and their combinations.
``run_while`` takes the states: ``inside``, ``near``, ``match_time``, ``when``
and their combinations. An aim target starts on the field events, ``near``,
:meth:`Condition.when`, :meth:`Condition.always` and the combinations;
``aim_target(fraction, point)`` covers the distance-along-the-leg case there.

:meth:`Condition.and_`, :meth:`Condition.or_` and :meth:`Condition.not_` (or
``&``, ``|`` and ``~``) combine states, the conditions that hold or not at any
moment: ``Condition.near(HUB, 2.0).and_(Condition.inside("allianceZone"))``. The core
tests a near and a combination every loop against the robot's pose, the auto
clock and the ``when`` answers the robot code gives it that loop.
Progress, remaining, passed, entered and exited are moments on one leg and are
refused in a combination.

field-event leaves name a pack element or zone rather than carrying geometry, so
the route serializer can lower them for the core and the authoring checks can
reject an id the active game pack does not declare.

immutable value type. The accessors below are package-internal, read by the
route serializer, the native auto runtime and :class:`~tempo.aim_evaluator.AimEvaluator`.
"""

from __future__ import annotations

import math
from enum import Enum, auto
from typing import Any, Callable, Optional, Tuple, Union


class Kind(Enum):
    """what a :class:`Condition` tests: one leaf factory, a combination, or a
    run's watch as its leg carries it."""

    ALWAYS = auto()
    PASSED = auto()
    ENTERED = auto()
    EXITED = auto()
    INSIDE = auto()
    PREDICATE = auto()
    PROGRESS = auto()
    MATCH_TIME = auto()
    REMAINING = auto()
    NEAR = auto()
    AND = auto()
    OR = auto()
    NOT = auto()
    # a run_while's state as its leg carries it: the core starts the command
    # each time the state comes to hold and ends it each time it stops, until
    # the route ends.
    WHILE = auto()
    # a Setlist run's own state trigger as its first leg carries it: the core
    # fires it once, the first time the state holds while the route drives.
    ROUTE = auto()


# tests/fixtures/api/commandWorkflow.json, messages.notAState
NOT_A_STATE = ("[Tempo] and, or and not combine conditions that hold or not at any"
               " moment: near, inside, matchTime, when and their combinations; got"
               " {kind} condition")
# tests/fixtures/api/commandWorkflow.json, messages.runWhileState
RUN_WHILE_STATE = ("[Tempo] runWhile needs a condition that holds or not at any moment:"
                   " near, inside, matchTime, when or a combination of them; got {kind}"
                   " condition")
# tests/fixtures/api/commandWorkflow.json, messages.nearDistance
NEAR_DISTANCE = "[Tempo] a near distance must be finite and positive; got {value}"

_STATE_KINDS = frozenset({Kind.INSIDE, Kind.PREDICATE, Kind.MATCH_TIME, Kind.NEAR,
                          Kind.AND, Kind.OR, Kind.NOT})
_NEEDS_TREE = frozenset({Kind.NEAR, Kind.AND, Kind.OR, Kind.NOT})


# Kinds an aim target can start on. Progress, remaining distance and match
# time fire commands only; an aim target takes a fraction of the leg instead.
_ARMS_ROTATION = frozenset(
    {Kind.ALWAYS, Kind.PREDICATE, Kind.PASSED, Kind.ENTERED, Kind.EXITED,
     Kind.INSIDE, Kind.NEAR, Kind.AND, Kind.OR, Kind.NOT}
)

_EVENT_KINDS = frozenset({Kind.PASSED, Kind.ENTERED, Kind.EXITED, Kind.INSIDE})

# the subset that resolves against ``[[regions]]`` and nothing else.
_ZONE_KINDS = frozenset({Kind.ENTERED, Kind.EXITED, Kind.INSIDE})


def _identifier(value: Union[str, Enum], label: str) -> str:
    """a name from either a plain string or an enum constant (typed ids)."""
    if value is None:
        raise ValueError(f"{label} must not be None")
    if isinstance(value, Enum):
        return value.name
    return str(value)


class Condition:
    """build one via the factories below; never construct directly."""

    __slots__ = ("_kind", "_name", "_value", "_predicate", "_point", "_parts", "_resume",
                 "_resume_held")

    def __init__(
        self,
        kind: Kind,
        name: Optional[str] = None,
        value: float = 0.0,
        predicate: Optional[Callable[[], bool]] = None,
        point: Optional[Tuple[float, float]] = None,
        parts: Tuple["Condition", ...] = (),
    ) -> None:
        """a condition of ``kind``; robot code builds one with the factories.

        :param kind: what the condition tests
        :param name: the pack element or zone id, for the field-event kinds
        :param value: the progress fraction, match time in seconds or remaining
            distance in meters
        :param predicate: the robot-code check, for ``PREDICATE``
        :param point: the near center ``(x, y)`` in meters, in the route's
            authored frame
        :param parts: the parts of a combination or a watch
        """
        self._kind = kind
        self._name = name
        self._value = value
        self._predicate = predicate
        self._point = point
        self._parts = parts
        # WHILE: continues the watch of a run's connecting drive.
        self._resume = False
        # WHILE resumed: whether the connecting drive's watch held as it
        # handed over.
        self._resume_held: Optional[Callable[[], bool]] = None

    # leaf factories

    @staticmethod
    def progress(fraction: float) -> "Condition":
        """True once the robot has covered ``fraction`` of the distance along
        the current leg's planned path: 0 leaving the previous waypoint, 1
        arriving. The robot's place is its foot point on the active plan. A
        replan back onto the planned path keeps reading along that path, the
        stretch its connector skips read while the robot drives the connector;
        a replan to a new path reads against the new plan, keeping the distance
        already covered. A command it fired is not fired again. Rotation
        targets, aims and the editor's markers place fractions the same way.

        :param fraction: fraction of distance along the leg's planned path, 0 to 1

        :returns: a progress condition
        :raises ValueError: if ``fraction`` is outside 0 to 1 or not finite
        """
        import math
        fraction = float(fraction)
        if not math.isfinite(fraction) or not 0.0 <= fraction <= 1.0:
            raise ValueError(f"progress must be a fraction in [0, 1]; got {fraction}")
        return Condition(Kind.PROGRESS, value=fraction)

    @staticmethod
    def match_time(seconds: float) -> "Condition":
        """True once ``seconds`` have passed on the auto's clock. A Setlist's
        clock starts on the auto's first loop and every route in it, nested
        Setlists included, counts from that moment; a route run on its own
        counts from its own first loop. Whole-auto, not per-leg, useful for
        spinning up a shooter or committing to a fallback with the clock
        running out. A moment that passed before its route started fires on
        that route's first tick.

        :param seconds: time on the auto's clock, in seconds; must not be negative

        :returns: a match-time condition
        :raises ValueError: if ``seconds`` is negative or not finite
        """
        import math
        seconds = float(seconds)
        if not math.isfinite(seconds) or seconds < 0.0:
            raise ValueError(f"match time must be finite and non-negative; got {seconds}")
        return Condition(Kind.MATCH_TIME, value=seconds)

    @staticmethod
    def remaining(meters: float) -> "Condition":
        """True once the robot is within ``meters`` of the current leg's
        target. Distance is the travel left along the planned path, never less
        than the straight line, so a route that detours around an obstacle does
        not fire while the target is close across it but far to drive. The plan
        is re-read every tick, so a replan moves the moment with the path. A
        leg that starts within the distance fires on its first tick.

        :param meters: travel left along the planned path to the leg's target,
            in meters; must be positive

        :returns: a remaining condition
        :raises ValueError: if ``meters`` is not finite and positive
        """
        import math
        meters = float(meters)
        if not math.isfinite(meters) or meters <= 0.0:
            raise ValueError(
                f"remaining distance must be finite and positive; got {meters}")
        return Condition(Kind.REMAINING, value=meters)

    @staticmethod
    def passed(marker_name: Union[str, Enum]) -> "Condition":
        """True once the robot passes a named pack element: an obstacle,
        terrain, region or avoid zone. The element's bounding-box center is
        projected onto the leg's straight line, from where the leg started to
        its target, and the condition holds once the robot's own projection
        reaches it or the leg arrives, whichever comes first. An element that
        projects behind the leg's start holds on the leg's first tick; one at
        or past the leg's end holds only from the arrival.

        A robot that arrives within tolerance stops short of its target, so
        the arrival is what reaches an element in the last stretch of the leg
        or past its end. A :meth:`~tempo.composer.Composer.run` trigger
        fires once, in declaration order with the triggers that fire with it,
        and before the leg's ``run_after`` commands. Building the route's
        runtime prints a ``[Tempo]`` line for each trigger the arrival may
        fire. An aim target started on an element arms when a trigger on the
        same element fires.

        A standalone :class:`~tempo.replanner.Replanner` sees no arrival.
        There an aim on an element at or past the end, or closer to it than
        the config's default translation tolerance, arms once the robot's
        projection comes within that tolerance of the end.

        :param marker_name: id of an obstacle, terrain, region or avoid zone in
            the loaded pack, as a string or a pack enum constant

        :returns: a passed condition
        """
        return Condition(Kind.PASSED, name=_identifier(marker_name, "marker_name"))

    @staticmethod
    def entered(zone_name: Union[str, Enum]) -> "Condition":
        """Fire on the tick the robot enters a named zone. A leg that begins
        inside the zone crosses no boundary and does not fire;
        :meth:`inside` is the state test that holds from tick zero.

        :param zone_name: id of a ``[[regions]]`` entry in the loaded pack, as a
            string or a pack enum constant

        :returns: an entered condition
        """
        return Condition(Kind.ENTERED, name=_identifier(zone_name, "zone_name"))

    @staticmethod
    def exited(zone_name: Union[str, Enum]) -> "Condition":
        """Fire on the tick the robot leaves a named zone. The mirror of
        :meth:`entered`: a leg that begins outside the zone and never enters it
        never fires this.

        :param zone_name: id of a ``[[regions]]`` entry in the loaded pack, as a
            string or a pack enum constant

        :returns: an exited condition
        """
        return Condition(Kind.EXITED, name=_identifier(zone_name, "zone_name"))

    @staticmethod
    def inside(zone_name: Union[str, Enum]) -> "Condition":
        """True on every tick the robot is inside a named zone, including
        the first one: the state test next to :meth:`entered`'s crossing
        test. An aim target on it steers only while the robot is inside.

        :param zone_name: id of a ``[[regions]]`` entry in the loaded pack, as a
            string or a pack enum constant

        :returns: an inside condition
        """
        return Condition(Kind.INSIDE, name=_identifier(zone_name, "zone_name"))

    @staticmethod
    def when(predicate: Callable[[], bool]) -> "Condition":
        """True while an arbitrary host-side predicate is true. The runtime
        polls it each tick and hands the core its answer. An aim target on it
        steers only while the predicate is true.

        :param predicate: zero-argument callable returning a bool, read every
            control tick

        :returns: a when condition
        :raises ValueError: if ``predicate`` is None or not callable
        """
        if predicate is None:
            raise ValueError("[Tempo] a when condition needs a predicate; got none")
        if not callable(predicate):
            raise ValueError(
                f"[Tempo] a when condition's predicate must be callable; got"
                f" {type(predicate).__name__}")
        return Condition(Kind.PREDICATE, predicate=predicate)

    @staticmethod
    def always() -> "Condition":
        """Unconditionally true: an aim target started from the first tick of
        its leg.

        :returns: an always condition
        """
        return Condition(Kind.ALWAYS)

    @staticmethod
    def near(point: Any, distance: Any) -> "Condition":
        """True while the robot's center is within ``distance`` meters (a
        ``wpimath.units`` distance is meters) of ``point`` (a ``Translation2d``, a ``Pose2d``
        or an ``(x, y)`` pair), a straight line on the field. The point is
        written as the route is authored and is mirrored with the route when
        the route runs for the other alliance, as waypoints are.

        Once held, it stops holding beyond ``distance`` plus 5 cm or 5 percent
        of ``distance``, whichever is more.

        :param point: field position in the route's authored frame: a
            ``Translation2d``, a ``Pose2d`` (its rotation is ignored) or an
            ``(x, y)`` pair in meters
        :param distance: straight-line radius around ``point``, in meters; must
            be positive

        :returns: a near condition
        :raises ValueError: if ``point`` is missing or not finite, or
            ``distance`` is not finite and positive
        :raises TypeError: if ``distance`` is not a number
        """
        import math
        from ._geometry import as_point
        if point is None:
            raise ValueError("[Tempo] a near condition needs a point; got none")
        translation = getattr(point, "translation", None)
        if callable(translation):
            point = translation()
        at = as_point(point)
        if not math.isfinite(at.x_m) or not math.isfinite(at.y_m):
            raise ValueError(f"[Tempo] a near point must be finite; got ({at.x_m}, {at.y_m})")
        meters = _meters(distance)
        if not math.isfinite(meters) or meters <= 0.0:
            raise ValueError(NEAR_DISTANCE.format(value=meters))
        return Condition(Kind.NEAR, value=meters, point=(at.x_m, at.y_m))

    # combinations

    def and_(self, other: Any) -> "Condition":
        """True while this condition and ``other`` (a Condition, or a callable
        returning a bool) both hold.

        :param other: a state (near, inside, match_time, when or a combination
            of them), or a zero-argument callable returning a bool, read every
            control tick as :meth:`when`

        :returns: a new combined condition
        :raises ValueError: if either side is a moment on one leg
        """
        return Condition._combined(Kind.AND, (self, _as_condition(other)))

    def or_(self, other: Any) -> "Condition":
        """True while this condition or ``other`` holds.

        :param other: a state (near, inside, match_time, when or a combination
            of them), or a zero-argument callable returning a bool, read every
            control tick as :meth:`when`

        :returns: a new combined condition
        :raises ValueError: if either side is a moment on one leg
        """
        return Condition._combined(Kind.OR, (self, _as_condition(other)))

    def not_(self) -> "Condition":
        """True while this condition does not hold.

        :returns: a new negated condition
        :raises ValueError: if this condition is a moment on one leg
        """
        return Condition._combined(Kind.NOT, (self,))

    def __and__(self, other: Any) -> "Condition":
        return self.and_(other)

    def __or__(self, other: Any) -> "Condition":
        return self.or_(other)

    def __invert__(self) -> "Condition":
        return self.not_()

    def __bool__(self) -> bool:
        raise TypeError("[Tempo] a Condition is tested by the route, not by Python's and,"
                        " or and not; combine conditions with & | ~, or with .and_(),"
                        " .or_() and .not_()")

    @staticmethod
    def _combined(kind: Kind, given: Tuple["Condition", ...]) -> "Condition":
        # a chain of one combination stays one node of many parts.
        parts: Tuple["Condition", ...] = ()
        for part in given:
            if kind is not Kind.NOT and isinstance(part, Condition) and part._kind is kind:
                parts += part._parts
            else:
                parts += (part,)
        for part in parts:
            if not part.is_state:
                raise ValueError(NOT_A_STATE.format(kind=article(part.kind_name)))
        return Condition(kind, parts=parts)

    @staticmethod
    def _route_wide(state: "Condition") -> "Condition":
        """``state`` as a Setlist run's own once-trigger, carried by its first leg."""
        return Condition(Kind.ROUTE, parts=(state,))

    @staticmethod
    def _while_holds(state: "Condition") -> "Condition":
        """``state`` as a run_while's leg carries it."""
        if state is None:
            raise ValueError("[Tempo] a run's condition is required here; got none")
        if not isinstance(state, Condition):
            raise TypeError("[Tempo] run_while takes a Condition first; got "
                            + type(state).__name__)
        if not state.is_state:
            raise ValueError(RUN_WHILE_STATE.format(kind=article(state.kind_name)))
        return Condition(Kind.WHILE, parts=(state,))

    @staticmethod
    def _resumed_while(state: "Condition", held: Callable[[], bool]) -> "Condition":
        """``state`` as a Setlist run's run_while on its route's first leg,
        continuing the watch its connecting drive kept: the core's first test
        reports a state that does not hold, so a command the connecting drive
        left running ends. ``held`` answers whether the connecting drive's
        watch held as it handed over; the core starts the tree's near latches
        there."""
        watched = Condition._while_holds(state)
        watched._resume = True
        watched._resume_held = held
        return watched

    def resume_slot(self, slots: list) -> int:
        """the slot of a resumed run_while's held check, numbering it after
        the tree's checks when ``slots`` has not met it. Java's
        ``Condition.resumeSlot`` numbers it alike.

        :param slots: the route's when checks numbered so far; extended in place

        :returns: the slot index of the held check
        """
        for slot, known in enumerate(slots):
            if known is self._resume_held:
                return slot
        slots.append(self._resume_held)
        return len(slots) - 1

    @property
    def resumes(self) -> bool:
        """whether this run_while continues the watch of its run's connecting
        drive."""
        return self._resume

    @property
    def watched(self) -> "Condition":
        """the state a run_while watches."""
        return self._parts[0] if self._kind is Kind.WHILE else self

    # package-internal accessors

    @property
    def kind(self) -> Kind:
        """what this condition tests."""
        return self._kind

    @property
    def event_name(self) -> Optional[str]:
        """Marker/zone name; only meaningful for the field-event leaves."""
        return self._name if self._kind in _EVENT_KINDS else None

    @property
    def value(self) -> float:
        """the one number this condition carries: the fraction of the leg's
        distance along the path for ``PROGRESS``, seconds since the routine started for ``MATCH_TIME``,
        meters to the target for ``REMAINING``. Zero for every other kind."""
        return self._value

    @property
    def predicate(self) -> Optional[Callable[[], bool]]:
        """the host-side predicate, only meaningful when :attr:`kind` is ``PREDICATE``."""
        return self._predicate

    @property
    def kind_name(self) -> str:
        """the kind's name as the factory spells it in Java: ``matchTime``, ``near``."""
        words = self._kind.name.lower().split("_")
        return words[0] + "".join(word.capitalize() for word in words[1:])

    @property
    def is_state(self) -> bool:
        """whether this condition holds or not at any moment: inside, near,
        match_time, when, and their combinations."""
        return self._kind in _STATE_KINDS

    @property
    def needs_tree(self) -> bool:
        """whether this condition reaches the core only as a tree: a near,
        which has no leaf kind of its own on the wire, and the and, or and not
        combinations."""
        return self._kind in _NEEDS_TREE

    @property
    def is_tree(self) -> bool:
        """whether the core tests this condition as a tree: a near, a
        combination, a run_while or a Setlist run's own state."""
        return self._kind in _NEEDS_TREE or self._kind in (Kind.WHILE, Kind.ROUTE)

    @property
    def is_while(self) -> bool:
        """whether this is a run_while's watch as its leg carries it."""
        return self._kind is Kind.WHILE

    @property
    def route_wide_tree(self) -> bool:
        """whether the core keeps this tree armed to the end of the route."""
        return self._kind in (Kind.WHILE, Kind.ROUTE)

    @property
    def wire_kind(self) -> str:
        """the condition kind the core reads: a tree goes down as ``TREE``."""
        return "TREE" if self.is_tree else self._kind.name

    def tree(self, slots: list) -> dict:
        """the tree the core tests, in the route JSON's form. Each distinct
        when check takes one slot, the next one the first time ``slots`` meets
        it, so the robot code answers it in bit ``63 - slot`` of the tick's
        when bits. Java's ``Condition.tree`` writes the same form.

        :param slots: the route's when checks numbered so far; extended in place

        :returns: the tree as a JSON-ready dict
        :raises RuntimeError: if this condition is a moment, not a state
        """
        kind = self._kind
        if kind is Kind.NEAR:
            return {"near": [self._point[0], self._point[1]], "distanceM": self._value}
        if kind is Kind.INSIDE:
            return {"inside": self._name}
        if kind is Kind.MATCH_TIME:
            return {"matchTime": self._value}
        if kind is Kind.PREDICATE:
            # one check object read in several places answers in one slot.
            for slot, known in enumerate(slots):
                if known is self._predicate:
                    return {"when": slot}
            slots.append(self._predicate)
            return {"when": len(slots) - 1}
        if kind in (Kind.AND, Kind.OR):
            return {("and" if kind is Kind.AND else "or"):
                    [part.tree(slots) for part in self._parts]}
        if kind is Kind.NOT:
            return {"not": self._parts[0].tree(slots)}
        if kind in (Kind.WHILE, Kind.ROUTE):
            return self._parts[0].tree(slots)
        raise RuntimeError(f"[Tempo] {self.kind_name} is not a state the core tests every loop")

    def leaves(self) -> Tuple["Condition", ...]:
        """this condition's leaves: itself, or the leaves of its parts."""
        if not self._parts:
            return (self,)
        return tuple(leaf for part in self._parts for leaf in part.leaves())

    @property
    def refused_kind(self) -> str:
        """the kind a refusal names: the first near or inside in a combination,
        which ties it to a route, else this condition's own kind."""
        for leaf in self.leaves():
            if leaf._kind in (Kind.NEAR, Kind.INSIDE):
                return leaf._kind.name
        return self._kind.name

    @property
    def arms_rotation(self) -> bool:
        """True for the leaves :class:`~tempo.aim_evaluator.AimEvaluator` can arm
        on. ``.aim_target(...)`` rejects the rest at authoring time."""
        return self._kind in _ARMS_ROTATION


def article(kind_name: str) -> str:
    """"a progress", "an entered": a kind as the messages name it.

    :param kind_name: the kind's name as the Java factory spells it

    :returns: the name with its article
    """
    return ("an " if kind_name[:1].lower() in "aeiou" else "a ") + kind_name


def _meters(distance: Any) -> float:
    """a distance as meters: a number. A ``wpimath.units`` distance is a float
    in meters already."""
    if distance is None or isinstance(distance, bool) or not isinstance(distance, (int, float)):
        raise TypeError("[Tempo] a near distance is meters; got " + type(distance).__name__)
    return float(distance)


def _as_condition(other: Any) -> Condition:
    """``other`` for a combination: a Condition, or a callable as a when."""
    if isinstance(other, Condition):
        return other
    if other is None:
        raise ValueError("[Tempo] a combination needs a condition; got none")
    if callable(other):
        return Condition.when(other)
    raise TypeError("[Tempo] a combination takes a Condition or a callable; got "
                    + type(other).__name__)
