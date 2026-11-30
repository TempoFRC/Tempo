"""
what Tempo logs, and where it goes. Nothing is logged until a team asks: each
item goes to a consumer the team gives it, and an item with no consumer costs
nothing, since Tempo neither computes it nor hands it across from the core.

::

    from tempo.logging import TempoLogging

    TempoLogging.pose(lambda p: Logger.recordOutput("Tempo/Pose", p)) \\
        .path(lambda path: Logger.recordOutput("Tempo/Path", path)) \\
        .warnings(lambda w: alert.setText(w.message)) \\
        .apply()

:meth:`TempoLogging.everything` wires every item to one ``(key, value)``
callable under a prefix, with the keys the key table documents;
:meth:`TempoLogging.except_` leaves items out, and consumers added on top run
beside the sink::

    TempoLogging.everything("Tempo", sink).except_(TempoLogging.TIMING).apply()

the sink's values are a WPILib ``Pose2d``, a list of them, a float, a str or a
bool. Per-item consumers get WPILib types (``Pose2d``, a list of ``Pose2d``,
``Transform2d``, ``ChassisSpeeds``) or the records below, on the robot loop,
except ``calibration``, which arrives on the calibration's worker thread.
Per-loop items (``pose``, ``planned_pose``, ``target``, ``error``,
``speeds``, ``planned_speeds``, ``timing``) arrive once each loop a route
runs; ``path`` when the plan changes; ``zones`` when the leg changes;
``state`` when it changes; ``pre_plan`` when the warmed auto's pre-planning
moves; ``calibration`` as each calibration routine ends; the rest as they
happen. :meth:`TempoLogging.apply` takes effect for
routes that start after it; ``connects``, ``pre_plan`` and ``calibration``
belong to no route and use the consumers installed when each event happens.
Mirrors Java ``com.tempo.logging``.
"""

from __future__ import annotations

import enum
from dataclasses import dataclass
from typing import Any, Callable, List, Optional, Sequence, Tuple

__all__ = [
    "TempoLogging",
    "TempoReplan", "TempoConnect", "TempoGiveUp", "TempoCommandEvent",
    "TempoRotationEvent", "TempoArrival", "TempoWarning", "TempoState",
    "TempoZone", "TempoTiming", "TempoPrePlan",
]


@dataclass(frozen=True)
class TempoReplan:
    """a replan one of the route's legs asked for, and how it ended.

    :param leg: the leg, counting from 0
    :param reason: why the leg asked for a new plan
    :param installed: whether the new plan replaced the old one; False when no
        route was found
    :param tracking_error_m: how far the robot was from the planned path when
        the replan was asked for, in meters; NaN for a replan that drift did
        not ask for
    """

    class Reason(str, enum.Enum):
        """why a leg asked for a new plan; the value is the name the
        ``Replans/Reason`` key carries."""
        #: the robot was farther from the planned path than the replan threshold.
        OFF_PATH = "offPath"
        #: the robot was on its path but more than twice the replan threshold
        #: behind schedule.
        BEHIND_SCHEDULE = "behindSchedule"
        #: the pose estimate jumped farther than the robot can move in one loop.
        RELOCALIZED = "relocalized"
        #: the leg started on a partial route made for speed and asked for its
        #: full route.
        FULL_ROUTE = "fullRoute"
        #: the robot reached a point of a terrain crossing while a plan was
        #: being made.
        CROSSING = "crossing"

    leg: int
    reason: "TempoReplan.Reason"
    installed: bool
    tracking_error_m: float


@dataclass(frozen=True)
class TempoConnect:
    """a connecting drive: before a Setlist route after the auto's first, the
    robot stood outside the arrival tolerance of the route's start, so it drove
    there first.

    :param step: the route the drive connects to, counting the auto's routes
        from 0 in the order they run
    :param from_pose: where the robot stood, a WPILib ``Pose2d``
    :param to_pose: the route's start, a WPILib ``Pose2d``
    """
    step: int
    from_pose: Any
    to_pose: Any


@dataclass(frozen=True)
class TempoGiveUp:
    """one of the route's legs gave up.

    :param leg: the leg, counting from 0
    :param cause: why it gave up
    :param pose: where the robot was, a WPILib ``Pose2d``, or None when no
        pose was known
    """

    class Cause(str, enum.Enum):
        """why a leg gave up; the value is the name the ``GiveUps/Cause`` key
        carries."""
        #: the leg's ``give_up_after`` time ran out.
        TIMEOUT = "timeout"
        #: no route to the leg's target exists; the leg was skipped.
        NO_ROUTE = "noRoute"
        #: the leg's plan did not finish within the planning watchdog; the leg
        #: was skipped.
        PLAN_STUCK = "planStuck"
        #: the stall watchdog ended the leg.
        STALLED = "stalled"
        #: a terrain crossing the leg named failed or was not driven.
        CROSSING = "crossing"

    leg: int
    cause: "TempoGiveUp.Cause"
    pose: Any


@dataclass(frozen=True)
class TempoCommandEvent:
    """a command the route started: a ``run_before``, ``run``, ``run_after``
    or ``run_on_failure`` command.

    :param name: the command's name
    :param leg: the leg it started on, counting from 0
    """
    name: str
    leg: int


@dataclass(frozen=True)
class TempoRotationEvent:
    """a rotation rule took over the robot's heading.

    :param leg: the leg, counting from 0
    :param kind: the kind of rule
    :param index: which of the leg's rules of that kind, counting from 0
    :param heading: the ``Rotation2d`` it commanded first, or None where none
        resolved
    """

    class Kind(str, enum.Enum):
        """the kind of rotation rule; the value is the name the
        ``RotationEvents/Kind`` key carries."""
        #: a leg's aim.
        AIM = "aim"

    leg: int
    kind: "TempoRotationEvent.Kind"
    index: int
    heading: Any


@dataclass(frozen=True)
class TempoArrival:
    """one of the route's legs ended, and how close it got.

    :param leg: the leg, counting from 0
    :param reached: whether the robot ended within the leg's translation
        tolerance of its target with every terrain crossing it named driven.
        Heading is not part of it. False for a leg an ``end_when`` condition
        ended short of its target, one handed over into the next leg while
        moving on a course that passes outside it, and one that stopped closing
        on its target and ended within the settle band past its tolerance,
        which the route counts as arrived
    :param translation_error_m: the robot's distance from the leg's target, in
        meters; for a leg handed over while moving, which ends up to a loop's
        travel before or past its target, the least distance its course passes
        the target at
    :param rotation_error_rad: the robot's heading minus the leg's end heading,
        in radians in (-pi, pi]; NaN for a leg with no end heading
    """
    leg: int
    reached: bool
    translation_error_m: float
    rotation_error_rad: float


@dataclass(frozen=True)
class TempoWarning:
    """a warning the route's runtime printed to the console.

    :param code: what kind of warning it is
    :param message: the console line
    """

    class Code(str, enum.Enum):
        """what kind of warning it is; the value is the name the
        ``Warnings/Code`` key carries."""
        #: a leg's accepted narrow-turn exception.
        NARROW_TURN = "narrowTurn"
        #: a leg held at rest for its plan.
        PLAN_WAIT = "planWait"
        #: a leg gave up while it held for its plan.
        LEG_GAVE_UP = "legGaveUp"
        #: a planning worker failed; the auto stops.
        WORKER_FAULT = "workerFault"
        #: the route's junctions were not worked out in time; every leg plans
        #: to a stop.
        JUNCTIONS = "junctions"
        #: a coast toward a stop was slowed to stay clear of an obstacle.
        COAST = "coast"
        #: an ``arrival(through)`` corner carries no speed, or a stopping leg misses its arrival.
        ARRIVAL = "arrival"
        #: the follower holds its path but not its planned speed.
        SPEED_DEFICIT = "speedDeficit"
        #: a terrain crossing was left out of its leg's plan, left the leg
        #: without a route, failed, or was still owed when the leg ended.
        CROSSING_FAILED = "crossingFailed"
        #: the pose getter did not show the route's odometry reset in time.
        POSE_RESET = "poseReset"
        #: a waypoint's bias was shortened or left out to clear an obstacle.
        BIAS = "bias"
        #: a replan found no clear way back onto the planned path ahead and
        #: drove a new path to the target.
        REJOIN = "rejoin"

    code: "TempoWarning.Code"
    message: str


@dataclass(frozen=True)
class TempoState:
    """where the running auto stands.

    :param auto: the name of the auto running
    :param step: which of the auto's routes runs, counting from 0 in the order
        they run
    :param waypoint: which leg of that route runs, counting from 0
    :param phase: what the leg is doing, a ``TempoAuto.Phase``
    """
    auto: str
    step: int
    waypoint: int
    phase: Any


@dataclass(frozen=True)
class TempoZone:
    """a zone the current leg's plan was made around.

    :param kind: what kind of zone it is
    :param name: its name in the game pack, or ``keepIn<i>`` for a leg's
        keep-in region
    :param outline: its corners in order as WPILib ``Translation2d``, in the
        field frame; a circle is drawn with 24
    """

    class Kind(str, enum.Enum):
        """what kind of zone it is; the value is the name the ``Zones/Names``
        key carries."""
        #: permanent field structure.
        OBSTACLE = "obstacle"
        #: a game pack avoid zone the route keeps out of.
        AVOID = "avoid"
        #: an obstacle the route added.
        CUSTOM = "custom"
        #: a region the leg's route stays inside.
        KEEP_IN = "keepIn"
        #: terrain, an obstacle unless the leg crosses it.
        TERRAIN = "terrain"

    kind: "TempoZone.Kind"
    name: str
    outline: Tuple[Any, ...]


@dataclass(frozen=True)
class TempoTiming:
    """what one loop of a route cost.

    :param core_tick_s: the native tick, in seconds
    :param route_tick_s: the route command's whole loop, the native tick
        included, in seconds
    :param plans_queued: planning jobs not yet finished
    :param held_for_plan_s: how long the current leg has held at rest for its
        plan, in seconds
    :param dropped_events: logging events this run dropped because more
        arrived in one loop than the core's queue holds (64)
    """
    core_tick_s: float
    route_tick_s: float
    plans_queued: int
    held_for_plan_s: float
    dropped_events: int


@dataclass(frozen=True)
class TempoPrePlan:
    """how the pre-planning of the auto warmed while disabled stands.

    :param auto: the name of the auto
    :param ready: whether pre-planning has finished
    :param plans_ready: the plans that have finished, including any that found
        no route
    :param plans_total: the plans the warm-up asked for
    """
    auto: str
    ready: bool
    plans_ready: int
    plans_total: int


# the names State/Phase carries, by TempoAuto.Phase value.
_PHASE_TEXT = {
    "NOT_STARTED": "notStarted", "PRE_BLOCKING": "preBlocking", "DRIVING": "driving",
    "POST_BLOCKING": "postBlocking", "WAITING": "waiting", "DONE": "done",
    "CANCELLED": "cancelled", "HANDED_OFF": "handedOff",
}


def _phase_text(phase: Any) -> str:
    return _PHASE_TEXT[phase.value]


class _Item(enum.IntEnum):
    """one thing Tempo can log; the value is its bit in the core's mask."""
    POSE = 0
    PLANNED_POSE = 1
    PATH = 2
    TARGET = 3
    ERROR = 4
    SPEEDS = 5
    PLANNED_SPEEDS = 6
    REPLANS = 7
    CONNECTS = 8
    GIVE_UPS = 9
    COMMANDS = 10
    ROTATION_EVENTS = 11
    ARRIVALS = 12
    WARNINGS = 13
    STATE = 14
    ZONES = 15
    TIMING = 16
    PRE_PLAN = 17
    CALIBRATION = 18


_ITEMS = len(_Item)


class _LogWiring:
    """the installed consumers, one slot per item in bit order, and the mask
    the core takes. A route reads the installed wiring once as each run starts,
    so what it calls on the loop never changes during a run."""

    __slots__ = ("consumers", "mask")

    def __init__(self, consumers: Sequence[Optional[Callable[[Any], None]]]) -> None:
        self.consumers = tuple(consumers)
        mask = 0
        for i, consumer in enumerate(self.consumers):
            if consumer is not None:
                mask |= 1 << i
        self.mask = mask

    def consumer(self, item: int) -> Optional[Callable[[Any], None]]:
        return self.consumers[item]


_NONE = _LogWiring([None] * _ITEMS)
_active: _LogWiring = _NONE


def _active_wiring() -> _LogWiring:
    """the wiring installed now."""
    return _active


def _install(wiring: _LogWiring) -> None:
    global _active
    _active = wiring
    if wiring.mask:
        # the geometry the route log hands poses over with, imported here
        # rather than on the loop that logs a route's first path: importing
        # wpiutil's struct module takes milliseconds on a roboRIO
        from . import _geometry
        _geometry.wpimath()
        _geometry._unpack_array()


def _both(first: Callable[[Any], None], second: Callable[[Any], None]) -> Callable[[Any], None]:
    def call(value: Any) -> None:
        first(value)
        second(value)
    return call


class _ItemMethod:
    """an item method that works on the class, starting a new set of
    consumers, and on an instance, adding to it."""

    def __init__(self, item: _Item, doc: str) -> None:
        self._item = item
        self.__doc__ = doc

    def __set_name__(self, owner: Any, name: str) -> None:
        self._name = name

    def __get__(self, instance: Any, owner: Any) -> Callable[[Callable[[Any], None]], "TempoLogging"]:
        item = self._item

        def add(consumer: Callable[[Any], None]) -> "TempoLogging":
            target = instance if instance is not None else owner()
            return target._add(item, consumer)

        add.__name__ = self._name
        add.__doc__ = self.__doc__
        return add


class _ChainStart:
    """a class method that starts a set of consumers and is refused on one
    already begun, where the new set would drop the consumers before it."""

    def __init__(self, method: Callable[..., Any]) -> None:
        self._method = method
        self.__doc__ = method.__doc__

    def __set_name__(self, owner: Any, name: str) -> None:
        self._name = name

    def __get__(self, instance: Any, owner: Any) -> Callable[..., "TempoLogging"]:
        if instance is not None:
            name = self._name

            def refuse(*_args: Any, **_kwargs: Any) -> "TempoLogging":
                raise TypeError(
                    f"[Tempo] {name}(...) starts a set of consumers and would drop the ones"
                    f" added before it; write TempoLogging.{name}(...) first and add the"
                    " other consumers after it")

            return refuse
        method = self._method

        def start(*args: Any, **kwargs: Any) -> "TempoLogging":
            return method(owner, *args, **kwargs)

        start.__name__ = self._name
        start.__doc__ = self.__doc__
        return start


def _item_method(item: _Item) -> Callable[[Callable[..., Any]], _ItemMethod]:
    """make the decorated method an item method of ``item``; its docstring
    becomes the method's."""

    def wrap(method: Callable[..., Any]) -> _ItemMethod:
        return _ItemMethod(item, method.__doc__ or "")

    return wrap


class TempoLogging:
    """the items to log and where each goes. Each item method adds a
    consumer, on the class to start a new set or on a set to add to it; an
    item given two runs both, in the order they were added."""

    #: one thing Tempo can log.
    Item = _Item
    #: the robot's pose.
    POSE = _Item.POSE
    #: where the plan expects the robot now.
    PLANNED_POSE = _Item.PLANNED_POSE
    #: the planned path.
    PATH = _Item.PATH
    #: the current leg's target.
    TARGET = _Item.TARGET
    #: the planned pose seen from the robot.
    ERROR = _Item.ERROR
    #: the commanded speeds.
    SPEEDS = _Item.SPEEDS
    #: the planned speeds.
    PLANNED_SPEEDS = _Item.PLANNED_SPEEDS
    #: replans, and why.
    REPLANS = _Item.REPLANS
    #: connecting drives.
    CONNECTS = _Item.CONNECTS
    #: legs that gave up.
    GIVE_UPS = _Item.GIVE_UPS
    #: commands the route started.
    COMMANDS = _Item.COMMANDS
    #: rotation rules taking over the heading.
    ROTATION_EVENTS = _Item.ROTATION_EVENTS
    #: legs ending, with their final error.
    ARRIVALS = _Item.ARRIVALS
    #: warnings.
    WARNINGS = _Item.WARNINGS
    #: the running auto, route and leg.
    STATE = _Item.STATE
    #: the zones the current leg's plan was made around.
    ZONES = _Item.ZONES
    #: what each loop cost.
    TIMING = _Item.TIMING
    #: the warmed auto's pre-planning.
    PRE_PLAN = _Item.PRE_PLAN
    #: what a calibration measured.
    CALIBRATION = _Item.CALIBRATION

    def __init__(self) -> None:
        self._consumers: List[Optional[Callable[[Any], None]]] = [None] * _ITEMS
        self._prefix: Optional[str] = None
        self._sink: Optional[Callable[[str, Any], None]] = None
        self._sink_items: set = set()

    def _add(self, item: _Item, consumer: Callable[[Any], None]) -> "TempoLogging":
        if consumer is None:
            raise ValueError(f"{item.name.lower()} consumer must not be None")
        if not callable(consumer):
            raise ValueError(f"{item.name.lower()} consumer must be callable; got {consumer!r}")
        existing = self._consumers[item]
        self._consumers[item] = consumer if existing is None else _both(existing, consumer)
        return self

    @_item_method(_Item.POSE)
    def pose(self, consumer: Callable[[Any], None]) -> "TempoLogging":
        """log the robot's pose each loop, as the pose getter answered it.

        :param consumer: receives the robot's field-frame ``Pose2d``

        :returns: this set of consumers, for chaining; a new set when called on
            the class
        """

    @_item_method(_Item.PLANNED_POSE)
    def planned_pose(self, consumer: Callable[[Any], None]) -> "TempoLogging":
        """log where the plan expects the robot each loop while a leg drives.

        :param consumer: receives the planned field-frame ``Pose2d``

        :returns: this set of consumers, for chaining; a new set when called on
            the class
        """

    @_item_method(_Item.PATH)
    def path(self, consumer: Callable[[Any], None]) -> "TempoLogging":
        """log the planned path each time the plan changes, 250 poses.

        :param consumer: receives the planned path, a list of field-frame ``Pose2d``

        :returns: this set of consumers, for chaining; a new set when called on
            the class
        """

    @_item_method(_Item.TARGET)
    def target(self, consumer: Callable[[Any], None]) -> "TempoLogging":
        """log the current leg's target each loop.

        :param consumer: receives the current leg's target, a field-frame ``Pose2d``

        :returns: this set of consumers, for chaining; a new set when called on
            the class
        """

    @_item_method(_Item.ERROR)
    def error(self, consumer: Callable[[Any], None]) -> "TempoLogging":
        """log the planned pose seen from the robot, a Transform2d, each loop while a leg drives.

        :param consumer: receives the planned pose relative to the robot's pose, a ``Transform2d``

        :returns: this set of consumers, for chaining; a new set when called on
            the class
        """

    @_item_method(_Item.SPEEDS)
    def speeds(self, consumer: Callable[[Any], None]) -> "TempoLogging":
        """log the robot-relative speeds Tempo commands each loop.

        :param consumer: receives the commanded robot-relative ``ChassisSpeeds``

        :returns: this set of consumers, for chaining; a new set when called on
            the class
        """

    @_item_method(_Item.PLANNED_SPEEDS)
    def planned_speeds(self, consumer: Callable[[Any], None]) -> "TempoLogging":
        """log the planned speeds each loop a route runs, robot-relative, zero while it holds the robot at rest.

        :param consumer: receives the planned robot-relative ``ChassisSpeeds``

        :returns: this set of consumers, for chaining; a new set when called on
            the class
        """

    @_item_method(_Item.REPLANS)
    def replans(self, consumer: Callable[[Any], None]) -> "TempoLogging":
        """log each replan, why it was asked for, and whether its plan installed.

        :param consumer: receives each ``TempoReplan``

        :returns: this set of consumers, for chaining; a new set when called on
            the class
        """

    @_item_method(_Item.CONNECTS)
    def connects(self, consumer: Callable[[Any], None]) -> "TempoLogging":
        """log each connecting drive before a Setlist route.

        :param consumer: receives each ``TempoConnect``

        :returns: this set of consumers, for chaining; a new set when called on
            the class
        """

    @_item_method(_Item.GIVE_UPS)
    def give_ups(self, consumer: Callable[[Any], None]) -> "TempoLogging":
        """log each leg that gives up.

        :param consumer: receives each ``TempoGiveUp``

        :returns: this set of consumers, for chaining; a new set when called on
            the class
        """

    @_item_method(_Item.COMMANDS)
    def commands(self, consumer: Callable[[Any], None]) -> "TempoLogging":
        """log each command the route starts.

        :param consumer: receives each ``TempoCommandEvent``

        :returns: this set of consumers, for chaining; a new set when called on
            the class
        """

    @_item_method(_Item.ROTATION_EVENTS)
    def rotation_events(self, consumer: Callable[[Any], None]) -> "TempoLogging":
        """log each rotation rule that takes over the heading.

        :param consumer: receives each ``TempoRotationEvent``

        :returns: this set of consumers, for chaining; a new set when called on
            the class
        """

    @_item_method(_Item.ARRIVALS)
    def arrivals(self, consumer: Callable[[Any], None]) -> "TempoLogging":
        """log each leg's end with its final error.

        :param consumer: receives each ``TempoArrival``

        :returns: this set of consumers, for chaining; a new set when called on
            the class
        """

    @_item_method(_Item.WARNINGS)
    def warnings(self, consumer: Callable[[Any], None]) -> "TempoLogging":
        """log each warning the route's runtime prints.

        :param consumer: receives each ``TempoWarning``

        :returns: this set of consumers, for chaining; a new set when called on
            the class
        """

    @_item_method(_Item.STATE)
    def state(self, consumer: Callable[[Any], None]) -> "TempoLogging":
        """log the running auto, route, leg and phase each time one changes.

        :param consumer: receives each ``TempoState``

        :returns: this set of consumers, for chaining; a new set when called on
            the class
        """

    @_item_method(_Item.ZONES)
    def zones(self, consumer: Callable[[Any], None]) -> "TempoLogging":
        """log the zones the current leg's plan was made around each time the leg changes.

        :param consumer: receives the zones, a list of ``TempoZone``

        :returns: this set of consumers, for chaining; a new set when called on
            the class
        """

    @_item_method(_Item.TIMING)
    def timing(self, consumer: Callable[[Any], None]) -> "TempoLogging":
        """log what each loop of a route cost.

        :param consumer: receives each loop's ``TempoTiming``

        :returns: this set of consumers, for chaining; a new set when called on
            the class
        """

    @_item_method(_Item.PRE_PLAN)
    def pre_plan(self, consumer: Callable[[Any], None]) -> "TempoLogging":
        """log how the warmed auto's pre-planning stands each time it moves while disabled.

        :param consumer: receives each ``TempoPrePlan``

        :returns: this set of consumers, for chaining; a new set when called on
            the class
        """

    @_item_method(_Item.CALIBRATION)
    def calibration(self, consumer: Callable[[Any], None]) -> "TempoLogging":
        """log what a calibration measured, a ``TempoCalibrationResult``: the
        result so far each time one of its routines ends, and once more as it
        ends.

        :param consumer: receives the ``TempoCalibrationResult``

        :returns: this set of consumers, for chaining; a new set when called on
            the class
        """

    @_ChainStart
    def everything(cls, prefix: str, sink: Callable[[str, Any], None]) -> "TempoLogging":
        """log every item to ``sink(key, value)`` under ``prefix``, with the
        keys the key table documents, such as ``<prefix>/Pose`` and
        ``<prefix>/Replans/Reason``. It starts a set of consumers, so a chain
        begins with it: ``TempoLogging.everything(prefix, sink).pose(f)``.
        Called after another consumer, as in ``pose(f).everything(...)``, it
        raises ``TypeError``, as the same chain fails to compile in Java and
        C++.

        :param prefix: the key prefix, such as ``Tempo``; a trailing slash
            is dropped
        :param sink: a ``(key, value)`` callable every item is written to

        :returns: a new set of consumers logging every item to ``sink``
        """
        if prefix is None:
            raise ValueError("prefix must not be None")
        if sink is None or not callable(sink):
            raise ValueError(f"sink must be a (key, value) callable; got {sink!r}")
        logging = cls()
        logging._prefix = prefix[:-1] if prefix.endswith("/") else prefix
        logging._sink = sink
        logging._sink_items = set(_Item)
        return logging

    def except_(self, *items: _Item) -> "TempoLogging":
        """leave ``items`` out of what :meth:`everything` writes to its sink.
        Consumers added for those items still run.

        :param items: the items to leave out of the sink

        :returns: this set of consumers, for chaining
        """
        for item in items:
            if item is None:
                raise ValueError("item must not be None")
            self._sink_items.discard(_Item(item))
        return self

    def apply(self) -> None:
        """log these items from now on, in place of anything applied before.
        Routes already running keep what they started with."""
        wired = list(self._consumers)
        if self._sink is not None:
            for item in _Item:
                if item not in self._sink_items:
                    continue
                sink_consumer = _sink_consumer(item, self._prefix + "/", self._sink)
                existing = wired[item]
                wired[item] = sink_consumer if existing is None else _both(sink_consumer, existing)
        _install(_LogWiring(wired))

    @staticmethod
    def silence(code: "TempoWarning.Code", silence: bool) -> None:
        """stop printing, or print again, the console lines of warnings with
        ``code``, such as ``TempoWarning.Code.CROSSING_FAILED``. A silenced
        warning still reaches the ``warnings`` consumer and a sink. A
        ``WORKER_FAULT`` line prints regardless, since the auto stops. Takes
        effect at once, for every route.

        :param code: the kind of warning
        :param silence: True to stop printing its lines, False to print them
            again
        """
        from . import _console
        _console.set_silenced(TempoWarning.Code(code).value, silence)

    @staticmethod
    def silence_console(silence: bool) -> None:
        """stop printing, or print again, every ``[Tempo]`` console line except
        errors that end a route or the auto, the calibration report, and the
        refusals Tempo prints at import when the robot runs another RobotPy
        year. Logged items, warnings
        among them, still reach their consumers and sinks. Takes effect at
        once.

        :param silence: True to stop printing, False to print again
        """
        from . import _console
        _console.set_quiet(silence)

    @staticmethod
    def off() -> None:
        """stop logging: routes that start from now on log nothing."""
        _install(_NONE)


# the zones whose outlines were drawn last and the outlines, so the same zone
# objects handed over again, as a route log hands over the zones it built
# once, are not drawn again; a warm-up draws the first leg's while the robot
# is disabled
_drawn: List[Any] = [None, None]


def _closed_outlines(zones: Sequence[Any]) -> List[List[Any]]:
    """each zone's outline as WPILib poses, its first corner repeated at the
    end so a line draws it closed: the outlines drawn last for the same zone
    objects, or every corner built in one ``out_pose_values``."""
    last = _drawn[0]
    if (last is not None and len(last) == len(zones)
            and all(a is b for a, b in zip(last, zones))):
        return _drawn[1]
    _drawn[0], _drawn[1] = list(zones), _draw_outlines(zones)
    return _drawn[1]


def _draw_outlines(zones: Sequence[Any]) -> List[List[Any]]:
    """:func:`_closed_outlines` built anew."""
    from ._geometry import out_pose_values
    flat: List[float] = []
    for zone in zones:
        for corner in zone.outline:
            flat += (corner.x, corner.y, 0.0)
    poses = out_pose_values(flat)
    out = []
    at = 0
    for zone in zones:
        corners = len(zone.outline)
        outline = poses[at:at + corners]
        if outline:
            outline.append(outline[0])
        out.append(outline)
        at += corners
    return out


def _writes(consumer: Callable[[Any], None], sink: Callable[[str, Any], None],
            keys: Any) -> Callable[[Any], None]:
    """``consumer``, marked as writing ``sink`` under ``keys``."""
    consumer._sink_keys = (sink, keys)  # type: ignore[attr-defined]
    return consumer


def _sink_consumer(item: _Item, p: str, sink: Callable[[str, Any], None]) -> Callable[[Any], None]:
    """the consumer that writes ``item`` to ``sink`` under the documented keys.
    Every key is made here, once. The consumers of the per-loop items carry
    ``_sink_keys``, the sink and the key, or the keys in the order they are
    written, so a route log writes those items to the sink itself, without
    building a WPILib object or record only for the consumer to take apart.
    The route log writes the same values in the same order."""
    if item is _Item.POSE:
        key = p + "Pose"
        return _writes(lambda pose: sink(key, pose), sink, key)
    if item is _Item.PLANNED_POSE:
        key = p + "PlannedPose"
        return _writes(lambda pose: sink(key, pose), sink, key)
    if item is _Item.PATH:
        key = p + "Path"
        return lambda path: sink(key, path)
    if item is _Item.TARGET:
        key = p + "Target"
        return _writes(lambda pose: sink(key, pose), sink, key)
    if item is _Item.ERROR:
        x, y, rotation = p + "Error/X", p + "Error/Y", p + "Error/Rotation"

        def error(value: Any) -> None:
            sink(x, float(value.x))
            sink(y, float(value.y))
            sink(rotation, float(value.rotation().radians()))
        return _writes(error, sink, (x, y, rotation))
    if item in (_Item.SPEEDS, _Item.PLANNED_SPEEDS):
        base = p + ("Speeds/" if item is _Item.SPEEDS else "PlannedSpeeds/")
        vx, vy, omega = base + "Vx", base + "Vy", base + "Omega"

        def speeds(value: Any) -> None:
            sink(vx, float(value.vx))
            sink(vy, float(value.vy))
            sink(omega, float(value.omega))
        return _writes(speeds, sink, (vx, vy, omega))
    seen = [0]
    if item is _Item.REPLANS:
        keys = [p + "Replans/" + k for k in ("Count", "Leg", "Reason", "Installed",
                                             "TrackingError")]

        def replan(value: TempoReplan) -> None:
            seen[0] += 1
            sink(keys[0], float(seen[0]))
            sink(keys[1], float(value.leg))
            sink(keys[2], value.reason.value)
            sink(keys[3], bool(value.installed))
            sink(keys[4], float(value.tracking_error_m))
        return replan
    if item is _Item.CONNECTS:
        keys = [p + "Connects/" + k for k in ("Count", "Step", "From", "To")]

        def connect(value: TempoConnect) -> None:
            seen[0] += 1
            sink(keys[0], float(seen[0]))
            sink(keys[1], float(value.step))
            sink(keys[2], value.from_pose)
            sink(keys[3], value.to_pose)
        return connect
    if item is _Item.GIVE_UPS:
        keys = [p + "GiveUps/" + k for k in ("Count", "Leg", "Cause", "Pose")]

        def give_up(value: TempoGiveUp) -> None:
            seen[0] += 1
            sink(keys[0], float(seen[0]))
            sink(keys[1], float(value.leg))
            sink(keys[2], value.cause.value)
            if value.pose is not None:
                sink(keys[3], value.pose)
        return give_up
    if item is _Item.COMMANDS:
        keys = [p + "Commands/" + k for k in ("Count", "Name", "Leg")]

        def command(value: TempoCommandEvent) -> None:
            seen[0] += 1
            sink(keys[0], float(seen[0]))
            sink(keys[1], value.name)
            sink(keys[2], float(value.leg))
        return command
    if item is _Item.ROTATION_EVENTS:
        keys = [p + "RotationEvents/" + k for k in ("Count", "Kind", "Leg", "Index", "Heading")]

        def rotation_event(value: TempoRotationEvent) -> None:
            seen[0] += 1
            sink(keys[0], float(seen[0]))
            sink(keys[1], value.kind.value)
            sink(keys[2], float(value.leg))
            sink(keys[3], float(value.index))
            sink(keys[4], float("nan") if value.heading is None
                 else float(value.heading.radians()))
        return rotation_event
    if item is _Item.ARRIVALS:
        keys = [p + "Arrivals/" + k for k in ("Count", "Leg", "Reached", "TranslationError",
                                              "RotationError")]

        def arrival(value: TempoArrival) -> None:
            seen[0] += 1
            sink(keys[0], float(seen[0]))
            sink(keys[1], float(value.leg))
            sink(keys[2], bool(value.reached))
            sink(keys[3], float(value.translation_error_m))
            sink(keys[4], float(value.rotation_error_rad))
        return arrival
    if item is _Item.WARNINGS:
        keys = [p + "Warnings/" + k for k in ("Count", "Code", "Message")]

        def warning(value: TempoWarning) -> None:
            seen[0] += 1
            sink(keys[0], float(seen[0]))
            sink(keys[1], value.code.value)
            sink(keys[2], value.message)
        return warning
    if item is _Item.STATE:
        keys = [p + "State/" + k for k in ("Auto", "Step", "Waypoint", "Phase")]

        def state(value: TempoState) -> None:
            sink(keys[0], value.auto)
            sink(keys[1], float(value.step))
            sink(keys[2], float(value.waypoint))
            sink(keys[3], _phase_text(value.phase))
        return state
    if item is _Item.ZONES:
        count_key, names_key = p + "Zones/Count", p + "Zones/Names"
        outline_keys: List[str] = []
        written: List[Any] = [None]

        def zones(value: Sequence[TempoZone]) -> None:
            # the zones the sink holds already, as a route log hands over the
            # zones it built once for each leg that plans around them, write
            # nothing new
            last = written[0]
            if (last is not None and len(value) == len(last)
                    and all(a is b for a, b in zip(value, last))):
                return
            written[0] = list(value)
            names = []
            outlines = _closed_outlines(value)
            for i, zone in enumerate(value):
                names.append(f"{zone.kind.value}:{zone.name}")
                while len(outline_keys) <= i:
                    outline_keys.append(p + f"Zones/{len(outline_keys)}")
                sink(outline_keys[i], list(outlines[i]))
            # the outlines of zones the last leg had and this one does not are emptied.
            for i in range(len(value), seen[0]):
                sink(outline_keys[i], [])
            seen[0] = len(value)
            sink(count_key, float(len(value)))
            sink(names_key, ",".join(names))
        return zones
    if item is _Item.TIMING:
        keys = [p + "Timing/" + k for k in ("CoreTick", "RouteTick", "PlansQueued",
                                            "HeldForPlan", "DroppedEvents")]

        def timing(value: TempoTiming) -> None:
            sink(keys[0], float(value.core_tick_s))
            sink(keys[1], float(value.route_tick_s))
            sink(keys[2], float(value.plans_queued))
            sink(keys[3], float(value.held_for_plan_s))
            sink(keys[4], float(value.dropped_events))
        return _writes(timing, sink, tuple(keys))
    if item is _Item.CALIBRATION:
        keys = [p + "Calibration/" + k for k in (
            "Routine", "MaxVelocity", "MaxAcceleration", "MaxDeceleration",
            "MaxAngularVelocity", "MaxAngularAcceleration", "Lag", "SteeringLag",
            "WheelRadius")]

        def calibration(value: Any) -> None:
            sink(keys[0], value.routine)
            sink(keys[1], float(value.max_velocity_mps))
            sink(keys[2], float(value.max_acceleration_mps2))
            sink(keys[3], float(value.max_deceleration_mps2))
            sink(keys[4], float(value.max_angular_velocity_rad_s))
            sink(keys[5], float(value.max_angular_acceleration_rad_s2))
            sink(keys[6], float(value.lag_s))
            sink(keys[7], float(value.steering_lag_s))
            sink(keys[8], float(value.wheel_radius_m))
        return calibration
    keys = [p + "PrePlan/" + k for k in ("Auto", "Ready", "PlansReady", "PlansTotal")]

    def pre_plan(value: TempoPrePlan) -> None:
        sink(keys[0], value.auto)
        sink(keys[1], bool(value.ready))
        sink(keys[2], float(value.plans_ready))
        sink(keys[3], float(value.plans_total))
    return pre_plan
