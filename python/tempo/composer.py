"""grouped fluent authoring for multi-segment autonomous routines."""

from __future__ import annotations
from . import _console

import enum
import itertools
import math
from dataclasses import dataclass, field, replace
from types import MappingProxyType
from typing import Any, Callable, Dict, List, Mapping, NamedTuple, Optional, Sequence, Tuple, TYPE_CHECKING

from .alliance import Alliance
from . import _native_hooks
from . import _loop_alliance
from . import _auto_poses
from .auto import Auto
from .curve_style import CurveStyle
from .control_law import Control
from .junction import Junction
from .keep_in import KeepIn, Zone
from ._aim import Aim
from .bias import Bias
from .condition import Condition
from .robot_extension import RobotExtension
from .speed import Speed
from ._target_supplier import SUPPLIER_MISSING, TargetSupplier
from ._heading_spec import Keyframe, HeadingSpec, LockMarker
from ._geometry import _Point, _Pose, as_point, as_pose, heading_of, xy_of
from .types import (
    FollowerGains,
    ReplanSettings,
    TempoException,
    TrajectoryConstraints,
)

if TYPE_CHECKING:
    from wpimath.geometry import Pose2d  # type: ignore[import]

    from .avoid_zone import AvoidZone
    from .tempo_auto import TempoAuto


# Authored-frame tokens are compared by identity during Setlist validation.
# custom suppliers use the callable object itself; these sentinels make the two
# non-custom policies stable across every Composer definition in the process.
_DRIVER_STATION_FLIP_SOURCE = object()
_NO_FLIP_SOURCE = object()
_NEXT_AUTHORING_ID = itertools.count(1)
# Setlist connectors are internal routes; id 0 is never allocated to an
# authored Composer, so building one leaves every later authored id unchanged.
_INTERNAL_AUTHORING_ID = 0


#: tests/fixtures/api/pointToPoint.json, messages.resetWithoutStart
RESET_WITHOUT_START = (
    "[Tempo] a Composer with no start pose starts wherever the robot is and has no"
    " pose to reset odometry to; give it a start pose or stop resetting odometry")


def _allocate_authoring_id() -> int:
    return next(_NEXT_AUTHORING_ID)


class _Hook(NamedTuple):
    """a command a route runs itself rather than scheduling: which hook
    authored it (``run_before``, ``run_during``, ``run``, ``run_after``,
    ``arrive_with`` or ``run_on_failure``), the leg it belongs to (0-based), and the command."""
    kind: str
    leg: int
    command: Any


def _hooks(segments: Sequence["SegmentSpec"]) -> tuple:
    """every hook command of ``segments``, in leg order."""
    from ._run_merge import Recoveries

    hooks = []
    for leg, spec in enumerate(segments):
        hooks.extend(_Hook("run_before", leg, command) for command in spec.run_before)
        hooks.extend(_Hook("run_during", leg, command) for command in spec.run_during)
        # a whole-drive trigger is the run's own, which the run lists itself.
        hooks.extend(_Hook("run", leg, trigger.command) for trigger in spec.timed_triggers
                     if trigger.mode != TimedTrigger.TimingMode.DRIVE_PROGRESS)
        hooks.extend(_Hook("run_after", leg, command) for command in spec.run_after)
        if spec.arrive_with is not None:
            hooks.append(_Hook("arrive_with", leg, spec.arrive_with))
        if isinstance(spec.fail_case_fallback, Recoveries):
            hooks.extend(_Hook("run_on_failure", leg, member)
                         for member in spec.fail_case_fallback.members)
        elif spec.fail_case_fallback is not None:
            hooks.append(_Hook("run_on_failure", leg, spec.fail_case_fallback))
    return tuple(hooks)


def _prepare_hooks(spec: "SegmentSpec") -> None:
    """complete every hook of ``spec`` for the freeze, before anything reads
    what they require: a command factory annotated to return a command is made
    once to read them, and a Setlist hook freezes its Setlist and refuses one
    that drives."""
    from ._run_merge import Recoveries
    commands = list(spec.run_before) + list(spec.run_during)
    commands.extend(trigger.command for trigger in spec.timed_triggers)
    commands.extend(spec.run_after)
    if spec.arrive_with is not None:
        commands.append(spec.arrive_with)
    if isinstance(spec.fail_case_fallback, Recoveries):
        commands.extend(spec.fail_case_fallback.members)
    elif spec.fail_case_fallback is not None:
        commands.append(spec.fail_case_fallback)
    for command in commands:
        _native_hooks.prepare_at_freeze(command)


def _run_arguments(at: Any, command: Any, requirements: Any = None) -> tuple:
    """the moment, hook and window end of ``run(at, *command)``: a fraction of
    the path distance or a Condition and one hook, or a window's start, end,
    hook and optional end callable."""
    from .condition import Condition
    args = command
    if len(args) == 1:
        if at is None:
            # the caller names the missing condition in its own words.
            return None, _native_hooks.hook(args[0], "run", requirements), None
        if not isinstance(at, Condition) and not _is_number(at):
            raise TypeError("[Tempo] run takes a fraction of the path distance or a Condition"
                            f" first; got {type(at).__name__}")
        when = at if isinstance(at, Condition) else Condition.progress(at)
        return when, _native_hooks.hook(args[0], "run", requirements), None
    if len(args) not in (2, 3):
        raise TypeError("[Tempo] run takes (fraction, command), (Condition, command), or (from, to, command[, on_end])")
    start = _number(at, "run window start")
    end = _number(args[0], "run window end")
    if not math.isfinite(start) or not math.isfinite(end) or not 0 <= start <= end <= 1:
        raise ValueError("[Tempo] a run window must satisfy 0 <= from <= to <= 1")
    on_end = args[2] if len(args) == 3 else _native_hooks._MISSING
    command = _native_hooks.during_hook(args[1], on_end, requirements)
    return Condition.progress(start), command, end


@dataclass(frozen=True)
class TimedTrigger:
    """a command attached to a specific moment within a segment."""

    class TimingMode(enum.Enum):
        """which clock a trigger's ``value`` is measured against."""
        # legacy: a fraction of the leg's planned duration. No authoring call
        # writes it; routes that carry it still load.
        FRACTION = "FRACTION"
        SEGMENT_SECONDS = "SEGMENT_SECONDS"
        AUTO_SECONDS = "AUTO_SECONDS"
        NOMINAL_TRAJECTORY_SECONDS = "NOMINAL_TRAJECTORY_SECONDS"
        NOMINAL_TRAJECTORY_FRACTION = "NOMINAL_TRAJECTORY_FRACTION"
        # a fraction of distance along the leg's planned path (Condition.progress).
        SPATIAL_PROGRESS = "SPATIAL_PROGRESS"
        PATH_PROGRESS = "PATH_PROGRESS"
        DRIVE_PROGRESS = "DRIVE_PROGRESS"
        # fires when a Condition leaf (passed/entered/exited/when) goes true,
        # host-evaluated per tick.
        CONDITION = "CONDITION"

        @property
        def is_explicit(self) -> bool:
            """whether triggers of this mode carry a non-zero declaration id."""
            return self in (
                TimedTrigger.TimingMode.NOMINAL_TRAJECTORY_SECONDS,
                TimedTrigger.TimingMode.NOMINAL_TRAJECTORY_FRACTION,
                TimedTrigger.TimingMode.SPATIAL_PROGRESS,
                TimedTrigger.TimingMode.PATH_PROGRESS,
                TimedTrigger.TimingMode.DRIVE_PROGRESS,
            )

    command: Any
    value: float
    mode: "TimedTrigger.TimingMode"
    declaration_id: int = 0
    end_fraction: Optional[float] = None
    condition: Any = None

    def __post_init__(self) -> None:
        if self.mode.is_explicit and self.declaration_id <= 0:
            raise ValueError("explicit trigger declaration_id must be non-zero")
        if not self.mode.is_explicit and self.declaration_id != 0:
            raise ValueError("legacy trigger declaration_id must remain zero")
        if (self.mode == TimedTrigger.TimingMode.CONDITION) != (self.condition is not None):
            raise ValueError("CONDITION triggers carry a Condition; others must not")


def _require_known_trigger_element(when: Any) -> None:
    """resolve a trigger's pack id at authoring time.

    the runtime's element lookup reports "not there yet" and "no such element"
    as the same ``False``, so a trigger naming an id no pack declares stays
    false for the whole match with nothing in the log to explain it. Resolving
    at the call site puts the offending line in the traceback.

    ``entered``/``exited``/``inside`` resolve against ``[[regions]]`` and nothing
    else, so ``entered("hub")`` on a pack whose ``hub`` is an ``[[obstacles]]``
    entry cannot fire; the raise names the bucket the id was found in. This is
    the same policy ``cross()`` has. ``passed`` takes any of the four buckets,
    because it projects a bounding box and every bucket has one.
    """
    for leaf_condition in when.leaves():
        _require_known_leaf_element(leaf_condition)


def _require_known_leaf_element(when: Any) -> None:
    from .condition import Kind
    from .game_pack import ElementKind
    from .tempo_facade import Tempo

    leaf = {Kind.PASSED: "passed", Kind.ENTERED: "entered",
            Kind.EXITED: "exited", Kind.INSIDE: "inside"}.get(when.kind)
    if leaf is None or not Tempo.is_ready():
        return
    element_id = when.event_name
    if element_id is None:
        return
    found = Tempo.pack().element_kind(element_id)
    if found is None:
        raise RuntimeError(
            f'Condition.{leaf}("{element_id}") can never fire; no element in'
            " the loaded game pack has that id. A trigger id must name an [[obstacles]],"
            " [[terrain]] or [[regions]] entry (entered/exited/inside resolve against"
            " [[regions]] entries with no effect only). Check it against the pack you load in"
            " Tempo.configure(...), or ask it with GamePack.element_kind(id)")
    if when.kind is not Kind.PASSED and found is not ElementKind.REGION:
        raise RuntimeError(
            f'Condition.{leaf}("{element_id}") can never fire; the pack declares'
            f" {element_id} as {found.toml_table}, and entered/exited/inside"
            " only ever see [[regions]] entries with no effect. Declare a region with that"
            f' shape, or use Condition.passed("{element_id}"), which takes any pack element')


_LEAF_SPELLING = {
    "PASSED": "passed(...)",
    "ENTERED": "entered(...)",
    "EXITED": "exited(...)",
    "INSIDE": "inside(...)",
    "PREDICATE": "when(...)",
    "REMAINING": "remaining(...)",
}


@dataclass
class SegmentSpec:
    """Finalized segment data passed to the runtime."""

    target: _Point
    constraints: TrajectoryConstraints
    rotation: HeadingSpec
    timeout_s: Optional[float] = None
    run_before: List[Any] = field(default_factory=list)
    run_during: List[Any] = field(default_factory=list)
    run_after: List[Any] = field(default_factory=list)
    timed_triggers: List[TimedTrigger] = field(default_factory=list)
    fail_case_timeout_s: Optional[float] = None
    fail_case_fallback: Optional[Any] = None
    translation_tolerance_m: Optional[float] = None
    rotation_tolerance_rad: Optional[float] = None
    junction_from_previous: Optional[Any] = None
    keep_in: List[Any] = field(default_factory=list)
    follow_mode: Any = field(default_factory=lambda: Control.standard())
    follower_gains: Optional[Any] = None
    until: Optional[Any] = None
    curve_style: Any = None
    aims: List[Any] = field(default_factory=list)
    extension: RobotExtension = field(default_factory=RobotExtension.none)
    replan_settings: Optional[Any] = None
    crossings: List[tuple] = field(default_factory=list)
    # the command that performs this leg's arrival, and the fraction of the way
    # it takes over from; None for the arrival gate.
    arrive_with: Optional[Any] = None
    arrive_with_fraction: Optional[float] = None
    # the curve shape at this leg's target, or None for none.
    bias: Optional[Bias] = None
    # the supplier the leg's target is read from as a run starts, or None for a
    # fixed target; the target is NaN until a run reads it.
    target_supplier: Optional[Any] = None


@dataclass
class _SegmentDefaults:
    # None means "not said", and resolves to Speed.FULL at commit.
    constraints: Optional[TrajectoryConstraints] = None
    # the Speed the constraints came from; None for explicit limits.
    speed_level: Optional[Any] = None
    junction: Any = field(default_factory=lambda: Junction.smooth(1.0))
    follow: Any = field(default_factory=Control.standard)
    gains: Optional[Any] = None
    replan: Optional[Any] = None
    # the authored replanning config behind ``replan``, when there was one: it
    # still holds the Sensitivity scale and which knobs were named, both of which
    # are resolved against the robot's config at each build.
    replan_config: Optional[Any] = None
    curve: Any = CurveStyle.SMOOTH
    extension: RobotExtension = field(default_factory=RobotExtension.none)


@dataclass
class _SegmentDraft:
    target: Optional[_Point]
    values: _SegmentDefaults
    keyframes: List[Keyframe] = field(default_factory=list)
    end_angle_rad: Optional[float] = None
    end_turn_rate_rad_s: Optional[float] = None
    face_travel: bool = False
    rotation_locks: List[LockMarker] = field(default_factory=list)
    aims: List[Aim] = field(default_factory=list)
    reactive_end: Optional[Aim] = None
    timeout_s: Optional[float] = None
    run_before: List[Any] = field(default_factory=list)
    run_during: List[Any] = field(default_factory=list)
    run_after: List[Any] = field(default_factory=list)
    timed_triggers: List[TimedTrigger] = field(default_factory=list)
    fail_case_timeout_s: Optional[float] = None
    fail_case_fallback: Optional[Any] = None
    translation_tolerance_m: Optional[float] = None
    rotation_tolerance_rad: Optional[float] = None
    keep_in: List[Any] = field(default_factory=list)
    until: Optional[Any] = None
    crossings: List[tuple] = field(default_factory=list)
    arrive_with: Optional[Any] = None
    arrive_with_fraction: Optional[float] = None
    bias: Optional[Bias] = None
    # whether rotation_target(...) or aim_target(...) was written on this leg,
    # for the differential-drive refusal at freeze.
    has_rotation_target: bool = False
    has_aim_target: bool = False
    target_supplier: Optional[Any] = None

    def rotation(self, start_heading_rad: float) -> HeadingSpec:
        frames = list(self.keyframes)
        if self.end_angle_rad is not None:
            frames.append(Keyframe(1.0, self.end_angle_rad, self.end_turn_rate_rad_s))
        frames.sort(key=lambda frame: frame.at_fraction)
        # a waypoint that names no heading leaves the leg's heading to the core
        free = not frames and self.reactive_end is None and not self.face_travel
        return HeadingSpec(start_heading_rad, self.face_travel, frames, self.rotation_locks,
                           free)

    def aim(self, aim: Aim) -> None:
        """apply one aim to this segment. A fixed heading bakes: with no
        activation fraction it becomes the segment's end heading, with one it
        becomes a keyframe there. Everything else is reactive, evaluated per
        tick by the core."""
        if aim.is_static:
            at = aim.at_fraction
            if at is None:
                self.set_static_end(aim.heading_rad, aim.turn_rate_rad_s)
            else:
                self.keyframes.append(
                    Keyframe(at, aim.heading_rad, aim.turn_rate_rad_s)
                )
            return
        armed = aim.armed_by_default()
        if aim.at_fraction is None and aim.condition is None:
            # a whole-segment reactive aim replaces the previous one rather than
            # stacking, so `.aim_target(a).aim_target(b)` means b, same as a
            # static end.
            self._clear_reactive_end()
            self.end_angle_rad = None
            self.end_turn_rate_rad_s = None
            self.reactive_end = armed
        self.aims.append(armed)

    def set_static_end(
        self, angle_rad: float, turn_rate_rad_s: Optional[float] = None
    ) -> None:
        self._clear_reactive_end()
        self.end_angle_rad = angle_rad
        self.end_turn_rate_rad_s = turn_rate_rad_s

    def _clear_reactive_end(self) -> None:
        if self.reactive_end is None:
            return
        for index, aim in enumerate(self.aims):
            if aim is self.reactive_end:
                del self.aims[index]
                break
        self.reactive_end = None


def _require_not_none(value: Any, label: str) -> Any:
    if value is None:
        raise ValueError(f"{label} must not be None")
    return value


def _warn_unknown_avoid_zone(id_str: str, verb: str) -> None:
    """Error-severity report when allow/ignore is handed an id no avoid zone
    owns. The no-op semantics stay (a zone existing on only one alliance's
    pack is a real thing to reference); the report is what must not be
    missable. Mirrors the Java wrapper."""
    from .tempo_facade import Tempo
    if not Tempo.is_ready():
        return
    pack = Tempo.pack()
    if pack._avoid_zone_mask(id_str) != 0:
        return
    declared = [pack.avoid_zone_id(i) for i in range(pack.avoid_zone_count())]
    where = str(pack.source_path) if pack.source_path else "in-memory pack"
    message = (
        f'[Tempo] {verb}(Zone.named("{id_str}")) does nothing: the loaded'
        f' game pack ({where}) declares no avoid zone "{id_str}".'
        + (f" Declared avoid zones: {', '.join(declared)}."
           if declared else " The pack declares no avoid zones at all.")
        + " The route still runs; fix the id, or gate the call with"
        + " GamePack.has_element(id) if it is meant to be portable across packs"
    )
    if _console.quiet():
        return
    import sys
    print(message, file=sys.stderr)
    try:
        from ._wpi_compat import report_error
        report_error(message)
    except Exception:
        pass  # no robot runtime (unit tests, desk tools): stderr carried it.


def _require_positive(value: float, label: str) -> float:
    value = float(value)
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError(f"{label} must be positive; got {value}")
    return value


# the shared readers of a pose or translation input; see tempo._geometry.
_xy_of = xy_of
_heading_of = heading_of


def _require_on_field(x: float, y: float, what: str) -> None:
    """Route coordinates are bounds-checked against the pack at authoring, as
    the pack's own shapes are. The planner's graph is unbounded and always
    connected, so a robot parked against a wall can still plan away, and it
    accepts an off-field target: it plans, drives into the wall and reports the
    leg complete metres from the target.

    the field is the pack's coordinate bounds: [0, L] x [0, W] for an
    ``alwaysBlue`` pack and [-L/2, L/2] x [-W/2, W/2] for a ``fieldCenter``
    pack, as the core's planning fence reads them. Java and C++ decide the same
    cases; the shared table is tests/fixtures/api/routeBounds.json.

    the bound carries one robot circumradius of slack rather than being a strict
    box, because a robot legitimately starts with its bumpers over the line and
    some packs measure the playing surface rather than the carpet. Transposed
    x/y, centimetres and inches all land far outside that slack.
    """
    from .tempo_facade import Tempo

    # a route composed before Tempo is configured has no pack to measure
    # against; it is checked by the serializer's own refusals at freeze.
    if not Tempo.is_ready():
        return
    from ._authoring import query
    query({"op": "bounds", "point": [x, y], "what": what,
           "radius": Tempo.config().resolved_footprint().circumradius_m}, Tempo.pack())


def _point_and_heading(target: Any) -> tuple[_Point, Optional[float]]:
    if target is None:
        raise ValueError("target must not be None")
    if isinstance(target, _Pose):
        return target.to_point(), target.heading_rad
    if isinstance(target, _Point):
        return target, None
    if isinstance(target, tuple) and len(target) == 3:
        pose = as_pose(target, "segment target")
        return pose.to_point(), pose.heading_rad
    xy = _xy_of(target)
    if xy is not None:
        return _Point(xy[0], xy[1]), _heading_of(target)
    raise TypeError(
        "segment target must be a wpimath Translation2d or Pose2d, or an (x, y) or"
        f" (x, y, heading_rad) tuple; got {type(target)}")


def _format_number(value: float) -> str:
    """a number as the shared message texts print it: Java's spelling of the
    non-finite values, so every binding names a bad input the same way."""
    if math.isnan(value):
        return "NaN"
    if math.isinf(value):
        return "Infinity" if value > 0 else "-Infinity"
    return repr(value)


def _number(value: Any, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{label} must be a number; got {type(value)}")
    return float(value)


def _heading_value(value: Any, label: str) -> float:
    """radians from a float or from anything with ``radians()`` (a wpimath
    ``Rotation2d``)."""
    if value is None:
        raise ValueError(f"{label} must not be None")
    if hasattr(value, "radians"):
        return float(value.radians())
    return _number(value, label)


def _end_heading(value: Any) -> float:
    """a waypoint heading: a float in radians or a wpimath ``Rotation2d``."""
    if hasattr(value, "radians"):
        return float(value.radians())
    if not _is_number(value):
        raise TypeError(
            "a waypoint heading is a float in radians or a Rotation2d; got"
            f" {type(value)}. Face a target with .aim_target(...) and turn"
            " mid-leg with .rotation_target(...)")
    return float(value)


def _require_turn_rate(value: Any) -> Optional[float]:
    if value is None:
        return None
    rate = _number(value, "turn rate")
    if not math.isfinite(rate) or rate <= 0.0:
        raise ValueError(
            "[Tempo] a turn rate cap must be positive and finite; got"
            f" {_format_number(rate)}")
    return rate


def _require_aim_position(value: Any) -> float:
    fraction = _number(value, "aim target position")
    if not math.isfinite(fraction) or not 0.0 <= fraction <= 1.0:
        raise ValueError(
            "[Tempo] an aim target's position is a fraction of the way along the"
            f" leg, in [0, 1]; got {_format_number(fraction)}")
    return fraction


# Condition kinds that cannot start an aim, in the spelling the shared message
# texts use.
_AIM_CONDITION_NAMES = {"PROGRESS": "progress", "REMAINING": "remaining",
                        "MATCH_TIME": "match_time"}


def _require_aim_condition(condition: Any) -> Any:
    """only the conditions the core can arm a rotation on are accepted, and a
    pack id is resolved against the loaded pack."""
    if not condition.arms_rotation:
        name = condition.kind.name
        kind = _AIM_CONDITION_NAMES.get(name, name.lower())
        raise ValueError(
            f"[Tempo] a {kind} condition cannot start an aim; use passed, entered,"
            " exited, inside, near, when or always, or a fraction of the way along the leg")
    # same id policy as run: an aim gated on an id that names no region is a
    # rotation the core cannot arm.
    _require_known_trigger_element(condition)
    return condition


def _aim_toward(target: Any) -> Aim:
    """the aim behind an ``aim_target(...)`` point: a fixed wpimath
    point or pose, or a zero-argument callable read each tick."""
    if target is None:
        raise ValueError("aim target must not be None")
    if isinstance(target, (_Point, _Pose)):
        return Aim.toward(target)
    xy = _xy_of(target)
    if xy is not None:
        return Aim.toward(_Point(xy[0], xy[1]))
    if callable(target):
        return Aim.supplied(target)
    raise TypeError(
        "aim_target faces a point: a wpimath Translation2d or Pose2d, an (x, y)"
        f" pair, or a zero-argument callable returning one or a heading; got {type(target)}")


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _live_alliance() -> Alliance:
    """the runtime alliance of a mirroring route: what Tempo's alliance source
    answers when the route resolves its frame, never the source installed when
    it was composed."""
    from .tempo_facade import Tempo

    return _loop_alliance.note(Tempo._live_alliance())


def _at_configured_speeds(legs: List[SegmentSpec], levels: Sequence[Any]) -> List[SegmentSpec]:
    """``legs`` with each leg authored at a Speed given that level's limits
    under the active config. Legs whose limits already match keep their spec.
    Mirrors Java ``Composer.atConfiguredSpeeds``."""
    _levels_read(legs, levels)
    return legs


def _levels_read(legs: List[SegmentSpec], levels: Sequence[Any]) -> Any:
    """:func:`_at_configured_speeds` in place, returning the config handle
    the limits were read from, or None where Tempo is not configured."""
    from .tempo_facade import Tempo

    if not Tempo.is_ready() or not any(level is not None for level in levels):
        return None
    from .config import _ResolvedConfig
    cfg = Tempo.config()
    config = None
    if isinstance(cfg, _ResolvedConfig):
        from ._route_config import config_handle
        config = config_handle(cfg)
    from .speed import _INDEX
    for i, level in enumerate(levels[:len(legs)]):
        if level is None:
            continue
        limits = level.of(cfg) if config is None else config.speed(_INDEX[level])
        if limits != legs[i].constraints:
            legs[i] = replace(legs[i], constraints=limits)
    return config


def _lock_position(position: float) -> float:
    """A Rotation Lock or Key position, checked to lie on its leg."""
    if isinstance(position, bool) or not isinstance(position, (int, float)):
        raise TypeError(
            f"[Tempo] a Rotation Lock or Key position must be a number; got {type(position).__name__}")
    value = float(position)
    if not 0.0 <= value <= 1.0:
        raise ValueError(
            "[Tempo] a Rotation Lock or Key position must be a fraction from 0 to 1; got "
            + _position_text(value))
    return value


def _position_text(value: float) -> str:
    """``value`` as every binding spells it in a refusal: 2.0, 1.5, NaN, -Infinity."""
    if math.isnan(value):
        return "NaN"
    if math.isinf(value):
        return "Infinity" if value > 0 else "-Infinity"
    return repr(value)


class Composer(Auto):
    """reusable, directly schedulable route-section definition."""

    def __init__(self) -> None:
        self._init_state(_allocate_authoring_id())

    def _init_state(self, authoring_id: int) -> None:
        self._authoring_id = authoring_id
        # the actions finally_do added, run in written order however the
        # route ends.
        self._finally: List[Callable[[], Any]] = []
        self._defaults = _SegmentDefaults()
        self._rotation_chain_heading_rad = 0.0
        self._start_pose: Optional[_Pose] = None
        # the direction the first leg leaves the start pose in from rest, or None.
        self._start_bias: Optional[Bias] = None
        self._origin_alliance = Alliance.BLUE
        self._runtime_alliance_supplier: Optional[Callable[[], Alliance]] = (
            _live_alliance
        )
        self._flip_source_identity: object = _DRIVER_STATION_FLIP_SOURCE
        self._reset_odometry = False
        # None = not stated: resolved to the config default
        # (PlanningConfigs.preplan_ahead) when the route freezes.
        self._preplan_ahead: Optional[int] = None
        self._segments: List[SegmentSpec] = []
        # Per-leg authored replanning config, one entry per committed segment (None
        # where the leg took raw ReplanSettings or inherited the global policy).
        # folded into the spec's ReplanSettings at freeze, once Tempo.config() exists.
        self._replan_configs: List[Any] = []
        # the Speed each leg's limits came from, None for explicit limits: a
        # level is resolved again against the config each runtime is built
        # from, so live limits reach the route.
        self._speed_levels: List[Any] = []
        # per committed leg: (has a rotation target, has an aim target, has a
        # waypoint heading), for the differential-drive refusals at freeze.
        self._leg_targets: List[tuple] = []
        self._pending_avoid_mask_ops: List[Callable[[int], int]] = []
        self._custom_avoid_zones: List["AvoidZone"] = []
        # the leg named by the most recent to(...), still open so the options
        # written after it bind to it. Committed by the next to(...) or by
        # freezing. None before the first to(...).
        self._open_leg: Optional[_SegmentDraft] = None
        # a junction authored with arrival(...) on the open leg. It describes
        # LEAVING that leg, so it is carried onto the NEXT segment, whose spec
        # records the junction it was entered through.
        self._open_leg_exit_junction: Optional[Any] = None
        self._frozen_definition: Optional[Mapping[str, Any]] = None
        self._validating = False
        # the name named(...) gave, or None for a route that is not a named
        # auto.
        self._auto_name: Optional[str] = None
        # the one-route auto schedule() and start() run, built on first use.
        self._one_route_auto: Optional[Auto] = None
        # Tempo.to(...): the route starts wherever the robot is as it runs.
        self._starts_at_live_pose = False
        # a startless route's first to(...) opens the leg its starter drives;
        # until the next to(...), speed(...) and limits(...) reach that open leg
        # as well as the legs after it.
        self._starter_leg_pending = False
        self._starter_leg_open = False
        # whether freezing has compared the legs' limits with Speed.FULL, which
        # it does once.
        self._limits_checked = False
        # the authoring a step ahead of a pick closed as it froze this route
        # (``_ahead``), kept so dropping that freeze restores it
        self._before_ahead: Optional[tuple] = None

    @classmethod
    def start_at(cls, pose: "Pose2d | float", y: "Optional[float] | Bias" = None,
                 heading_rad: Optional[float] = None,
                 bias: Optional[Bias] = None) -> "Composer":
        """a route that starts at ``pose``: a wpimath ``Pose2d``, or
        ``start_at(x, y, heading_rad)`` in meters and radians.

        A trailing :class:`Bias`, ``start_at(pose, bias)`` or
        ``start_at(x, y, heading_rad, bias)``, is the direction the first leg
        leaves the start in. It shapes the first leg as a waypoint's bias does
        on the leaving side, and applies when the robot starts the route from
        rest; a moving robot leaves along its velocity. A differential drive
        leaves along its heading, so its start bias points along the start
        heading or straight back from it, and any other direction fails the
        freeze.

        :param pose: the start pose, a wpimath ``Pose2d`` in the authored field frame;
            or the start x coordinate, in meters
        :param y: the start y coordinate, in meters, before ``heading_rad``; or, after a
            pose, the direction the first leg leaves the start in, a :class:`Bias`
        :param heading_rad: the start heading, in radians
        :param bias: the direction the first leg leaves the start in, from rest

        :returns: a new Composer starting at that pose
        """
        from .tempo_facade import Tempo

        if isinstance(y, Bias):
            if heading_rad is not None or bias is not None:
                raise TypeError("start_at(pose, bias) takes one bias, last")
            y, bias = None, y
        if isinstance(heading_rad, Bias):
            raise TypeError(
                "start_at takes a bias after a pose or after x, y, heading_rad")
        if bias is not None and not isinstance(bias, Bias):
            raise TypeError(f"the last argument of start_at(...) is a Bias; got {type(bias)}")
        if y is not None or heading_rad is not None:
            if not (_is_number(pose) and _is_number(y) and _is_number(heading_rad)):
                raise TypeError(
                    "start_at takes a wpimath Pose2d or three numbers: x, y, heading_rad")
            pose = (float(pose), float(y), float(heading_rad))

        # committing a leg resolves Speed.FULL against the robot's limits, so
        # the config has to be there before the first leg, not at freeze.
        Tempo.config()
        composer = cls()
        composer._set_start(pose)
        composer._start_bias = bias
        return composer

    @classmethod
    def _startless(cls) -> "Composer":
        """a Composer that starts wherever the robot is when it runs, with no
        leg yet: what :meth:`tempo.Tempo.to` opens its first leg on."""
        from .tempo_facade import Tempo

        Tempo.config()
        composer = cls()
        composer._ensure_authorable()
        composer._starts_at_live_pose = True
        composer._starter_leg_pending = True
        # the heading the route starts with is the robot's as a run starts,
        # filled in then.
        composer._rotation_chain_heading_rad = math.nan
        return composer

    def _set_start(self, pose: "Pose2d | Any") -> None:
        self._ensure_authorable()
        if pose is None:
            raise ValueError("pose must not be None")
        converted = as_pose(pose, "start pose")
        _require_on_field(converted.x_m, converted.y_m, "start pose")
        self._start_pose = converted
        self._rotation_chain_heading_rad = converted.heading_rad

    def _ensure_authorable(self) -> None:
        _auto_poses.changed()
        # a freeze a step ahead of a pick made is undone: robot code never
        # asked for it
        from . import _ahead
        if self._frozen_definition is not None and not _ahead.undo(self):
            raise RuntimeError("Composer is frozen after first use")
        if self._validating:
            raise RuntimeError("Composer validation is already in progress")

    _endpoint_cache = None

    def get_start_pose(self) -> Optional["Pose2d"]:
        """the authored start in the current alliance's frame, or None for a live-pose start."""
        return self._poses().start

    def get_end_pose(self) -> Optional["Pose2d"]:
        """the last target in the current alliance's frame, or None when its pose is not fixed."""
        return self._poses().end

    def _poses(self):
        from .tempo_facade import Tempo
        from ._geometry import out_pose

        config, pack = Tempo.config(), Tempo.pack()
        alliance = Tempo._live_alliance()
        revision = _auto_poses.revision
        cached = self._endpoint_cache
        if cached is not None and cached.matches(config, pack, alliance, revision):
            return cached
        cached = _auto_poses.Cached(config, pack, alliance, revision,
                                   out_pose(self._start_pose_at(alliance)),
                                   out_pose(self._end_pose_at(alliance)))
        self._endpoint_cache = cached
        return cached

    def _frame_pose(self, authored, current):
        from ._mirroring import _resolve_alliance_frame

        return _resolve_alliance_frame(self._origin_alliance,
            current if self._runtime_alliance_supplier is not None else self._origin_alliance
        ).pose(authored)

    def _start_pose_at(self, current: Optional[Alliance]) -> Optional[_Pose]:
        return self._frame_pose(self._start_pose, current)

    def _end_pose_at(self, current: Optional[Alliance], first_route=True) -> Optional[_Pose]:
        from ._authoring import query, legs
        from .tempo_facade import Tempo

        authored = list(self._segments)
        if self._open_leg is not None:
            authored.append(self._snapshot(self._open_leg))
        if not authored:
            return None
        last = authored[-1]
        if (last.target_supplier is not None or last.arrive_with is not None
                or last.until is not None or last.aims
                or (not last.rotation.keyframes and last.follow_mode._is_heading_coupled)):
            return None
        headings = legs(authored)
        for index, (spec, heading) in enumerate(zip(authored, headings)):
            rotation = spec.rotation
            free = rotation.free_heading and (Tempo.config().mecanum is not None
                or (index == 0 and not (first_route and self._reset_odometry)))
            travel = not rotation.keyframes and (rotation.face_travel
                or spec.follow_mode._is_heading_coupled or spec.crossings)
            if (free or travel or spec.target_supplier is not None or spec.aims
                    or spec.arrive_with is not None or spec.until is not None):
                # an unknown exit carries through holds until a fixed rotation target
                heading["hasAim"] = True
                heading["differential"] = False
                heading["rotation"]["faceTravel"] = False
                heading["rotation"]["keyframes"] = []
        heading = query({"op": "headings", "legs": headings})["exitHeading"]
        if heading is None:
            return None
        return self._frame_pose(_Pose(last.target.x_m, last.target.y_m, heading), current)

    def origin_alliance(self, origin: Alliance) -> "Composer":
        """declare the alliance frame this routine was authored in, the frame its
        coordinates are read in, and the only thing mirroring needs to know.

        ``BLUE``/``RED`` means the routine is authored for that alliance and
        mirrors when the runtime alliance is the other one. The runtime alliance
        is read when the route is built: on the robot loop while disabled, as
        the selected auto is planned ahead, or else as the route starts. A route
        planned ahead for one alliance is planned again if the answer changes
        before it starts. It comes from the ``is_red_alliance`` check given to
        ``Tempo.configure``, or the Driver Station without one. ``NEUTRAL``
        means the routine is frame-agnostic and never mirrors.

        :param origin: the alliance the coordinates are authored for, or
            ``Alliance.NEUTRAL`` to never mirror

        :returns: this Composer, for chaining
        """
        self._ensure_authorable()
        self._origin_alliance = _require_not_none(origin, "origin alliance")
        self._runtime_alliance_supplier = (
            _live_alliance
            if origin in (Alliance.BLUE, Alliance.RED)
            else None
        )
        self._flip_source_identity = (
            _DRIVER_STATION_FLIP_SOURCE
            if self._runtime_alliance_supplier is not None
            else _NO_FLIP_SOURCE
        )
        return self

    def finally_do(self, action: Callable[[], Any]) -> "Composer":
        """run ``action`` once as this route ends, however it ends: it
        arrived, it was interrupted, a leg gave up and the route ran out, or
        the auto holding it ended. Several run in the order written, after the
        route's last ``run_after``. It belongs to the whole route, wherever it
        is written.

        :param action: the action to run once as the route ends

        :returns: this Composer, for chaining
        """
        self._ensure_authorable()
        if action is None:
            raise ValueError("[Tempo] a run's command is required here; got none")
        if not callable(action):
            raise TypeError("[Tempo] .finally_do(...) takes a callable; got "
                            + type(action).__name__)
        self._finally.append(action)
        return self

    @classmethod
    def named(cls, name: str) -> "NamedBuilder":
        """name an auto before its start: ``Composer.named("Taxi").start_at(START)``.

        The builder's start methods register the route with ``TempoAutos``;
        its command carries the name. Blank and None names are refused.
        Another auto under the same name is compared once both definitions
        are complete.

        :param name: the auto's name; not blank

        :returns: a builder that takes the route's start pose or first target
        """
        return NamedBuilder(cls, name)

    def reset_odometry(self, reset: bool = True) -> "Composer":
        """configure whether the runtime resets odometry to the authored start.

        :param reset: whether to reset odometry to the authored start pose as the route
            starts. Defaults to ``True``; a route does not reset it unless this is
            called

        :returns: this Composer, for chaining
        """
        self._ensure_authorable()
        self._reset_odometry = bool(reset)
        return self

    def preplan_ahead(self, n: int) -> "Composer":
        """keep up to ``n`` future planning units ready while driving, for this
        route only: an inline override of the config-level default
        (``PlanningConfigs.preplan_ahead(n)``, which itself defaults to 2).

        :param n: how many future planning units to keep ready; negative values clamp to
            zero

        :returns: this Composer, for chaining
        """
        self._ensure_authorable()
        self._preplan_ahead = max(0, int(n))
        return self

    # Speed and limits apply to the next leg and persist until changed. Control,
    # gains, replanning, curve, extension and arrival also update the open leg.
    # Hooks, rotation and aim targets, routing and give_up_after apply to the
    # open leg only.
    def control(self, value: Any) -> "Composer":
        """which control law drives the path. Sticky: applies from here until
        changed. See :class:`~tempo.control_law.Control`.

        :param value: the control law that drives the path

        :returns: this Composer, for chaining
        """
        self._ensure_authorable()
        _require_not_none(value, "control")
        self._defaults.follow = value
        if self._open_leg is not None:
            self._open_leg.values.follow = value
        return self

    def gains(self, gains_or_translation: Any, rotation: Any = None) -> "Composer":
        """tracking gains. Sticky: apply from here until changed. ``None``
        returns to the global gains.

        :param gains_or_translation: the tracking gains, a ``FollowerGains``, or
            ``None`` for the global gains; or the translation PID gains, with
            ``rotation``
        :param rotation: the rotation PID gains, after translation gains

        :returns: this Composer, for chaining
        """
        self._ensure_authorable()
        gains = (FollowerGains(gains_or_translation, rotation)
                 if rotation is not None else gains_or_translation)
        self._defaults.gains = gains
        if self._open_leg is not None:
            self._open_leg.values.gains = gains
        return self

    def replanning(self, settings: Optional[Any]) -> "Composer":
        """replanning policy. Sticky: applies from here until changed. Accepts
        a :class:`~tempo.config.ReplanningConfigs`, copied, or raw
        :class:`~tempo.types.ReplanSettings`. A callable in the config is read
        when the route is built, and the built route keeps that value. A
        setting the config leaves out follows the robot's config each time the
        route is built.

        :param settings: a ``ReplanningConfigs``, raw ``ReplanSettings``, or
            ``None`` for the global policy

        :returns: this Composer, for chaining
        """
        self._ensure_authorable()
        from .config import ReplanningConfigs
        # a config is kept, not flattened: its Sensitivity scale and its unnamed
        # knobs only mean something against the robot's built config, which may not
        # exist yet at authoring time. Resolved at freeze (_prepare_definition).
        config = settings._copy() if isinstance(settings, ReplanningConfigs) else None
        if config is not None:
            settings = config._unread_settings()
        self._defaults.replan = settings
        self._defaults.replan_config = config
        if self._open_leg is not None:
            self._open_leg.values.replan = settings
            self._open_leg.values.replan_config = config
        return self

    def no_replanning(self) -> "Composer":
        """never reroute from here on: each planned route is followed to its end. Sticky.

        :returns: this Composer, for chaining
        """
        return self.replanning(ReplanSettings.defaults().disabled())

    def curve(self, style: Any) -> "Composer":
        """how the path through targets is smoothed. Sticky: applies from here
        until changed.

        :param style: how the path through targets is shaped, a
            :class:`~tempo.curve_style.CurveStyle`

        :returns: this Composer, for chaining
        """
        self._ensure_authorable()
        _require_not_none(style, "curve style")
        self._defaults.curve = style
        if self._open_leg is not None:
            self._open_leg.values.curve = style
        return self

    def extension(self, extension: RobotExtension) -> "Composer":
        """what the robot sticks out past its frame. Sticky: applies from here
        until changed.

        :param extension: what the robot sticks out past its frame

        :returns: this Composer, for chaining
        """
        self._ensure_authorable()
        _require_not_none(extension, "extension")
        self._defaults.extension = extension
        if self._open_leg is not None:
            self._open_leg.values.extension = extension
        return self

    def _close_open_leg(self) -> None:
        """Commit the open leg, if any. Called by the next to(...) and by freezing."""
        if self._open_leg is None:
            return
        draft = self._open_leg
        self._open_leg = None
        self._commit(draft)

    def _direct_draft(self) -> _SegmentDraft:
        self._ensure_authorable()
        if self._open_leg is None:
            raise RuntimeError(
                "leg options follow the leg they apply to; write .to(target) first,"
                " then the options for that leg"
            )
        return self._open_leg

    def arrival(self, arrival: Any) -> "Composer":
        """what happens on arrival at leg targets: one option, named values,
        used like :class:`~tempo.speed.Speed`. Sticky: applies to the leg it
        follows and every leg after, until changed.

        ::

            .to(PICKUP).arrival(Arrival.STOP)   # stop at PICKUP (and each later target)
            .to(HUB).arrival(Arrival.THROUGH)   # back to driving through
            .arrival(Arrival.through(0.9))      # explicit carry fraction
            .arrival(Arrival.pause(1.0))        # stop and hold

        :param arrival: what the robot does at each target, an
            :class:`~tempo.arrival.Arrival`

        :returns: this Composer, for chaining
        """
        self._ensure_authorable()
        _require_not_none(arrival, "arrival")
        junction = arrival._junction
        self._defaults.junction = junction
        if self._open_leg is not None:
            self._open_leg_exit_junction = junction
        return self

    def _junction(self, junction: Any) -> "Composer":
        """internal: raw junction override (merged-group tests)."""
        self._ensure_authorable()
        _require_not_none(junction, "junction")
        self._defaults.junction = junction
        if self._open_leg is not None:
            self._open_leg.values.junction = junction
        return self

    def run_before(self, command: Any = _native_hooks._MISSING, *,
                   wait_until: Any = None,
                   requirements: Any = None) -> "Composer":
        """run ``command`` before this leg starts driving, and wait for it,
        after the leg's ``run_before`` hooks written before it end. A plain
        callable is an action and runs once, even one that returns a bool;
        ``wait_until=check`` holds the robot still until ``check()`` returns
        true. A drive-free Setlist runs its steps in place::

            .run_before(intake.deploy)                  # once, then the leg drives
            .run_before(wait_until=shooter.at_speed)    # hold until it is true

        A callable that returns a command is a factory: the hook runs the
        command it made. One annotated to return a command is made once as the
        auto freezes, and the auto holds what that command requires; for any
        other, declare the subsystems its command requires with
        ``requirements=[...]``. A made command that requires the drivetrain or
        a subsystem the hook does not hold ends the auto. Every hook method
        takes ``requirements=`` alike.

        :param command: the command to run: a commands2 ``Command``, a plain callable
            run once, a callable that returns a command, or a Setlist that does not
            drive
        :param wait_until: polled each loop in place of a command; the robot holds still
            until it returns true
        :param requirements: the subsystems the command a factory makes requires

        :returns: this Composer, for chaining
        """
        hook = _native_hooks.waiting_hook("run_before", command, wait_until, requirements)
        self._direct_draft().run_before.append(hook); return self

    def run_after(self, command: Any = _native_hooks._MISSING, *,
                  wait_until: Any = None,
                  requirements: Any = None) -> "Composer":
        """run ``command`` once this leg reaches its target, and wait for it.
        Several run one after another in the order written, with any
        :meth:`wait_until` among them. A plain callable is an action and runs
        once; ``wait_until=check`` holds the robot still until ``check()``
        returns true. A drive-free Setlist runs its steps in place
        (``.to(HUB).run_after(SHOT)``). A leg that gives up or stalls short of
        its target skips its ``run_after`` hooks; :meth:`run_on_failure` covers
        that ending.

        :param command: the command to run: a commands2 ``Command``, a plain callable
            run once, a callable that returns a command, or a Setlist that does not
            drive
        :param wait_until: polled each loop in place of a command; the robot holds still
            until it returns true
        :param requirements: the subsystems the command a factory makes requires

        :returns: this Composer, for chaining
        """
        hook = _native_hooks.waiting_hook("run_after", command, wait_until, requirements)
        self._direct_draft().run_after.append(hook); return self

    def wait_until(self, check: Any, timeout: Any = None) -> "Composer":
        """once this leg reaches its target, hold the robot still until
        ``check()`` returns true, in order with this leg's ``run_after``
        hooks; with ``timeout`` (seconds), until it returns true or that much
        time has passed, whichever comes first. Running out of time is not a
        failure: the route goes on.

        :param check: polled each loop; the robot holds still until it returns true
        :param timeout: the longest to wait, in seconds, or ``None`` to wait on
            ``check`` alone

        :returns: this Composer, for chaining
        """
        self._direct_draft().run_after.append(
            _native_hooks.until(check, timeout, "wait_until"))
        return self

    def run_while(self, condition: Any, command: Any, on_end: Any = None) -> "Composer":
        """run ``command`` while ``condition`` holds, from the start of the
        drive to this waypoint until the route ends::

            .run_while(Condition.near(HUB, 2.0), shooter.spin_up())
            .run_while(Condition.inside("allianceZone"), lambda: ss.set_goal(SHOOT),
                       lambda: ss.set_goal(IDLE))

        The command starts on the loop the condition comes to hold and is
        interrupted on the loop it stops holding or when the route ends,
        however it ends; it starts again each time the condition comes to hold
        again. One that finishes on its own waits for the next time. A plain
        callable runs each time the condition comes to hold, and ``on_end``
        each time it stops holding or the route ends while it holds. A
        drive-free Setlist runs its steps in place. The condition is a state:
        ``Condition.near``, ``inside``, ``match_time``, ``when`` or a
        combination of them.

        :param condition: the state to watch, from the start of this leg to the end of
            the route
        :param command: the command to run while it holds, a plain callable run each
            time it comes to hold, or a Setlist that does not drive
        :param on_end: with a plain callable, run each time ``condition`` stops holding,
            and as the route ends while it holds

        :returns: this Composer, for chaining
        """
        from .condition import Condition
        self._ensure_authorable()
        watched = Condition._while_holds(condition)
        hook = _native_hooks.while_hook(command, on_end)
        _require_known_trigger_element(condition)
        self._direct_draft().timed_triggers.append(TimedTrigger(
            hook, 0.0, TimedTrigger.TimingMode.CONDITION, 0, None, watched))
        return self

    def arrive_with(self, command: Any, *args: Any, requirements: Any = None) -> "Composer":
        """hand this waypoint's arrival to ``command``, the team's own
        drivetrain command such as a vision align. Tempo drives the leg until
        it would arrive, then stops commanding the drivetrain and runs
        ``command``; when it ends, the robot has arrived. The waypoint's
        ``run_after`` commands run next, and the next leg starts from wherever
        the command left the robot: on the leg Tempo planned from this waypoint
        when the robot stands near it, and planned afresh otherwise.

        After the command ends, Tempo steps from the drivetrain's measured
        speeds within the leg's limits. Without a measured-speed supplier it
        steps from rest; a final leg with no remaining hooks completes after
        one zero tick. Braking from motion left by the arrival command requires
        a finite measured-speed reading.

        ``arrive_with(fraction, command)`` hands over from ``fraction`` of the
        way here, between 0 (leaving the previous waypoint) and 1 (arriving),
        measured as ``Condition.progress`` measures it::

            .to(BRANCH_G).arrive_with(0.85, drive.vision_align(BRANCH_G))

        ``command`` may require the drivetrain; it is the one hook that can. A
        callable that returns a command is a factory; declare what its command
        requires besides the drivetrain with ``requirements=[...]``.
        ``give_up_after`` still ends the leg, interrupting ``command`` and
        running ``run_on_failure``, and ``end_when`` ends it too. Tempo's stall
        check does not judge the leg while ``command`` drives.

        :param command: the drivetrain command that performs the arrival, or a callable
            that returns one; with a second argument, the fraction
        :param args: in ``arrive_with(fraction, command)``, the command; ``fraction`` is
            how far along the leg the command takes over, 0 (leaving the previous
            waypoint) to 1 (arriving)
        :param requirements: the subsystems the command a factory makes requires besides
            the drivetrain

        :returns: this Composer, for chaining
        """
        draft = self._direct_draft()
        if len(args) > 1:
            raise TypeError("[Tempo] .arrive_with takes a command, or a fraction and a command")
        fraction: Optional[float] = None
        if args:
            fraction, command = command, args[0]
            if isinstance(fraction, bool) or not isinstance(fraction, (int, float)):
                raise TypeError("[Tempo] arrive_with's fraction must be a number; got "
                                + type(fraction).__name__)
            fraction = float(fraction)
            if not 0.0 <= fraction <= 1.0:
                raise ValueError("[Tempo] arriveWith's fraction must be between 0 and 1;"
                                 f" got {fraction!r}")
        if command is None:
            raise ValueError("[Tempo] arriveWith needs a command; got none")
        if draft.arrive_with is not None:
            raise RuntimeError(
                "[Tempo] a waypoint takes one arriveWith command; this one already has one")
        draft.arrive_with = _native_hooks.hook(command, "arrive_with", requirements)
        draft.arrive_with_fraction = fraction
        return self

    def give_up_after(self, duration_s: float) -> "Composer":
        """Give up on this leg after ``duration_s`` and move on.

        :param duration_s: how long the leg may drive before it gives up, in seconds;
            positive

        :returns: this Composer, for chaining
        """
        self._direct_draft().timeout_s = _require_positive(duration_s, "give_up_after")
        return self

    def end_when(self, trigger: Any) -> "Composer":
        """end this leg early when ``trigger`` goes true.

        :param trigger: polled each loop; the leg ends when it returns true

        :returns: this Composer, for chaining
        """
        if not callable(trigger):
            raise TypeError("end_when trigger must be callable")
        self._direct_draft().until = trigger; return self

    def run_on_failure(self, fallback: Any, *, requirements: Any = None) -> "Composer":
        """end this leg and run ``fallback`` if the robot stalls, or if the
        leg outlives a :meth:`give_up_after` deadline set on it. A stall is a
        robot commanded above 0.15 m/s that closes less than 5 cm on its path
        for 0.75 s. The route continues with the next leg once the fallback has
        started; the fallback runs on inside the auto after the route ends.

        :param fallback: the fallback: a commands2 ``Command``, a plain callable run
            once, or a callable that returns a command
        :param requirements: the subsystems the command a factory makes requires

        :returns: this Composer, for chaining
        """
        self._ensure_authorable()
        draft = self._direct_draft()
        # the deadline is stated once, by give_up_after; without one, only a
        # stall fires the fallback.
        draft.fail_case_timeout_s = draft.timeout_s
        draft.fail_case_fallback = _native_hooks.hook(
            _require_not_none(fallback, "fallback"), "run_on_failure", requirements)
        return self

    def arrive_within(self, translation_m: float, rotation_rad: float) -> "Composer":
        """how close counts as arrived, for this leg only.

        :param translation_m: distance from the waypoint that counts as arrived, in
            meters; non-negative
        :param rotation_rad: heading error that counts as arrived, in radians;
            non-negative

        :returns: this Composer, for chaining
        """
        translation_m, rotation_rad = float(translation_m), float(rotation_rad)
        if (not math.isfinite(translation_m) or translation_m < 0
                or not math.isfinite(rotation_rad) or rotation_rad < 0):
            raise ValueError("tolerances must be finite and non-negative")
        draft = self._direct_draft()
        draft.translation_tolerance_m = translation_m
        draft.rotation_tolerance_rad = rotation_rad
        return self

    def speed(self, level: Any) -> "Composer":
        """Hardware-derived limits for the next ``to(...)`` and every later leg,
        until changed. The open leg keeps its limits, except the leg a
        :meth:`tempo.Tempo.to` starter opened, which takes them until the
        route's next ``to(...)``: ``Tempo.to(HUB).speed(Speed.HALF)`` drives to
        the hub at half speed. See :class:`~tempo.speed.Speed`. The level is
        resolved again each time Tempo builds the route, so a live speed limit
        in the config reaches it.

        ::

            Composer.start_at(START)
                .speed(Speed.FULL)
                .to(A)
                .speed(Speed.CAREFUL)
                .to(B)

        :param level: the named speed level

        :returns: this Composer, for chaining
        """
        self._ensure_authorable()
        self.limits(_require_not_none(level, "speed level").constraints())
        self._defaults.speed_level = level
        if self._starter_leg_open and self._open_leg is not None:
            self._open_leg.values.speed_level = level
        return self

    def limits(
        self,
        constraints: TrajectoryConstraints | float,
        max_acceleration_mps2: float | None = None,
        max_centripetal_mps2: float | None = None,
        max_angular_velocity_rad_s: float | None = None,
        max_angular_acceleration_rad_s2: float | None = None,
    ) -> "Composer":
        """Set limits for the next ``to(...)`` and every later leg until changed,
        and for the leg a :meth:`tempo.Tempo.to` starter opened until the
        route's next ``to(...)``.

        Accept a ``TrajectoryConstraints`` or three finite positive SI values:
        velocity in m/s, acceleration and centripetal acceleration in m/s^2.
        Optional angular velocity (rad/s) and acceleration (rad/s^2) are finite
        nonnegative caps. Zero inherits the robot cap; positive values lower it.
        The compact form uses zero boundary velocities and no steering-rate cap.
        The leg's plan keeps within them, and the speed Tempo commands stays
        within the velocity. Feedback that makes up a lag or a push may ask for
        more acceleration than these, up to the drivetrain's ceilings: its
        wheel free speed, the motor force at the current limit and wheel grip.
        A velocity, acceleration or centripetal value above the robot's
        ``Speed.FULL`` is lowered to it. The open leg keeps its
        limits, except the leg a
        ``Tempo.to`` starter opened.

        :param constraints: a ``TrajectoryConstraints``, or the maximum velocity in
            meters per second
        :param max_acceleration_mps2: the maximum acceleration, in meters per second
            squared
        :param max_centripetal_mps2: the maximum centripetal acceleration, in meters per
            second squared
        :param max_angular_velocity_rad_s: the maximum chassis angular velocity, in
            radians per second; zero or ``None`` inherits the robot's cap
        :param max_angular_acceleration_rad_s2: the maximum chassis angular
            acceleration, in radians per second squared; zero or ``None`` inherits the
            robot's cap

        :returns: this Composer, for chaining
        """
        self._ensure_authorable()
        _require_not_none(constraints, "constraints")
        if isinstance(constraints, TrajectoryConstraints):
            if any(value is not None for value in (max_acceleration_mps2, max_centripetal_mps2,
                                                  max_angular_velocity_rad_s, max_angular_acceleration_rad_s2)):
                raise TypeError("limits expects a TrajectoryConstraints or three/five SI values")
        else:
            if max_acceleration_mps2 is None or max_centripetal_mps2 is None:
                raise TypeError("limits expects a TrajectoryConstraints or three SI values")
            constraints = TrajectoryConstraints(
                constraints, max_acceleration_mps2, max_centripetal_mps2,
                max_angular_velocity_rad_s=(0.0 if max_angular_velocity_rad_s is None
                                            else max_angular_velocity_rad_s),
                max_angular_acceleration_rad_s2=(0.0 if max_angular_acceleration_rad_s2 is None
                                                 else max_angular_acceleration_rad_s2))
        for name in ("max_velocity_mps", "max_acceleration_mps2", "max_centripetal_mps2"):
            value = getattr(constraints, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"[Tempo] {name} must be finite and positive; got {value}")
        for name in ("start_velocity_mps", "end_velocity_mps", "max_steer_rate_radps",
                     "max_angular_velocity_rad_s", "max_angular_acceleration_rad_s2"):
            value = getattr(constraints, name)
            if not math.isfinite(value) or value < 0:
                raise ValueError(f"[Tempo] {name} must be finite and non-negative; got {value}")
        self._defaults.constraints = constraints
        self._defaults.speed_level = None
        if self._starter_leg_open and self._open_leg is not None:
            self._open_leg.values.constraints = constraints
            self._open_leg.values.speed_level = None
        return self

    def avoid(self, region: Any) -> "Composer":
        """keep the planned path out of ``region``, for the whole route.

        :param region: the area to keep the planned path out of

        :returns: this Composer, for chaining
        """
        self._ensure_authorable()
        self._custom_avoid_zones.append(
            _require_not_none(region, "region").as_avoid_zone())
        return self

    def allow(self, zone: Any) -> "Composer":
        """Re-enable a pack avoid zone this route had turned off.

        :param zone: the pack avoid zone to turn back on

        :returns: this Composer, for chaining
        """
        return self._avoid_mask_op(_require_not_none(zone, "zone").id, True)

    def ignore(self, zone: Any) -> "Composer":
        """Turn off a pack avoid zone for this route.

        :param zone: the pack avoid zone to turn off

        :returns: this Composer, for chaining
        """
        return self._avoid_mask_op(_require_not_none(zone, "zone").id, False)

    def _avoid_mask_op(self, id_str: str, enable: bool) -> "Composer":
        self._ensure_authorable()
        _warn_unknown_avoid_zone(id_str, "allow" if enable else "ignore")

        def operation(mask: int) -> int:
            from .tempo_facade import Tempo
            zone = Tempo.pack()._avoid_zone_mask(id_str)
            return mask | zone if enable else mask & ~zone

        self._pending_avoid_mask_ops.append(operation)
        return self

    def run(self, at: Any, *command: Any, requirements: Any = None) -> "Composer":
        """run a command along this leg, in one of three forms:

        - ``run(fraction, command)`` starts ``command`` once the robot has
          covered ``fraction`` of the leg's path distance, as
          ``run(Condition.progress(fraction), command)``. It runs until it
          finishes or the route ends.
        - ``run(from, to, command)`` is a window: ``command`` starts at
          ``from`` and ends, interrupted, at ``to``, both fractions in
          ``[0, 1]`` with ``from <= to``. A window also ends when the leg ends
          any other way: by arriving, ``give_up_after``, ``end_when`` or a
          timeout. ``run(from, to, on_start, on_end)`` calls two plain
          callables as the window starts and ends.
        - ``run(condition, command)`` starts ``command`` when a
          :class:`~tempo.condition.Condition` fires, the same type rotation
          gates use::

            .run(Condition.progress(0.75), deploy)          # 75% of the path; survives a replan
            .run(Condition.remaining(1.0), raise_arm)       # a meter of path left
            .run(Condition.match_time(5.0), spin_up)        # the auto's clock
            .run(Condition.passed("centerLine"), shoot)     # a named pack element
            .run(Condition.entered("shootingZone"), aim)    # a named zone
            .run(Condition.when(lambda: has_piece()), idx)  # any robot-side predicate
            .run(Condition.near(HUB, 2.0) & Condition.inside("allianceZone"), spin_up)

        A position trigger fires before its waypoint counts as reached: an
        arrival within tolerance fires the ones the robot has not reached. A
        leg that ends without arriving fires none of them. A condition trigger
        belongs to the drive to this waypoint: it fires at most once, the first
        loop its condition holds while the robot drives here; :meth:`run_while`
        watches a state from this drive to the end of the route. A plain
        callable runs once and a returned bool is dropped. A drive-free Setlist
        runs its steps in place (``.run(0.8, SHOT)``).

        ``Condition.always()`` only activates a rotation. Using it here raises
        an error that explains which command trigger to use instead.

        :param at: where the trigger fires, as a fraction of distance along the leg's
            path, 0 to 1; a :class:`~tempo.condition.Condition`; or where a window
            starts
        :param command: the command or plain callable to run; for a window, the end
            fraction first, then the command, or ``on_start`` and ``on_end`` callables
        :param requirements: the subsystems the command a factory makes requires

        :returns: this Composer, for chaining
        """
        from .condition import Condition, Kind

        when, hook, end_fraction = _run_arguments(at, command, requirements)
        when = _require_not_none(when, "condition")
        command = _require_not_none(hook, "command")
        kind = when._kind
        if kind == Kind.PROGRESS:
            draft = self._direct_draft()
            draft.timed_triggers.append(TimedTrigger(
                command, when._value, TimedTrigger.TimingMode.PATH_PROGRESS,
                len(draft.timed_triggers) + 1, end_fraction))
            return self
        if kind == Kind.MATCH_TIME:
            # AUTO_SECONDS is a non-explicit wire mode: it carries no declaration id.
            self._direct_draft().timed_triggers.append(TimedTrigger(
                command, when._value, TimedTrigger.TimingMode.AUTO_SECONDS))
            return self
        if kind == Kind.REMAINING:
            # The core evaluates the distance against the live plan. It is stored in
            # the trigger's value field, which also holds fraction and time thresholds.
            self._direct_draft().timed_triggers.append(TimedTrigger(
                command, when._value, TimedTrigger.TimingMode.CONDITION, 0, None,
                when))
            return self
        if kind in (Kind.PASSED, Kind.ENTERED, Kind.EXITED, Kind.INSIDE, Kind.PREDICATE,
                    Kind.NEAR, Kind.AND, Kind.OR, Kind.NOT):
            _require_known_trigger_element(when)
            self._direct_draft().timed_triggers.append(TimedTrigger(
                command, 0.0, TimedTrigger.TimingMode.CONDITION, 0, None, when))
            return self
        raise ValueError(
            f"Condition.{kind.name} cannot fire a command mid-leg; use"
            " Condition.progress/remaining/match_time/passed/entered/exited/inside/near"
            "/when or a combination here, or run(0, 1, ...) for a command that runs while"
            " the leg drives")

    def rotation_target(self, fraction: float, heading: Any,
                        turn_rate: Optional[float] = None) -> "Composer":
        """Turn to ``heading`` by ``fraction`` of the distance along this leg
        (0 leaving the previous waypoint, 1 arriving). The heading is a float
        in radians or a wpimath ``Rotation2d``; ``turn_rate`` caps the turn in
        rad/s, so the robot can reach the heading later than ``fraction``.
        Several targets on one leg stack in order along the path::

            .to(3.0, 2.0).rotation_target(0.5, math.pi / 2)
            .to(HUB_FACE).rotation_target(0.25, Rotation2d.fromDegrees(90), math.pi)

        A differential drivetrain faces along its path and refuses a rotation
        target when the route is built.

        :param fraction: where the heading is reached, as a fraction of distance along
            the leg's path, 0 to 1
        :param heading: the field-frame heading to face, in radians or a wpimath
            ``Rotation2d``
        :param turn_rate: the turn-rate cap, in radians per second; positive, or
            ``None`` for none

        :returns: this Composer, for chaining
        """
        draft = self._direct_draft()
        at = _number(fraction, "rotation target position")
        if not math.isfinite(at) or not 0.0 <= at <= 1.0:
            raise ValueError(
                "[Tempo] a rotation target's position is a fraction of the way"
                f" along the leg, in [0, 1]; got {_format_number(at)}")
        angle = _heading_value(heading, "rotation target heading")
        if not math.isfinite(angle):
            raise ValueError(
                "[Tempo] a rotation target's heading must be a finite angle; got"
                f" {_format_number(angle)}")
        rate = _require_turn_rate(turn_rate)
        draft.keyframes.append(Keyframe(at, angle, rate))
        draft.has_rotation_target = True
        return self

    def aim_target(self, *args: Any, turn_rate: Optional[float] = None) -> "Composer":
        """Face a field point while driving this leg. The point comes last; what
        comes before it says when the aim holds::

            .aim_target(HUB)                                # the whole drive
            .aim_target(0.5, HUB)                           # from halfway to the end
            .aim_target(0.2, 0.7, HUB)                      # between two fractions
            .aim_target(Condition.entered("zone"), HUB)     # once the condition holds
            .aim_target(lambda: vision.target(), math.pi)   # live target, rate cap

        Fractions are of the distance along the leg. The point is a wpimath
        ``Translation2d``, a ``Pose2d`` (its translation), an ``(x, y)`` pair,
        or a zero-argument callable read each tick that returns a
        point to face, a heading (float radians or ``Rotation2d``), or ``None``
        for no value that tick. Fixed points mirror with the alliance; a
        callable's values are used as returned. A trailing number, or
        ``turn_rate=``, caps the turn in rad/s.

        A condition is either a state or an edge. ``Condition.inside(zone)``
        and ``Condition.when(predicate)`` are states: the aim steers only while
        the condition holds, lets go when it stops holding, and starts again,
        as the most recent aim, when it holds again. ``Condition.entered``,
        ``exited`` and ``passed`` are edges: the aim starts at the event and
        holds to the end of the leg. ``Condition.always()`` holds from the
        start.

        A whole-drive aim replaces an earlier whole-drive aim on the leg and its
        end heading. When several aims hold at once, the most recently started
        one steers; a window ends at its second fraction and the heading
        returns to the aim before it. A change of aim never steps the heading:
        it turns at the incoming aim's rate cap, else the outgoing one's, else
        the robot's angular-velocity limit; it turns in from the planned
        heading when an aim starts, and back to it the same way when the last
        aim lets go or a callable has no value.

        A differential drivetrain faces along its path and refuses an aim
        target when the route is built.

        :param args: when the aim holds (nothing, a start fraction, start and end
            fractions, or a Condition), then the point to face, then an optional
            turn-rate cap in radians per second
        :param turn_rate: the turn-rate cap, in radians per second; positive

        :returns: this Composer, for chaining
        """
        from .condition import Condition

        draft = self._direct_draft()
        parts = list(args)
        if len(parts) >= 2 and _is_number(parts[-1]):
            if turn_rate is not None:
                raise TypeError("aim_target takes one turn rate, last")
            turn_rate = parts.pop()
        if not 1 <= len(parts) <= 3:
            raise TypeError(
                "aim_target takes (point), (fraction, point), (from, to, point) or"
                " (condition, point), each with an optional turn rate last")
        lead, target = parts[:-1], parts[-1]
        # positions first, then the target, then the rate.
        condition = start = end = None
        if len(lead) == 1 and isinstance(lead[0], Condition):
            condition = _require_aim_condition(lead[0])
        elif len(lead) == 1:
            start = _require_aim_position(lead[0])
        elif len(lead) == 2:
            start = _require_aim_position(lead[0])
            end = _require_aim_position(lead[1])
            if not start < end:
                raise ValueError(
                    "[Tempo] an aim target's window must start before it ends; got"
                    f" {_format_number(start)} to {_format_number(end)}")
        if _is_number(target):
            raise TypeError(
                f"aim_target needs a point to face last; got the number {target}")
        aim = _aim_toward(target)
        if condition is not None:
            aim = aim.when(condition)
        elif start is not None:
            aim = aim.from_(start)
            if end is not None and end < 1.0:
                aim = aim.until(end)
        rate = _require_turn_rate(turn_rate)
        if rate is not None:
            aim = aim.turning_at(rate)
        draft.aim(aim)
        draft.has_aim_target = True
        return self

    def rotation_lock(self, position: float) -> "Composer":
        """Hold whatever heading the robot has from ``position`` on this leg, a
        fraction of the leg's path distance from 0 (leaving the previous
        waypoint) to 1 (arriving). The hold lasts across waypoints until a
        :meth:`rotation_key`. Inside it a rotation target, waypoint heading or
        aim is ignored, with a warning; a Lock no Key releases is also
        reported. While locked the planner uses the robot's real footprint, so
        a stretch too narrow to turn in can still be passed::

            .to(4.2, 3.1)
                .rotation_lock(0.4)   # hold heading from 40% of the way here
                .rotation_key(0.7)    # may turn again from 70%

        :param position: where the hold starts, as a fraction of distance along the
            leg's path, 0 to 1

        :returns: this Composer, for chaining
        """
        self._direct_draft().rotation_locks.append(LockMarker(_lock_position(position), False))
        return self

    def rotation_key(self, position: float) -> "Composer":
        """Let the robot turn again from ``position`` on this leg, a fraction of
        the leg's path distance, releasing the :meth:`rotation_lock` in force
        there. A Key with no Lock before it changes nothing.

        :param position: where the robot may turn again, as a fraction of distance along
            the leg's path, 0 to 1

        :returns: this Composer, for chaining
        """
        self._direct_draft().rotation_locks.append(LockMarker(_lock_position(position), True))
        return self

    def facing_travel(self) -> "Composer":
        """Couple heading to the path tangent, as a differential drive always
        does. A rotation target or waypoint heading on this leg takes
        priority: the leg faces its travel until the first one, turns to each
        by its fraction and holds the last.

        :returns: this Composer, for chaining
        """
        self._direct_draft().face_travel = True; return self

    def cross(self, terrain: Any) -> "Composer":
        """Cross ``terrain`` on this leg using its target or crossing depth.

        the terrain id is resolved against the loaded game pack when the
        route is built; an unknown id raises instead of skipping the crossing.

        ::

            .cross(Terrain.named("bumpLeft"))
            .cross(Terrain.named("bumpLeft").crossing_depth(1.0))

        :param terrain: the pack terrain to cross

        :returns: this Composer, for chaining
        """
        from .terrain import Terrain

        _require_not_none(terrain, "terrain")
        if not isinstance(terrain, Terrain):
            raise TypeError(
                f"cross expects Terrain.named(id); got {type(terrain)}")
        terrain._validate_crossing()
        _require_crossable_terrain(terrain.id)
        crossing = terrain if terrain._target is not None else terrain.id
        self._direct_draft().crossings.append((crossing, 2 * terrain._crossing_depth_m))
        return self

    def stay_within(self, value: Any) -> "Composer":
        """keep the planned path inside ``value`` for this leg.

        :param value: the ``Region`` or pack ``Zone`` to keep the planned path inside

        :returns: this Composer, for chaining
        """
        from .region import Region

        draft = self._direct_draft()
        if isinstance(value, (Region.Rectangle, Region.Circle, Region.Square)):
            draft.keep_in.append(value.as_keep_in())
        elif isinstance(value, Zone):
            draft.keep_in.append(self._element_region(value.id, 0.0))
        else:
            raise TypeError(f"stay_within expects a Region or Zone; got {type(value)}")
        return self

    def to(self, target: Any, y: Any = None, heading: Any = None,
           bias: Optional[Bias] = None) -> "Composer":
        """Drive to ``target`` using the current speed or limits defaults.
        Other leg options follow this call; ``.arrival(Arrival.STOP)`` means
        "stop at ``target``". The leg is committed by the next ``to(...)`` or
        by building the route.

        Numeric coordinates mirror the Java overloads: ``to(x, y)`` and
        ``to(x, y, heading)``, where ``heading`` is the heading to arrive at, a
        float in radians or a wpimath ``Rotation2d``. ``to(point, heading)``
        takes the same heading after a point. A pose target arrives at its own
        heading unless one is given.

        A target with no heading (``to(x, y)``, a ``Translation2d``) requires
        none there: Tempo picks the heading that is fastest for the whole
        route. The robot keeps the heading it has when nothing later requires
        one, and otherwise starts turning toward the next waypoint heading or
        rotation target here. A Rotation Lock still holds its stretch. A
        differential drive faces its travel, as on every leg; a mecanum drive
        turns to face its travel, where its wheels are fastest. A differential drivetrain accepts a
        waypoint heading only where it stops: on the route's last leg, on a leg
        with ``arrive_with``, or before a leg that leaves from a stop or a wait;
        elsewhere the route is refused when it is built.

        A trailing :class:`Bias` shapes the curve through the target without
        moving it: ``to(x, y, bias)``, ``to(x, y, heading, bias)``,
        ``to(translation, bias)`` and ``to(pose, bias)``. On the last leg it is
        the direction the robot arrives from.

        A callable target is read once, on the robot loop as the route's
        command starts: ``to(supplier)`` answering a pose drives to its position
        and arrives facing its heading, and one answering a point (a
        ``Translation2d`` or an ``(x, y)`` pair) names no heading.
        The leg then drives to that value as to any fixed waypoint. The value is
        in the field frame the robot drives in, computed from its field-relative
        pose, so it never mirrors. A supplier that answers ``None`` fails the
        start; one that raises fails it the same way, without raising on the
        robot loop.

        :param target: the waypoint: its x coordinate in meters, a wpimath
            ``Translation2d`` or ``Pose2d``, an ``(x, y)`` pair, or a callable answering
            a pose or point, read once as the command starts
        :param y: the waypoint's y coordinate in meters, after a numeric x; after a
            point or pose, the heading to arrive facing or a :class:`Bias`
        :param heading: the heading to arrive facing, in radians or a wpimath
            ``Rotation2d``, after ``x, y``; or a :class:`Bias`
        :param bias: the curve shape through the waypoint

        :returns: this Composer, for chaining
        """
        if target is None:
            raise ValueError(SUPPLIER_MISSING)
        if callable(target):
            if y is not None or heading is not None or bias is not None:
                raise TypeError("a supplied target takes no other argument; a pose"
                                " supplier carries its own heading")
            return self._open_supplied(TargetSupplier(target))
        if isinstance(target, (int, float)) and not isinstance(target, bool):
            if not _is_number(y):
                raise TypeError(
                    f"to(x, y) needs a numeric y second; got {type(y)}")
            if isinstance(heading, Bias):
                if bias is not None:
                    raise TypeError("to(x, y, heading, bias) takes one bias, last")
                heading, bias = None, heading
            end_heading = None if heading is None else _end_heading(heading)
            return self._open(_Point(float(target), float(y)), end_heading, bias)
        if heading is not None:
            raise TypeError(
                "the three-argument form is to(x, y, heading); a point or"
                " pose target carries its own heading")
        if isinstance(y, Bias):
            if bias is not None:
                raise TypeError("to(target, bias) takes one bias, last")
            y, bias = None, y
        point, pose_heading = _point_and_heading(target)
        if y is not None:
            pose_heading = _end_heading(y)
        return self._open(point, pose_heading, bias)

    def _open(self, point: _Point, end_heading: Optional[float],
              bias: Optional[Bias]) -> "Composer":
        """open a leg to ``point`` that arrives at ``end_heading`` when one is given."""
        if bias is not None and not isinstance(bias, Bias):
            raise TypeError(f"the last argument of to(...) is a Bias; got {type(bias)}")
        self._ensure_authorable()
        # validated before the leg opens, so a rejected target does not leave a
        # half-authored leg behind for the next to(...) to commit.
        _require_on_field(point.x_m, point.y_m, "target")
        if end_heading is not None and not math.isfinite(end_heading):
            # tests/fixtures/api/setlistTo.json, messages.heading
            raise ValueError("[Tempo] a waypoint heading must be a finite angle; got "
                             + _format_number(end_heading))
        self._close_open_leg()
        draft = _SegmentDraft(point, replace(self._defaults))
        if self._open_leg_exit_junction is not None:
            # the previous leg said how to leave it; this leg records how it was entered.
            draft.values.junction = self._open_leg_exit_junction
            self._open_leg_exit_junction = None
        if end_heading is not None: draft.set_static_end(end_heading)
        draft.bias = bias
        self._open_leg = draft
        self._note_leg_opened()
        return self

    def _open_supplied(self, supplier: TargetSupplier) -> "Composer":
        """open a leg to the target ``supplier`` answers as a run starts."""
        self._ensure_authorable()
        self._close_open_leg()
        draft = _SegmentDraft(_Point(math.nan, math.nan), replace(self._defaults))
        draft.target_supplier = supplier
        if self._open_leg_exit_junction is not None:
            draft.values.junction = self._open_leg_exit_junction
            self._open_leg_exit_junction = None
        self._open_leg = draft
        self._note_leg_opened()
        return self

    def _note_leg_opened(self) -> None:
        """the first leg a startless route opens is its starter's; any later one is not."""
        self._starter_leg_open = self._starter_leg_pending
        self._starter_leg_pending = False

    def _new_runtime_for_testing(self) -> "TempoAuto":
        return self._new_runtime(self._freeze())

    @staticmethod
    def _new_runtime(definition: Mapping[str, Any], fallback_alliance: Optional[Alliance] = None) -> "TempoAuto":
        from .tempo_auto import TempoAuto

        source = definition["runtime_alliance_supplier"]
        if source is not None and fallback_alliance is not None:
            def runtime_source():
                live = source()
                return fallback_alliance if live is None or live == Alliance.NEUTRAL else live
        else:
            runtime_source = source
        slot = definition.get("route_slot")
        legs = Composer._copy_segments(definition["segments"])
        levels_from = _levels_read(legs, definition["speed_levels"])
        auto = TempoAuto(
            start_pose=definition["start_pose"], origin_alliance=definition["origin_alliance"],
            start_bias=definition.get("start_bias"),
            runtime_alliance_supplier=runtime_source,
            reset_odometry=definition["reset_odometry"],
            tree_layout=definition["tree_layout"],
            segments=legs,
            avoid_zone_mask=definition["avoid_mask"], custom_avoid_zones=list(definition["custom_avoid_zones"]),
        )
        auto._levels_from = levels_from
        auto.set_preplan_ahead(definition["preplan_ahead"])
        auto._connector_route = definition.get("connector_route")
        auto._speed_levels = tuple(definition["speed_levels"])
        auto._leg_replanning = definition.get("leg_replanning", ())
        if (definition["start_pose"] is not None and auto._connector_route is None
                and not definition.get("reads_targets_at_start")):
            auto._route_slot = slot
        return auto

    @staticmethod
    def _copy_segments(segments: Sequence[SegmentSpec]) -> List[SegmentSpec]:
        return [replace(s, run_before=list(s.run_before), run_during=list(s.run_during), run_after=list(s.run_after), timed_triggers=list(s.timed_triggers), keep_in=list(s.keep_in), aims=list(s.aims), crossings=list(s.crossings)) for s in segments]

    def _resolve_leg_replanning(
            self, specs: List[SegmentSpec]) -> Tuple[List[SegmentSpec], Tuple[Any, ...]]:
        """Fold each leg's authored replanning config into the settings the runtime
        uses, once the robot's built config is knowable, and return the legs with
        what each config states, which a later build resolves against the robot's
        config as it then stands.

        a Sensitivity is a multiplier on that robot's derived threshold, so until
        this runs a per-leg ``drift(Sensitivity.HIGH)`` carries the default record
        and an unapplied multiplier. Legs authored with raw ReplanSettings (including
        ``no_replanning()``) are exact by construction and pass through.
        """
        if not any(c is not None for c in self._replan_configs):
            return specs, ()
        from . import tempo_facade
        from .config import _legs_under
        # legs under one .replanning(...) call share a config, and read its callables once
        read: Dict[int, Any] = {}
        stated: List[Any] = []
        for i in range(len(specs)):
            authored = self._replan_configs[i] if i < len(self._replan_configs) else None
            if authored is not None and id(authored) not in read:
                read[id(authored)] = authored._read_for_leg()
            stated.append(None if authored is None else read[id(authored)])
        robot = tempo_facade.Tempo.config().replan_settings
        return list(_legs_under(specs, stated, robot)), tuple(stated)

    def _prepare_definition(self) -> Mapping[str, Any]:
        self._validating = True
        try:
            from . import tempo_facade
            from .extension_inference import infer_segment_extensions
            from .terrain import _crossing_parts
            from . import _ahead
            self._before_ahead = None
            if _ahead.in_step():
                # a step's freeze stays undoable, open leg and all
                self._before_ahead = (
                    self._open_leg, len(self._segments), len(self._replan_configs),
                    len(self._leg_targets), len(self._speed_levels),
                    self._rotation_chain_heading_rad)
                _ahead.preparing(self)
            self._close_open_leg()
            from ._authoring import validate
            validated = validate(self._start_pose, self._starts_at_live_pose,
                                 self._reset_odometry, self._segments, self._leg_targets,
                                 self._start_bias)
            avoid_mask = tempo_facade.Tempo.pack()._default_avoid_mask_value()
            for operation in self._pending_avoid_mask_ops: avoid_mask = operation(avoid_mask)
            from ._tree_slots import TreeSlotLayout
            layout = TreeSlotLayout.build(self._segments)
            for spec in self._segments:
                _prepare_hooks(spec)
            # inference does not mutate what it is handed and the definition
            # takes its own copies below, so the authored specs go in as they
            # are. The legs before inference are kept for a run's own commands
            # to merge into.
            authored, leg_replanning = self._resolve_leg_replanning(list(self._segments))
            inferred = infer_segment_extensions(authored, tempo_facade.Tempo.commands())
            preplan = (self._preplan_ahead if self._preplan_ahead is not None
                       else getattr(tempo_facade.Tempo.config(), "preplan_ahead", 2))
            segments = tuple(self._copy_segments(inferred))
            if self._authoring_id != _INTERNAL_AUTHORING_ID:
                self._warn_limits_above_full(segments)
            from ._route_config import RouteSlot
            return MappingProxyType({"route_slot": RouteSlot(),
                "start_pose": self._start_pose, "start_bias": self._start_bias,
                "origin_alliance": self._origin_alliance,
                "runtime_alliance_supplier": self._runtime_alliance_supplier, "reset_odometry": self._reset_odometry,
                "preplan_ahead": preplan, "segments": segments, "leg_replanning": leg_replanning,
                "tree_layout": layout, "avoid_mask": avoid_mask,
                "custom_avoid_zones": tuple(self._custom_avoid_zones),
                "flip_source_identity": self._flip_source_identity,
                "hooks": _hooks(segments),
                "authored_segments": tuple(self._copy_segments(authored)),
                "speed_levels": tuple(self._speed_levels),
                "starts_at_live_pose": self._starts_at_live_pose,
                # the heading the route ends on as authored, None where the match
                # decides it, resolved once here as Java and C++ resolve it as they
                # freeze: a Setlist compiles each run's tree as the run before it
                # ends, on the robot loop
                "static_exit_heading_rad": validated["exitHeading"],
                # the arrival in force at the last waypoint, which decides
                # whether a Setlist join after the route carries speed
                "exit_junction": self._defaults.junction,
                "finally": tuple(self._finally),
                "reads_targets_at_start": any(
                    spec.target_supplier is not None for spec in segments)})
        finally:
            self._validating = False

    def _warn_limits_above_full(self, legs: Sequence[SegmentSpec]) -> None:
        """one console line, the first time this route freezes, when a leg asks
        for more than the drivetrain's Speed.FULL (``_limits_check``)."""
        if self._limits_checked:
            return
        self._limits_checked = True
        from . import _limits_check
        from .speed import Speed
        from .tempo_facade import Tempo

        full = Speed.FULL.of(Tempo.config())
        limits = [(c.max_velocity_mps, c.max_acceleration_mps2, c.max_centripetal_mps2)
                  for c in (leg.constraints for leg in _at_configured_speeds(
                      list(legs), self._speed_levels))]
        text = _limits_check.line(
            self._auto_name,
            (full.max_velocity_mps, full.max_acceleration_mps2, full.max_centripetal_mps2),
            limits)
        if text is not None:
            import sys
            _console.say(text, file=sys.stderr)

    def _freeze(self) -> Mapping[str, Any]:
        # Freeze WITHOUT importing tempo.wpi: a bare-composer freeze is a
        # one-participant transaction (prepare, then publish), and the wpi
        # layer needs commands2, the core must build runtimes without
        # robotpy. Setlist-driven freezes still run the full transactional
        # machinery in tempo.wpi.setlist, under this same lock.
        from ._freeze_lock import lock

        from . import _ahead
        with lock:
            _ahead.reached(self)
            if self._frozen_definition is not None:
                return self._frozen_definition
            with _ahead.freezing(self):
                definition = self._prepare_definition()
            _ahead.committing([self])
            self._frozen_definition = definition
        from . import _auto_registry
        _auto_registry.frozen(self)
        return definition

    def _undo_freeze_ahead(self) -> None:
        """drop the freeze a step ahead of a pick made (``_ahead``); the
        one-route auto built from it is undone with it, as it contains this
        route."""
        self._frozen_definition = None
        self._restore_before_ahead()

    def _restore_before_ahead(self) -> None:
        """the authoring a step's freeze closed, as it stood: the open leg
        back open and its line about limits not yet printed."""
        before = self._before_ahead
        if before is None:
            return
        self._before_ahead = None
        (self._open_leg, segments, configs, targets, levels,
         self._rotation_chain_heading_rad) = before
        del self._segments[segments:]
        del self._replan_configs[configs:]
        del self._leg_targets[targets:]
        del self._speed_levels[levels:]
        self._limits_checked = False

    def is_frozen(self) -> bool:
        """whether the first use froze the route.

        :returns: true once the route is frozen
        """
        return self._frozen_definition is not None

    def schedule(self) -> None:
        """schedule this route on the command scheduler, as a one-route auto.
        ``cancel()`` cancels it."""
        self._direct_auto().schedule()

    def start(self) -> None:
        """start this route as a one-route auto. Any auto Tempo is running
        ends first, interrupted. Without the command scheduler each
        ``Tempo.update()`` runs one loop of it until it finishes; on a robot
        whose drivetrain is a commands2 subsystem it is scheduled instead."""
        self._direct_auto().start()

    def warmup(self) -> None:
        """build the runtimes and first plans the next ``start()`` runs while
        the robot is disabled, through this route's one-route auto."""
        self._direct_auto().warmup()

    def is_finished(self) -> bool:
        """whether this route's latest run, begun by ``start()`` or
        ``schedule()``, has ended: it finished, was cancelled, or
        ``Tempo.stop()`` ended it.

        :returns: true once the latest run has ended
        """
        auto = self._one_route_auto
        return auto is not None and auto.is_finished()

    def cancel(self) -> None:
        """end this route's latest run, begun by ``start()`` or
        ``schedule()``, interrupted, and cancel the command its latest
        ``schedule()`` scheduled."""
        auto = self._one_route_auto
        if auto is not None:
            auto.cancel()

    def command(self) -> Any:
        """an ordinary command that runs this route, fresh on every initialize,
        named after it: a one-route auto, or a teleop binding such as
        ``driver.a().whileTrue(route.command())``. The first call freezes the
        route.

        :returns: a command that runs this route
        """
        from .wpi.setlist import Setlist
        name = (self._auto_name if self._auto_name is not None
                else f"Route@{self._authoring_id}")
        root = Setlist._unregistered(name).drive(self).command()
        # it starts on what pre-planning warmed for the route's own auto
        return root._warm_from(lambda: self._direct_auto()._warmed_root())

    def _direct_auto(self) -> Auto:
        """the one-route auto ``schedule()`` and ``start()`` run, which never
        registers as an auto and carries this route's name."""
        if self._one_route_auto is None:
            from .wpi.setlist import Setlist
            name = (self._auto_name if self._auto_name is not None
                    else f"Route@{self._authoring_id}")
            self._one_route_auto = Setlist._unregistered(name).drive(self)
        return self._one_route_auto

    def _prepare_setlist_occurrence(self, transaction, legs=(), effects=None):
        """one occurrence of this route for a Setlist: ``(definition,
        runtime_factory)``. ``legs`` (``LegHooks``) merge into copies of their
        legs for this occurrence only, and footprint inference reads
        ``effects`` (``RunEffects``) as well. This Composer does not change;
        every leg ``legs`` names must exist."""
        definition, factory = transaction.prepare_composer(self)
        if not legs and (effects is None or effects.is_empty()):
            return definition, factory
        from ._run_merge import NO_EFFECTS, prepare_segments
        from . import tempo_facade
        merged, layout = prepare_segments(
            definition["authored_segments"], legs, effects or NO_EFFECTS,
            tempo_facade.Tempo.commands())
        segments = tuple(self._copy_segments(merged))
        from ._route_config import RouteSlot
        run = MappingProxyType({**definition, "segments": segments, "tree_layout": layout,
                               "hooks": _hooks(segments), "route_slot": RouteSlot()})
        return run, (lambda fallback=None: self._new_runtime(run, fallback))

    @staticmethod
    def _connector_occurrence(next_definition: Mapping[str, Any], start: _Pose,
                              effects: Any = None):
        """a one-leg route from ``start`` to ``next_definition``'s authored start:
        the connecting drive a Setlist runs when the robot is not at the next
        route's start as it begins. ``start`` is the robot's live pose in the
        next route's frame, so the rotation profile begins at the heading the
        robot has. Planning begins at the live pose.

        it is authored in the next route's origin alliance and frame and plans
        under the same avoid mask and custom avoid zones, at the limits a leg
        with no speed of its own drives at (``Speed.FULL``). Every other leg option
        keeps its default, and the leg ends at rest facing the start heading;
        a differential drive whose next route's first waypoint names no
        heading ends with none required. A heading-only gap is a zero-length leg, which the core
        completes by turning in place. The connector has its own definition, so the next
        route's runtime and segment indices are untouched.

        ``effects`` (``RunEffects``) are the whole-run commands of the run
        this drive connects to: footprint inference counts them on its one
        leg, so it plans with the footprint they give the robot. A whole-run
        ``run`` at a fraction of the drive measures the route's own path, so
        the connector does not fire it; the run's states and run_while are
        watched from the connecting drive on, which carries them.

        returns ``(definition, runtime_factory)``, the pair
        ``prepare_composer`` returns for an authored route.
        """
        from . import _route_config
        from ._route_serializer import authored
        from .tempo_facade import Tempo
        from ._run_merge import prepare_segments
        from ._tree_slots import TreeSlotLayout

        cfg = Tempo.config()
        config = _route_config.config_handle(cfg)
        # what a drive's route reads of the config, in the order it always
        # read it: the angular caps, the footprint, then Speed.FULL
        config.angular()
        radius = cfg.resolved_footprint().circumradius_m
        config.speed(0)
        pack = Tempo.pack()
        route, leg = _route_config.connector(
            _route_config.route_frame(next_definition), config, pack, start, radius,
            _entry_heading_free(next_definition["segments"]))
        arrival = leg[11]
        metadata = SegmentSpec(target=_Point(leg[0], leg[1]),
            constraints=TrajectoryConstraints(
                *(v if math.isfinite(v) else None for v in leg[2:10])),
            rotation=HeadingSpec(leg[10], False,
                [] if math.isnan(arrival) else [Keyframe(1.0, arrival, None)], [],
                math.isnan(arrival)),
            curve_style=CurveStyle.SMOOTH)
        segments = [metadata]
        layout = None
        if effects is not None:
            effects = replace(effects, drive_triggers=effects.connector_triggers, connector_triggers=())
            if not effects.is_empty():
                segments, layout = prepare_segments(segments, (), effects, Tempo.commands())
                # the merged leg, as authored; a differential one with no
                # track width of its own takes the configured one, which
                # must exist
                follow = segments[0].follow_mode
                if (follow.resolved_base is Control.Base.DIFFERENTIAL and follow.track_m <= 0.0
                        and cfg.track_width_m <= 0.0):
                    raise ValueError(
                        "Control.standard() needs a differential drivetrain configured"
                        " with TempoConfig.with_tank(...), or an explicit track width")
                route = _route_config.read_route(authored(
                    start, next_definition["origin_alliance"], segments, (),
                    next_definition["avoid_mask"], list(next_definition["custom_avoid_zones"]),
                    next_definition["preplan_ahead"]))
        # a connecting drive ends on the next route's start heading, not on the
        # heading that route ends on
        definition = MappingProxyType({**{key: value for key, value in next_definition.items()
                                          if key != "static_exit_heading_rad"},
                                       "route_slot": None,
            "start_pose": start, "start_bias": None,
            "reset_odometry": False,
            "segments": tuple(segments), "leg_replanning": (),
            "authored_segments": (metadata,), "speed_levels": (),
            "tree_layout": layout if layout is not None else TreeSlotLayout.build(segments),
            "starts_at_live_pose": False, "reads_targets_at_start": False, "finally": (),
            "hooks": _hooks(segments),
            "connector_route": (config.drive_reading(), route)})

        def runtime_factory(fallback=None):
            runtime = Composer._new_runtime(definition, fallback)
            runtime._connector = True
            return runtime
        return definition, runtime_factory

    def _snapshot(self, draft: _SegmentDraft) -> SegmentSpec:
        assert draft.target is not None
        rotation = draft.rotation(self._rotation_chain_heading_rad)
        return SegmentSpec(
            target=draft.target,
            constraints=(draft.values.constraints
                         if draft.values.constraints is not None
                         else Speed.FULL.constraints()),
            rotation=rotation,
            timeout_s=draft.timeout_s,
            run_before=list(draft.run_before),
            run_during=list(draft.run_during),
            run_after=list(draft.run_after),
            timed_triggers=list(draft.timed_triggers),
            fail_case_timeout_s=draft.fail_case_timeout_s,
            fail_case_fallback=draft.fail_case_fallback,
            translation_tolerance_m=draft.translation_tolerance_m,
            rotation_tolerance_rad=draft.rotation_tolerance_rad,
            junction_from_previous=(
                None if not self._segments else draft.values.junction
            ),
            keep_in=list(draft.keep_in),
            follow_mode=draft.values.follow,
            follower_gains=draft.values.gains,
            until=draft.until,
            curve_style=draft.values.curve,
            aims=list(draft.aims),
            extension=draft.values.extension,
            replan_settings=draft.values.replan,
            crossings=list(draft.crossings),
            arrive_with=draft.arrive_with,
            arrive_with_fraction=draft.arrive_with_fraction,
            bias=draft.bias,
            target_supplier=draft.target_supplier,
        )

    def _commit(self, draft: _SegmentDraft) -> None:
        # every public verb guards before mutating, and freeze reaches here with
        # _validating set, so this stays unguarded (Java parity: commit() has no
        # guard either).
        spec = self._snapshot(draft)
        self._segments.append(spec)
        keyframes = spec.rotation.keyframes
        self._replan_configs.append(draft.values.replan_config)
        self._leg_targets.append((draft.has_rotation_target, draft.has_aim_target,
                                  draft.end_angle_rad is not None))
        self._speed_levels.append(Speed.FULL if draft.values.constraints is None
                                  else draft.values.speed_level)
        if keyframes:
            self._rotation_chain_heading_rad = keyframes[-1].angle_rad

    @staticmethod
    def _element_region(id_str: str, margin: float) -> Any:
        from . import tempo_facade

        bounds = tempo_facade.Tempo.pack()._element_bounds(id_str)
        if bounds is None:
            raise TempoException(f"no field element named '{id_str}' in the game pack")
        return KeepIn.rectangle(
            bounds[0] - margin,
            bounds[1] - margin,
            bounds[2] + margin,
            bounds[3] + margin,
        )


class NamedBuilder:
    """A name awaiting a start pose or a point-to-point target."""

    __slots__ = ("_composer_type", "_name")

    def __init__(self, composer_type: type[Composer], name: str) -> None:
        """the builder :meth:`Composer.named` returns.

        :param composer_type: the Composer class the routes are made from
        :param name: the auto's name; not blank
        """
        from . import _auto_registry
        self._name = _auto_registry._require_name(name)
        self._composer_type = composer_type

    def _register(self, composer: Composer) -> Composer:
        from . import _auto_registry
        _auto_registry.declared(self._name, composer)
        composer._auto_name = self._name
        return composer

    def start_at(self, pose: "Pose2d | float", y: "Optional[float] | Bias" = None,
                 heading_rad: Optional[float] = None,
                 bias: Optional[Bias] = None) -> Composer:
        """Start the named route at a pose or at (x, y, heading_rad), with an
        optional trailing start :class:`Bias`.

        :param pose: the start pose, a wpimath ``Pose2d`` in the authored field frame;
            or the start x coordinate, in meters
        :param y: the start y coordinate, in meters, before ``heading_rad``; or, after a
            pose, the direction the first leg leaves the start in, a :class:`Bias`
        :param heading_rad: the start heading, in radians
        :param bias: the direction the first leg leaves the start in, from rest

        :returns: the new named route
        """
        return self._register(self._composer_type.start_at(pose, y, heading_rad, bias))

    def to(self, target: Any, y: Any = None, heading: Any = None,
           bias: Optional[Bias] = None) -> Composer:
        """Drive from the live pose using any target form of ``Composer.to``.

        Each call makes a fresh named route. A supplied target is read once
        as the command starts, in the field frame.

        :param target: the waypoint: its x coordinate in meters, a wpimath
            ``Translation2d`` or ``Pose2d``, an ``(x, y)`` pair, or a callable answering
            a pose or point, read once as the command starts
        :param y: the waypoint's y coordinate in meters, after a numeric x; after a
            point or pose, the heading to arrive facing or a :class:`Bias`
        :param heading: the heading to arrive facing, in radians or a wpimath
            ``Rotation2d``, after ``x, y``; or a :class:`Bias`
        :param bias: the curve shape through the waypoint

        :returns: the new named route
        """
        from .tempo_facade import Tempo

        if not Tempo.is_ready():
            raise RuntimeError(
                "[Tempo] no config is applied yet; call Tempo.configure(...) first")
        return self._register(self._composer_type._startless().to(target, y, heading, bias))


def _require_crossable_terrain(terrain_id: str) -> None:
    """Resolve crossable terrain while the loaded pack is available."""
    from .tempo_facade import Tempo
    from ._authoring import query

    if Tempo.is_ready():
        query({"op": "cross", "id": terrain_id}, Tempo.pack())


def _entry_heading_free(segments: Sequence["SegmentSpec"]) -> bool:
    """whether the route's first leg requires no heading: its waypoint names
    none (``to(x, y)``) and no rotation target sits on it."""
    return bool(segments) and segments[0].rotation.free_heading


def _static_exit_heading_rad(segments: Sequence["SegmentSpec"]) -> Optional[float]:
    """Resolve the authored exit heading with the core's Rotation Locks."""
    from ._authoring import query, legs
    return query({"op": "headings", "legs": legs(segments)})["exitHeading"]
