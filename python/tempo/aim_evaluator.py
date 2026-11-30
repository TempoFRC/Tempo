"""
AimEvaluator: per-tick evaluator for a segment's reactive aim targets. Python
port of the Java ``AimEvaluator``.

owned by the Replanner for the active segment; called every tick with the live
robot pose to produce the ``heading_override_rad`` value fed to the native
follower.

The selection and slewing mirror the core's ``AimState`` (rust/core/src/aim.rs)
tick for tick. Each tick it checks every aim's activation. An armed aim stays
armed until its window ends (it retires and never arms again) or, for an aim
that follows a state condition (``inside``, ``when``), until the condition stops
holding (it releases and arms again, as the most recent, when the condition
holds again). Edge conditions (``entered``, ``exited``, ``passed``) and
fractions keep an aim armed to the end of the leg. The most recently armed aim
steers.

A change of steering never steps the heading. A handoff between aims slews at
the incoming aim's cap, else the outgoing aim's cap, else the robot's
angular-velocity limit; when the last aim stops steering, the override slews
back to the planned heading at the outgoing aim's cap or that limit, and
:meth:`override_rad` returns NaN (the plan steers) once it is reached. An aim
that starts while the plan steers (its first activation, a state condition
holding again, a live value returning) slews in from the planned heading at
its cap, else that limit. A live aim with no value this tick slews back to the
planned heading the same way and stays armed. With no planned heading, or no
cap and no limit, the heading is taken at once.

On a mecanum robot the wheels bound the turn. The heading then follows that
command one limited step at a time, as the core's ``AimState::command_limited``
does: from the heading last commanded or, when the plan was steering, from the
planned heading and rate, through the core's own ``tempo_aim_limited_step_v1``.
While a limited heading has not yet returned to the planned heading it keeps
steering there.

An aim armed at a fraction arms once the robot has covered that fraction of the
distance along the planned path, 0 leaving the previous waypoint and 1
arriving, measured by the core from the robot's foot point on the active plan
(``_progress_from`` names the replanner that reads it). After a replan it
reads against the new plan; an aim armed at a fraction stays armed. The auto runtime arms
fractions and retires windows on the same measure, read from the same function.

Activation is either a fraction or a :class:`~tempo.condition.Condition`; only
the leaves ``always``/``when``/``passed``/``entered``/``exited``/``inside`` can
arm a rotation, and ``Composer.aim_target`` rejects the rest at authoring time
so they never reach here.

A supplied target resolves by the type of the value it returns each tick: a
point is faced from the robot's pose, a heading is taken as is, and ``None``
leaves the baked profile in charge for that tick.

Field-event conditions (``passed``/``entered``/``exited``/``inside``) consult the active
game pack. Pack geometry (zones, element bounds) lives in the authored (pack)
frame, but the runtime robot pose and the segment endpoints are in the runtime
frame when the auto is mirrored for the opposite alliance. When ``flip_center``
is set (mirrored run) the query inputs are mirrored back to the pack frame before
consulting the pack, the same bridge ``TempoAuto._flip_keep_in`` uses for
keep-in regions, so the field-event conditions fire correctly on both alliances.

``passed(id)`` arms once the robot's projection onto the segment's straight
line, 0 at ``seg_start`` and 1 at ``seg_end``, reaches the element's
bounding-box center projected onto the same line, the measure a route's
``run(passed(...))`` uses. A route also arms it when its leg arrives. This
evaluator sees no arrival, so it stands in the point where the robot's
projection comes within ``end_tolerance_m`` of the end: an element at or past
the end, or closer to it than ``end_tolerance_m``, arms there.
``Replanner.build`` passes the config's default translation tolerance.
"""

from __future__ import annotations
import ctypes
import math
from typing import Any, List, Optional

from ._native import _fast

from ._aim import Aim
from .condition import Kind as ConditionKind
from ._mirroring import Mirroring
from .types import _wrap_pi
from ._geometry import _Point, _Pose, as_point, as_pose


def _distance(a: _Point, b: _Point) -> float:
    return math.hypot(a.x_m - b.x_m, a.y_m - b.y_m)


def _at_start(pose: _Pose, now_s: float) -> float:
    return 0.0


def _unknown_heading(now_s: float) -> float:
    return math.nan


def _no_turn_limit(now_s: float):
    return None


def _slew(start: float, target: float, rate: float, dt: float):
    """``start`` moved toward ``target`` by at most ``rate * dt``, and whether
    it got there. A rate that is not positive and finite is no limit."""
    if not (rate > 0.0 and math.isfinite(rate)):
        return target, True
    max_step = rate * dt
    error = _wrap_pi(target - start)
    if abs(error) <= max_step:
        return target, True
    return _wrap_pi(start + max(-max_step, min(max_step, error))), False


class AimEvaluator:
    _planned_aims = False
    _fixed_aims_planned = True
    _following_plan = True
    _rotation_tolerance_rad = math.radians(3.0)
    _planned_rate = staticmethod(lambda now_s: 0.0)

    @staticmethod
    def _is_planned(aim):
        return (aim.condition is None or aim.condition.kind is ConditionKind.ALWAYS) and aim.kind in (
            Aim.Kind.HEADING, Aim.Kind.TOWARD_POINT, Aim.Kind.TOWARD_POSE)


    def __init__(
        self,
        aims: List[Aim],
        pack,
        seg_start: Any,
        seg_end: Any,
        flip_center: Optional[Any] = None,
        end_tolerance_m: float = 0.0,
        max_rate_rad_s: float = math.inf,
    ) -> None:
        """the segment's ends and the mirroring center are wpimath
        ``Translation2d`` values or ``(x, y)`` pairs."""
        seg_start = as_point(seg_start, "segment start")
        seg_end = as_point(seg_end, "segment end")
        if flip_center is not None:
            flip_center = as_point(flip_center, "mirroring center")
        self._aims = list(aims)
        self._pack = pack
        self._seg_start = seg_start
        self._seg_end = seg_end
        # Non-None only when the auto is mirrored (opposite alliance). Pack
        # queries mirror their inputs back through this center to reach the
        # authored (pack) frame, pack geometry lives in the authored frame.
        self._flip_center = flip_center
        self._flip_symmetry = pack.symmetry_code() if flip_center is not None else 0
        self._seg_len_m = _distance(seg_start, seg_end)
        # how close to the end the robot's projection stands in for an arrival.
        self._end_tolerance_m = end_tolerance_m

        n = len(self._aims)
        # arm order per aim, 0 while unarmed; the highest order steers.
        self._order = [0] * n
        self._retired = [False] * n
        self._next_order = 1
        self._predicates = tuple(
            (i, aim.condition.predicate) for i, aim in enumerate(self._aims)
            if aim.condition is not None and aim.condition.kind is ConditionKind.PREDICATE
            and aim.condition.predicate is not None)
        self._when = [False] * n
        self._uses_progress = any(
            aim.at_fraction is not None or aim.until_fraction is not None
            for aim in self._aims)
        # the robot's angular-velocity limit; not positive or not finite = none.
        self._max_rate_rad_s = max_rate_rad_s
        # each passed(id) aim's arming threshold, worked out once: the element
        # and the segment are fixed for the evaluator's life.
        self._passed_thresholds: List[Optional[float]] = [
            self._passed_threshold(aim.condition.event_name)
            if aim.condition is not None and aim.condition.kind is ConditionKind.PASSED
            else None
            for aim in self._aims
        ]
        # entered/exited edge tracking, seeded from the pose the plan starts at so
        # an aim armed on entered(zone) arms on the crossing and not on the leg
        # merely beginning inside the zone. Condition.inside(zone) is the leaf for
        # that, and it keeps no state.
        self._was_inside_zone = [False] * n
        if pack is not None and n:
            at = None
            for i, aim in enumerate(self._aims):
                cond = aim.condition
                if cond is None or cond.kind not in (
                    ConditionKind.ENTERED, ConditionKind.EXITED
                ):
                    continue
                if at is None:
                    at = self._pack_frame_point(seg_start)
                self._was_inside_zone[i] = pack.point_in_zone(at, cond.event_name)

        self._last_commanded_rad = math.nan
        self._last_active_idx = -1
        self._last_cap: Optional[float] = None
        self._handoff_rate: Optional[float] = None
        self._last_tick_s = math.nan
        # the plan's own heading at a time, without the override; NaN unknown.
        self._planned = _unknown_heading
        # the wheels' bound on the turn at a time, (rate rad/s, acceleration
        # rad/s^2) or None; none until a mecanum replanner sets it.
        self._turn_limit = _no_turn_limit
        # the turn rate (rad/s) of the last limited command.
        self._last_rate_rad_s = 0.0
        # the limited step's [heading, rate], reused every tick.
        self._step = (ctypes.c_double * 2)()
        # where the robot stands along the drive's planned path, as a fraction
        # of its distance. Read only while an aim waits on from_(fraction).
        self._progress = _at_start

    def _progress_from(self, source) -> None:
        """Read ``from_(fraction)`` progress from ``source(pose, now_s)``, the
        replanner driving this segment. Until set, the robot stands at the
        start of the drive."""
        self._progress = source

    def _planned_from(self, source) -> None:
        """Read the plan's own heading at ``now_s`` from ``source(now_s)``, the
        heading a released or retired aim slews back to. Until set it is
        unknown, and the plan takes over at once."""
        self._planned = source

    def _turn_limit_from(self, source) -> None:
        """Read the turn limit at ``now_s`` from ``source(now_s)``, the
        replanner driving this segment: ``(rate, acceleration)`` or None. Until
        set the turn has no bound beyond the aims' caps and the robot's limit."""
        self._turn_limit = source

    def is_empty(self) -> bool:
        return not self._aims

    # main entry

    def override_rad(self, pose: Any, now_s: float) -> float:
        """the heading override (radians) for this tick from the robot's field
        pose (a wpimath ``Pose2d``), or NaN when no aim is active (use the
        baked deterministic heading)."""
        if not self._aims:
            return float("nan")
        if not isinstance(pose, _Pose):
            pose = as_pose(pose)

        aims = self._aims
        order = self._order
        progress = self._progress(pose, now_s) if self._uses_progress else 0.0
        # each when(...) predicate is read once per tick, as the core reads its
        # answer bits once; arming and releasing both use that one answer.
        when = self._when
        for i, predicate in self._predicates:
            when[i] = bool(predicate())

        # arm newly firing aims, in authoring order; later arms take precedence.
        for i, aim in enumerate(aims):
            if order[i] == 0 and not self._retired[i] and self._fires(aim, i, pose, progress):
                order[i] = self._next_order
                self._next_order += 1
        # a window retires at its end and never arms again.
        for i, aim in enumerate(aims):
            until = aim.until_fraction
            if order[i] > 0 and until is not None and progress >= until:
                order[i] = 0
                self._retired[i] = True
        # a state condition that stops holding releases its aim.
        for i, aim in enumerate(aims):
            if order[i] > 0 and self._holds(aim, i, pose) is False:
                order[i] = 0

        active_idx = -1
        best_order = 0
        for i in range(len(aims)):
            if order[i] > best_order:
                best_order = order[i]
                active_idx = i

        planned = self._planned(now_s)
        if self._planned_aims:
            rate = self._planned_rate(now_s)
            dt = 0.0 if math.isnan(self._last_tick_s) else max(0.0, now_s - self._last_tick_s)
            bound = self._turn_limit(now_s)
            rate_tolerance = math.inf if bound is None else bound[1] * dt
            if (active_idx < 0 or self._fixed_aims_planned and self._is_planned(aims[active_idx])) and (self._following_plan
                    or abs(_wrap_pi(self._last_commanded_rad - planned)) <= self._rotation_tolerance_rad
                    and abs(self._last_rate_rad_s - rate) <= rate_tolerance + 1e-9):
                self._following_plan = True
                self._last_commanded_rad = planned
                self._last_rate_rad_s = rate
                self._last_tick_s = now_s
                self._last_active_idx = active_idx
                self._last_cap = None if active_idx < 0 else aims[active_idx].turn_rate_rad_s
                self._handoff_rate = None
                return math.nan
            self._following_plan = False
        turn_limit = self._turn_limit(now_s)
        if turn_limit is None:
            return self._command(active_idx, pose, now_s, planned)
        # the core's AimState::command_limited.
        previous = self._last_commanded_rad
        dt = 0.0 if math.isnan(self._last_tick_s) else max(0.0, now_s - self._last_tick_s)
        commanded = self._command(active_idx, pose, now_s, planned)
        if math.isnan(previous):
            start, last_rate = planned, 0.0
        else:
            start, last_rate = previous, self._last_rate_rad_s
        target = commanded
        if math.isnan(commanded):
            # the plan steers again once the limited heading reaches it.
            if (math.isnan(start) or math.isnan(planned)
                    or abs(_wrap_pi(planned - start)) <= 1e-9 and abs(last_rate) <= 1e-9):
                self._last_rate_rad_s = 0.0
                return math.nan
            target = planned
        if math.isnan(start):
            self._last_rate_rad_s = 0.0
            return commanded
        step = self._step
        _fast.tempo_aim_limited_step_v1(
            start, target, last_rate, dt, turn_limit[0], turn_limit[1], step)
        self._last_commanded_rad = step[0]
        self._last_rate_rad_s = step[1]
        self._last_tick_s = now_s
        return step[0]

    def _command(self, active_idx: int, pose: _Pose, now_s: float, planned: float) -> float:
        """the heading command for this tick, the core's ``AimState::command``,
        or NaN while the plan steers."""
        dt = 0.0 if math.isnan(self._last_tick_s) else max(0.0, now_s - self._last_tick_s)
        previous = self._last_commanded_rad
        limit = self._max_rate_rad_s
        aims = self._aims
        if active_idx < 0:
            # the last aim stopped steering: slew back to the plan's heading.
            if math.isnan(previous) or math.isnan(planned):
                self._hand_back(now_s)
                return math.nan
            if self._last_active_idx >= 0:
                self._handoff_rate = self._last_cap if self._last_cap is not None else limit
                self._last_active_idx = -1
                self._last_cap = None
            rate = self._handoff_rate if self._handoff_rate is not None else limit
            commanded, reached = _slew(previous, planned, rate, dt)
            if reached:
                self._hand_back(now_s)
                return math.nan
            self._last_commanded_rad = commanded
            self._last_tick_s = now_s
            return commanded

        active = aims[active_idx]
        target = planned if self._planned_aims and self._fixed_aims_planned and self._is_planned(active) else active.resolve_heading_rad(pose)
        cap = active.turn_rate_rad_s
        if cap is not None and not cap > 0.0:
            cap = None
        if target is None:
            # no value this tick: slew back to the plan's heading as a retiring
            # aim does, keeping the aim armed for when its value returns.
            if math.isnan(previous) or math.isnan(planned):
                self._last_tick_s = now_s
                return math.nan
            self._last_active_idx = active_idx
            self._last_cap = cap
            rate = cap if cap is not None else limit
            self._handoff_rate = rate
            commanded, reached = _slew(previous, planned, rate, dt)
            self._last_tick_s = now_s
            if reached:
                self._last_commanded_rad = math.nan
                return math.nan
            self._last_commanded_rad = commanded
            return commanded
        if math.isnan(previous):
            # the plan was steering: start from its heading, at the aim's cap
            # or the robot's limit.
            if math.isnan(planned):
                self._handoff_rate = None
                start = target
            else:
                self._handoff_rate = cap if cap is not None else limit
                start = planned
        else:
            if self._last_active_idx != active_idx:
                self._handoff_rate = (cap if cap is not None
                                      else self._last_cap if self._last_cap is not None
                                      else limit)
            start = previous
        rate = (self._handoff_rate if self._handoff_rate is not None
                else cap if cap is not None else math.inf)
        commanded, reached = _slew(start, target, rate, dt)
        if reached:
            self._handoff_rate = None
        self._last_active_idx = active_idx
        self._last_cap = cap
        self._last_commanded_rad = commanded
        self._last_tick_s = now_s
        return commanded

    def _hand_back(self, now_s: float) -> None:
        self._last_active_idx = -1
        self._last_cap = None
        self._handoff_rate = None
        self._last_commanded_rad = math.nan
        self._last_tick_s = now_s

    def _holds(self, aim: Aim, idx: int, pose: _Pose) -> Optional[bool]:
        """whether the state condition steering ``aim`` holds now: a bool for
        ``inside(zone)`` and ``when(predicate)``, which steer only while they
        hold, and ``None`` for every other activation, which keeps an aim
        armed once it fires."""
        condition = aim.condition
        if condition is None:
            return None
        kind = condition.kind
        if kind is ConditionKind.PREDICATE:
            return self._when[idx]
        if kind is ConditionKind.INSIDE:
            return self._pack is not None and self._pack.point_in_zone(
                self._pack_frame_point(_Point(pose.x_m, pose.y_m)), condition.event_name)
        return None

    # internal

    def _pack_frame_point(self, p: _Point) -> _Point:
        """a runtime-frame point mirrored back into the pack (authored) frame
        when the auto is flipped; pass-through otherwise."""
        if self._flip_center is None:
            return p
        return Mirroring.flip_point(p, self._flip_center, self._flip_symmetry)

    def _fires(self, aim: Aim, idx: int, pose: _Pose, progress: float) -> bool:
        at = aim.at_fraction
        if at is not None:
            return progress >= at

        condition = aim.condition
        if condition is None:
            return True

        kind = condition.kind
        if kind is ConditionKind.ALWAYS:
            return True
        if kind is ConditionKind.PREDICATE:
            return self._when[idx]
        if kind is ConditionKind.ENTERED:
            if self._pack is None:
                return False
            inside = self._pack.point_in_zone(
                self._pack_frame_point(_Point(pose.x_m, pose.y_m)), condition.event_name
            )
            rose = not self._was_inside_zone[idx] and inside
            self._was_inside_zone[idx] = inside
            return rose
        if kind is ConditionKind.INSIDE:
            return self._pack is not None and self._pack.point_in_zone(
                self._pack_frame_point(_Point(pose.x_m, pose.y_m)), condition.event_name
            )
        if kind is ConditionKind.EXITED:
            if self._pack is None:
                return False
            inside = self._pack.point_in_zone(
                self._pack_frame_point(_Point(pose.x_m, pose.y_m)), condition.event_name
            )
            fell = self._was_inside_zone[idx] and not inside
            self._was_inside_zone[idx] = inside
            return fell
        if kind is ConditionKind.PASSED:
            return self._passed_element(idx, pose)
        # a near or a combination is tested by the auto runtime's core inside a
        # route; this evaluator has no core to ask and never arms on one.
        return False

    def _passed_element(self, idx: int, pose: _Pose) -> bool:
        """True once the robot's projection onto the segment axis reaches aim
        ``idx``'s threshold (see :meth:`_passed_threshold`)."""
        threshold = self._passed_thresholds[idx]
        if threshold is None:
            return False
        # a mirror is an isometry, so the robot's projection onto the
        # runtime-frame segment equals its pack-frame one.
        rx = self._seg_end.x_m - self._seg_start.x_m
        ry = self._seg_end.y_m - self._seg_start.y_m
        t_robot = ((pose.x_m - self._seg_start.x_m) * rx
                   + (pose.y_m - self._seg_start.y_m) * ry) / (self._seg_len_m * self._seg_len_m)
        return t_robot >= threshold

    def _passed_threshold(self, element_id: str) -> Optional[float]:
        """the projection onto the segment axis at which passed(element_id)
        arms: the named element's, or the point the end tolerance short of the
        end, whichever comes first. None when there is no element or no axis
        to measure along."""
        if self._pack is None or self._seg_len_m < 1e-9:
            return None
        b = self._pack._element_bounds(element_id)
        if b is None:
            return None
        # Element bounds are in the authored (pack) frame; mirror the segment
        # axis back to that frame so the projection mixes a single frame.
        start = self._pack_frame_point(self._seg_start)
        end = self._pack_frame_point(self._seg_end)
        cx = (b[0] + b[2]) / 2.0
        cy = (b[1] + b[3]) / 2.0
        dx = end.x_m - start.x_m
        dy = end.y_m - start.y_m
        len_sq = self._seg_len_m * self._seg_len_m
        t_elem = ((cx - start.x_m) * dx + (cy - start.y_m) * dy) / len_sq
        # the stand-in for the arrival: the robot's projection within the end
        # tolerance of the end.
        arrived_at = 1.0 - self._end_tolerance_m / self._seg_len_m
        return min(max(t_elem, 0.0), arrived_at)
