"""
the Python shell over the core auto sequencer (``tempo_auto_*``), the twin
of the Java ``NativeAutoRuntime``. Commands never cross the boundary: host
predicates go down as bits each tick, and hooks come back as
``(segment, kind, index)`` references resolved here against the route's own
``SegmentSpec`` lists.
"""

from __future__ import annotations
from . import _console

import array
import ctypes
import math
import operator
import sys
import time
from typing import Any, Callable, List, NamedTuple, Optional, Tuple

from ._native import _fast, _fast_bare, _lib, _lib_bare, last_error
from ._aim import Aim, unusable_supplied_value
from .condition import Kind as ConditionKind
from ._control_session import ControlSession
from .types import TempoException
from ._geometry import _Speeds, _Point, _Pose, point_xy
from ._tree_slots import TreeSlotLayout, TreeSlots

_FIRED_CAP = 64
# room for a few of the core's passed-on-arrival lines; more are read again.
_PASSED_LINES_BYTES = 512
# matches the native pose sampler's maximum output count.
_POSE_SAMPLE_CAP = 65_536
# the flat pose values a runtime keeps a buffer for: the adapter's 250-sample
# path and its 80 samples across eight look-ahead units. A larger request reads
# into a temporary buffer rather than growing every runtime to it.
_RETAINED_POSE_DOUBLES = 3 * 80 * 8

# the slots of the core's status block (tempo_auto_status); every one is the
# value the matching single query returns at that moment.
_STATUS_LEN = 27
# the per-tick slots of tempo_auto_log_v1's frame, and the slots one event takes.
_LOG_FRAME_LEN = 21
LOG_EVENT_LEN = 8
(_S_PHASE, _S_SEGMENT, _S_REPLANS, _S_LAST_REPLAN, _S_REPLAN_FAILED,
 _S_SKIPPED, _S_MISSED, _S_WEDGED, _S_ELAPSED, _S_HAS_EXPECTED, _S_EXPECTED_X,
 _S_EXPECTED_Y, _S_EXPECTED_HEADING, _S_HAS_TARGET, _S_TARGET_X, _S_TARGET_Y,
 _S_HAS_TARGET_HEADING, _S_TARGET_HEADING, _S_PATH_SERIAL, _S_PATH_REVISION,
 _S_AHEAD_HIGH, _S_AHEAD_LOW, _S_HOLDING, _S_AUTO_ELAPSED,
 _S_TARGET_DISTANCE, _S_TICK_X, _S_TICK_Y) = range(_STATUS_LEN)


# the routes whose passed-on-arrival lines were asked for.
_ROUTES_SAID: set = set()


class FlowRequest(NamedTuple):
    """the drive a Setlist route ends moving into: the next route as the core
    holds it, the config its runtime is built under, the through
    ``fraction`` of the arrival in force at the route's last waypoint, whether
    the next route names no start heading, and the join test's inputs as the
    Setlist takes them when the next route starts, whether it compares
    headings and the arrival tolerance (translation m, rotation rad)."""
    fraction: float
    route: Any
    config: Any
    free_heading: bool
    compare_heading: bool
    tolerance: Tuple[float, float]


def _forget_said_routes() -> None:
    """forget which routes have said their lines; for tests that build the
    same route again."""
    _ROUTES_SAID.clear()


def _reentry_cap(segment_count: int) -> int:
    """how many native tick calls one wrapper tick may make before it is
    declared stuck. Each legitimate re-entry starts a strictly later segment,
    so the count is bounded by the route length; the cap sits far above any
    chain of mid-tick transitions a real route can produce."""
    return 4 * segment_count + 16


def _write_supplied(slots: Any, slot: int, value: Any) -> None:
    """one SUPPLIED aim's two slots for this tick, by the type of ``value``: a
    heading writes ``[h, NaN]``, a point ``[x, y]``, and ``None``, a
    non-finite heading or a point with a non-finite coordinate ``[NaN, NaN]``. Mirrors ``supplied_value``
    in ``_aim`` without building a tuple each tick."""
    if value is None:
        slots[slot] = math.nan
        slots[slot + 1] = math.nan
        return
    if isinstance(value, (_Point, _Pose)):
        x = value.x_m
        y = value.y_m
    elif isinstance(value, (int, float)) and not isinstance(value, bool):
        heading = float(value)
        slots[slot] = heading if math.isfinite(heading) else math.nan
        slots[slot + 1] = math.nan
        return
    elif (xy := point_xy(value)) is not None:
        x, y = xy
    elif hasattr(value, "radians"):
        heading = float(value.radians())
        slots[slot] = heading if math.isfinite(heading) else math.nan
        slots[slot + 1] = math.nan
        return
    else:
        raise unusable_supplied_value(value)
    if math.isfinite(x) and math.isfinite(y):
        slots[slot] = x
        slots[slot + 1] = y
    else:
        slots[slot] = math.nan
        slots[slot + 1] = math.nan


class _SegmentTickPlan:
    """what one segment sends down every tick, worked out once.

    A frozen SegmentSpec decides which aims read a supplier and how wide the
    supplier array is, so the tick fills the slots without re-deriving any of
    it. Its when checks are asked through the route's ``TreeSlots``.
    """

    __slots__ = ("heading_suppliers", "point_suppliers", "value_suppliers", "supplied")

    def __init__(self, spec: Any) -> None:
        aims = spec.aims
        self.heading_suppliers = tuple(
            (2 * i, a._angle_supplier)
            for i, a in enumerate(aims) if a.kind is Aim.Kind.SUPPLIED_HEADING)
        self.point_suppliers = tuple(
            (2 * i, a._point_supplier)
            for i, a in enumerate(aims) if a.kind is Aim.Kind.TOWARD_SUPPLIER)
        self.value_suppliers = tuple(
            (2 * i, a._supplier)
            for i, a in enumerate(aims) if a.kind is Aim.Kind.SUPPLIED)
        # one buffer per segment: every slot starts NaN and only a supplier
        # slot is ever written, so the tick rewrites just those.
        self.supplied = None
        if self.heading_suppliers or self.point_suppliers or self.value_suppliers:
            self.supplied = (ctypes.c_double * (2 * len(aims)))()
            for i in range(2 * len(aims)):
                self.supplied[i] = math.nan


# core phases with a leg under way: DRIVING, HANDED_OFF
_LEG_DRIVING_PHASES = (2, 7)


class _TickArgs:
    """the ctypes objects ``tempo_auto_tick_status`` takes for one runtime,
    set in place on each tick and passed without argtypes
    (``_native._lib_bare``)."""

    __slots__ = ("raw", "ptr", "x", "y", "heading", "now", "when", "aim_when")

    def __init__(self, ptr: int) -> None:
        self.raw = ptr
        self.ptr = ctypes.c_void_p(ptr)
        self.x = ctypes.c_double()
        self.y = ctypes.c_double()
        self.heading = ctypes.c_double()
        self.now = ctypes.c_double()
        self.when = ctypes.c_uint64()
        self.aim_when = ctypes.c_uint64()

    def call(self, pose: Any, now_s: float, until: int, when_bits: int, aim_when_bits: int,
             aim_supplied: Any, speeds: Any, fired: Any, status: Any) -> int:
        self.x.value = pose.x_m
        self.y.value = pose.y_m
        self.heading.value = pose.heading_rad
        self.now.value = now_s
        self.when.value = when_bits
        self.aim_when.value = aim_when_bits
        return _lib_bare.tempo_auto_tick_status(
            self.ptr, self.x, self.y, self.heading, self.now, 1 if until else 0,
            self.when, self.aim_when, aim_supplied,
            len(aim_supplied) if aim_supplied is not None else 0,
            speeds, fired, _FIRED_CAP, status, _STATUS_LEN)


class NativeAutoRuntime:
    """Owns one ``tempo_auto_*`` handle. ``create`` returns ``None`` when the
    core rejects the route; the caller has nowhere to fall back to."""

    def __init__(self, ptr: int, segments: List[Any], layout: TreeSlotLayout) -> None:
        self._ptr = ptr
        self._segments = segments
        self._fired: List[Any] = []
        # the arrive_with command the core fired (kind 3) and the wrapper has
        # not taken yet.
        self._fired_arrival: Any = None
        self._speeds3 = (ctypes.c_double * 3)()
        self._out3 = (ctypes.c_double * 3)()
        self._out2 = (ctypes.c_double * 2)()
        self._out1 = (ctypes.c_double * 1)()
        self._control_reference = (ctypes.c_double * 7)()
        self._control_session = ControlSession()
        self._fired_buf = (ctypes.c_uint32 * (3 * _FIRED_CAP))()
        # the tick's own ctypes arguments, made on its first tick
        self._tick_args: Optional[_TickArgs] = None
        self._plans: List[Optional[_SegmentTickPlan]] = [None] * len(segments)
        self._pose_values_buf: Optional[Any] = None
        # the buffers log_zones_raw keeps between calls
        self._zone_sizes = (ctypes.c_uint32 * 2)()
        self._zone_points: Any = None
        self._zone_names: Any = None
        self._closed = False
        # the core's status block: the tick writes it in the same call, and the
        # segment, phase, leg clock, reference pose, target, replan counts,
        # skipped and missed counts and plan keys an adapter reads after it
        # come from here, not from a ctypes call each. Every answer moves only
        # inside tick() or a notify, which drop the block; a read after one
        # asks the core for the whole block again, at the last time it was told.
        self._status = (ctypes.c_double * _STATUS_LEN)()
        self._status_valid = False
        self._status_now: float = 0.0
        self._last_now_s: float = 0.0
        # a successful tick drains the core's fired-hook queue; a notify, a
        # cancel, or a tick that failed or asked for re-entry may leave it
        # holding references until the next drain_fired.
        self._fired_may_be_pending = True
        # Answers belong to this runtime; the frozen route owns the shared layout.
        self._tree_slots = TreeSlots(layout)
        # the exception the last tick fault raised: the core refusing a tick
        # (-1), or a custom controller, output filter or control-session check
        # raising inside one. Java's NativeAutoRuntime latches the same two as
        # its tickFault; anything else a tick raises, such as a robot-code
        # predicate, is not a tick fault.
        self._tick_fault: Optional[BaseException] = None
        # why the run stopped short, latched for the run: a tick fault's
        # message, or a custom controller whose end() raised outside a tick.
        # The first reason stands, so a controller that fails and then raises
        # from the end() its failure calls keeps the failure. Java's
        # TempoAuto.tickFault and C++ TempoAuto::tick_fault hold the same text.
        self._fault_reason: Optional[str] = None
        # the latched fault is a controller's end() raising after the last
        # leg ended without failing, which leaves the run going.
        self._fault_after_last_leg = False
        # the leg that was driving when the fault latched, -1 for none
        self._fault_leg: Optional[int] = None

    @staticmethod
    def adopt(ptr: int, content: Tuple[str, Any], segments: List[Any],
              layout: TreeSlotLayout) -> "NativeAutoRuntime":
        """the shell over ``ptr``, a core runtime built from the serialized
        route ``content[0]`` with the planning ``content[1]``."""
        runtime = NativeAutoRuntime(ptr, segments, layout)
        # a route is built for every run and every warm-up, and says its lines
        # once; the routes that did are kept by content.
        text, planning = content
        key = (hash(text), len(text), planning)
        if key not in _ROUTES_SAID:
            _ROUTES_SAID.add(key)
            for line in runtime.passed_on_arrival_lines():
                _console.say(line, file=sys.stderr)
        return runtime

    def passed_on_arrival_lines(self) -> List[str]:
        """the core's console lines for passed triggers the leg's arrival may
        fire rather than the robot reaching the element; printed once when the
        runtime is built."""
        buffer = ctypes.create_string_buffer(_PASSED_LINES_BYTES)
        length = _lib.tempo_auto_passed_on_arrival_lines(self._ptr, buffer, len(buffer))
        if length <= 0:
            return []
        if length > len(buffer):
            buffer = ctypes.create_string_buffer(length)
            length = _lib.tempo_auto_passed_on_arrival_lines(self._ptr, buffer, len(buffer))
        return buffer.raw[:min(length, len(buffer))].decode("utf-8").split("\n")

    # the tick

    def warm(self) -> bool:
        """cache the first trajectory without entering the sequencer tick.
        Returns whether it is cached: False while a worker negotiates the
        route's junctions, with no first route, or once the auto runs."""
        self._status_valid = False
        cached = _lib.tempo_auto_warm(self._ptr)
        if cached < 0:
            raise TempoException(f"tempo_auto_warm failed: {last_error()}")
        return cached == 1

    def warm_from(self, x_m: float, y_m: float, heading_rad: float, now_s: float) -> int:
        """:meth:`warm` for a disabled robot that reports the pose given, in
        the frame the tick takes, at ``now_s``: the core also plans the first
        leg from where the robot rests. Returns the core's code: bit 1 where
        the first plan is cached, bit 2 where this call asked for a plan from
        the robot's pose, bit 4 where nothing is left to plan for a robot that
        stays at this pose."""
        self._status_valid = False
        code = _lib.tempo_auto_warm_from_v1(self._ptr, x_m, y_m, heading_rad, now_s)
        if code < 0:
            raise TempoException(f"tempo_auto_warm_from_v1 failed: {last_error()}")
        return code

    def warm_later_legs(self) -> bool:
        """ask for the look-ahead plans of the later legs, for a route whose
        first leg plans from the live pose. Returns whether they were asked
        for: False while a worker negotiates the route's junctions, or once
        the auto runs."""
        self._status_valid = False
        asked = _lib.tempo_auto_warm_later_legs_v1(self._ptr)
        if asked < 0:
            raise TempoException(f"tempo_auto_warm_later_legs_v1 failed: {last_error()}")
        return asked == 1

    def warm_no_route(self, legs: int) -> List[Tuple[int, int]]:
        """the planning groups whose warm-up plan found no route, each as its
        first and last leg, in drive order, for a route of ``legs`` legs,
        which bound its groups; empty on a closed or faulted runtime."""
        if self._closed or legs <= 0:
            return []
        out = (ctypes.c_uint32 * (2 * legs))()
        found = _lib.tempo_auto_warm_no_route_v1(self._ptr, out, legs)
        return [(int(out[2 * i]), int(out[2 * i + 1])) for i in range(min(found, legs))]

    def flow_into(self, request: FlowRequest) -> bool:
        """end the route moving into the drive ``request`` names. Returns
        whether the route now ends moving. A next route that does not resolve
        under its config, or a Speed.FULL the drive model cannot give, raises
        what writing the request raised."""
        code = ctypes.c_uint8(0)
        translation, rotation = request.tolerance
        result = _lib.tempo_auto_flow_into_v2(
            self._ptr, request.route.ptr, request.config.ptr, request.fraction,
            1 if request.free_heading else 0, 1 if request.compare_heading else 0,
            translation, rotation, ctypes.byref(code))
        if result < 0:
            # read on this thread, before anything else can overwrite it
            why = last_error()
            if code.value:
                from ._route_config import route_problem
                raise route_problem(code.value, why)
            raise TempoException(f"tempo_auto_flow_into_v1 failed: {why}")
        return result == 1

    def flow_in(self, vx_mps: float, vy_mps: float, omega_rad_s: float) -> bool:
        """start the route's first leg from the robot moving at the
        field-frame velocity and turn rate the route before it left."""
        result = _lib.tempo_auto_flow_in_v1(self._ptr, vx_mps, vy_mps, omega_rad_s)
        if result < 0:
            raise TempoException(f"tempo_auto_flow_in_v1 failed: {last_error()}")
        return result == 1

    def expect_entry(self, state: Tuple[float, ...]) -> bool:
        """plan the first leg ahead from ``state``, the first six values
        :meth:`planned_exit` returns. Returns whether it was asked for."""
        values = (ctypes.c_double * 6)(*state[:6])
        result = _lib.tempo_auto_expect_entry_v1(self._ptr, values)
        if result < 0:
            raise TempoException(f"tempo_auto_expect_entry_v1 failed: {last_error()}")
        return result == 1

    def planned_exit(self) -> Optional[Tuple[float, ...]]:
        """x, y, heading, vx, vy and turn rate where the route's last plan
        hands the robot over, then the last leg's moving handover distance and
        1.0 where the route flows into the next route itself or 0.0 where into
        a drive to its start; None while there is no such plan."""
        out = (ctypes.c_double * 8)()
        result = _lib.tempo_auto_planned_exit_v1(self._ptr, out)
        if result < 0:
            raise TempoException(f"tempo_auto_planned_exit_v1 failed: {last_error()}")
        return tuple(out) if result == 1 else None

    def flowed_out(self) -> Optional[Tuple[float, ...]]:
        """vx, vy, turn rate and the moving handover distance a route that
        ended moving into the next drive left, then 1.0 where it flowed into
        the next route itself or 0.0 where into a drive to its start; or
        None."""
        out = (ctypes.c_double * 5)()
        result = _lib.tempo_auto_flowed_out_v1(self._ptr, out)
        if result < 0:
            raise TempoException(f"tempo_auto_flowed_out_v1 failed: {last_error()}")
        return tuple(out) if result == 1 else None

    def warm_progress(self) -> Optional[Tuple[int, int]]:
        """the plans the warm-up asked for that have landed, and the count it
        asked for; None on a closed or faulted runtime."""
        if self._closed:
            return None
        out = (ctypes.c_uint32 * 2)()
        if _lib.tempo_auto_warm_progress_v1(self._ptr, out) != 0:
            return None
        return int(out[0]), int(out[1])

    def first_plan_source(self) -> int:
        """what the route's first leg drove, as ``tempo_auto_first_plan_source_v1``
        codes it; 0, not yet decided, on a closed runtime."""
        if self._closed:
            return 0
        return max(0, int(_lib.tempo_auto_first_plan_source_v1(self._ptr)))

    def set_log_mask(self, mask: int) -> None:
        """ask the core for exactly the logging items in ``mask``."""
        if not self._closed:
            _lib.tempo_auto_set_log_mask(self._ptr, mask)

    def read_log(self, now_s: float, frame: Any, events: Any, event_cap: int,
                 text: Any, text_cap: int) -> int:
        """the logging frame at ``now_s`` and the queued events, as
        ``tempo_auto_log_v1`` writes them into the caller's buffers; returns
        the events written, 0 on a refused call. Each capacity handed to the
        core is bounded by the buffer's own length, so a short buffer gets a
        short frame instead of a write past its end."""
        if self._closed:
            return 0
        frame_cap = 0 if frame is None else min(len(frame), _LOG_FRAME_LEN)
        if events is not None:
            event_cap = min(event_cap, len(events) // LOG_EVENT_LEN)
        if text is not None:
            text_cap = min(text_cap, len(text))
        written = _fast.tempo_auto_log_v1(
            self._ptr, now_s, frame, frame_cap, events, event_cap, text, text_cap)
        return max(written, 0)

    def log_reader(self, frame: Any, events: Any, event_cap: int, text: Any,
                   text_cap: int) -> Callable[[float], int]:
        """:meth:`read_log` into these buffers as one call taking the time
        alone, its handle and capacities settled once and handed to the core
        without argtypes: a route log reads the core every loop. Reads nothing
        once the runtime is closed or its handle has changed."""
        read = _fast_bare.tempo_auto_log_v1
        raw = self._ptr
        ptr = ctypes.c_void_p(raw)
        now = ctypes.c_double()
        frame_cap = 0 if frame is None else min(len(frame), _LOG_FRAME_LEN)
        event_cap = 0 if events is None else min(event_cap, len(events) // LOG_EVENT_LEN)
        text_cap = 0 if text is None else min(text_cap, len(text))

        def reader(now_s: float) -> int:
            if self._closed or self._ptr != raw:
                return 0
            now.value = now_s
            written = read(ptr, now, frame, frame_cap, events, event_cap, text, text_cap)
            return written if written > 0 else 0
        return reader

    def phase_segment_key(self) -> Tuple[int, int, int]:
        """:meth:`phase_code`, :meth:`current_segment` and :meth:`plan_key`
        from one status read."""
        block = self._status if self._status_valid else self._status_block()
        return (int(block[_S_PHASE]), int(block[_S_SEGMENT]),
                (int(block[_S_PATH_SERIAL]) << 32) | int(block[_S_PATH_REVISION]))

    def log_zones(self) -> Optional[List[Tuple[int, str, List[float]]]]:
        """the zones the current leg plans around as ``(kind code, name,
        corners)``, the corners as flat ``[x, y, ...]`` values, or None on a
        refused call."""
        raw = self.log_zones_raw()
        return None if raw is None else decode_zones(raw)

    def log_zones_raw(self) -> Optional[Tuple[int, bytes, bytes]]:
        """the zones the current leg plans around as the core writes them, or
        None on a refused call: the zone count, then each zone's kind code,
        corner count and flat corners as native doubles, then the names one
        to a line, as bytes (:func:`decode_zones`). The same zones read the
        same bytes, so a caller compares them without building a zone; the
        buffers are the runtime's, kept between calls."""
        if self._closed:
            return None
        sizes = self._zone_sizes
        if _lib.tempo_auto_log_zones_v1(self._ptr, None, 0, None, 0, sizes) < 0:
            return None
        doubles, chars = int(sizes[0]), int(sizes[1])
        if self._zone_points is None or len(self._zone_points) < doubles:
            self._zone_points = (ctypes.c_double * max(doubles, 1))()
        if self._zone_names is None or len(self._zone_names) < chars:
            self._zone_names = ctypes.create_string_buffer(max(chars, 1))
        count = _lib.tempo_auto_log_zones_v1(
            self._ptr, self._zone_points, doubles, self._zone_names, chars, sizes)
        if count < 0:
            return None
        return (count, ctypes.string_at(self._zone_points, 8 * min(int(sizes[0]), doubles)),
                self._zone_names.raw[:min(int(sizes[1]), chars)])

    def anchor_auto_clock(self, auto_start_s: float) -> None:
        """anchor the auto clock match_time counts from, in the tick time base;
        accepted only before the first tick."""
        if not self._closed:
            _lib.tempo_auto_set_auto_start(self._ptr, auto_start_s)

    def await_start_reset(self, before: _Pose) -> None:
        """the robot code has just reset odometry to the runtime start, the
        pose getter having reported ``before`` just before it; the route rests
        until the getter shows the reset. Accepted only before the first
        tick."""
        if not self._closed:
            _lib.tempo_auto_await_start_reset_v1(
                self._ptr, before.x_m, before.y_m, before.heading_rad)

    def _reject_input(self, pose: _Pose, now_s: float) -> None:
        if not self._closed:
            _lib.tempo_auto_tick(
                self._ptr, pose.x_m, pose.y_m, pose.heading_rad, now_s,
                0, 0, 0, None, 0, self._speeds3, None, 0)
            self._invalidate()
            if math.isfinite(now_s):
                self._last_now_s = now_s

    def tick(self, pose: _Pose, now_s: float) -> _Speeds:
        try:
            return self._tick(pose, now_s)
        except Exception:
            if not self._closed:
                try:
                    self.cancel()
                except Exception:
                    pass
            raise

    def _tick(self, pose: _Pose, now_s: float) -> _Speeds:
        # the re-entry loop: -2 means the tick transitioned into a segment
        # whose predicates/suppliers must be sampled fresh, re-read the
        # current spec and call again at the same time, so the answers a leg
        # drives with are always its own (bounded: each re-entry starts at a
        # strictly later segment).
        #
        # the bound is enforced as well as relied on: an unbounded loop here
        # would hold the robot's main loop with no output and nothing naming
        # the stuck call, so exceeding the cap raises with the diagnostics.
        posed = (math.isfinite(pose.x_m) and math.isfinite(pose.y_m)
                 and math.isfinite(pose.heading_rad))
        reentries = 0
        loop_start = time.perf_counter()
        while True:
            reentries += 1
            # the cap is at least 16, so the first call never reaches it
            if reentries > 1 and reentries > _reentry_cap(len(self._segments)):
                cap = _reentry_cap(len(self._segments))
                elapsed_ms = (time.perf_counter() - loop_start) * 1e3
                raise TempoException(
                    f"native tick re-entry loop exceeded {cap} iterations in"
                    f" {elapsed_ms:.0f} ms on leg {self.current_segment() + 1}."
                    " This is a Tempo bug; please report the log")
            index = min(self.current_segment(), len(self._segments) - 1)
            spec = self._segments[index]
            plan = self._plans[index]
            if plan is None:
                plan = self._plans[index] = _SegmentTickPlan(spec)
            # the core reads no host answer on a tick without a pose, so no
            # robot-code predicate or supplier runs for one.
            until = when_bits = aim_when_bits = 0
            aim_supplied = None
            if posed:
                # each check this leg can read is asked once; end_when, when
                # triggers, when aims and the trees' slots share the answer.
                # Aims evaluate in the core; only what lives in robot code
                # crosses: Condition.when answers as bits, supplier values as
                # two slots per aim.
                until, when_bits, aim_when_bits = self._slots().ask_bits(index)
                aim_supplied = plan.supplied
                for slot, supplier in plan.heading_suppliers:
                    rad = supplier()
                    aim_supplied[slot] = math.nan if rad is None else float(rad)
                for slot, supplier in plan.point_suppliers:
                    point = supplier()
                    if point is None:
                        aim_supplied[slot] = math.nan
                        aim_supplied[slot + 1] = math.nan
                    else:
                        aim_supplied[slot] = point.x_m
                        aim_supplied[slot + 1] = point.y_m
                for slot, supplier in plan.value_suppliers:
                    _write_supplied(aim_supplied, slot, supplier())

            # a tick can queue references before it returns -2 or fails; only
            # a final successful tick has drained them.
            self._fired_may_be_pending = True
            args = self._tick_args
            if args is None or args.raw != self._ptr:
                args = self._tick_args = _TickArgs(self._ptr)
            n = args.call(pose, now_s, until, when_bits, aim_when_bits, aim_supplied,
                          self._speeds3, self._fired_buf, self._status)
            # a tick that returned 0 or more wrote the status block at now_s;
            # the other returns left it alone.
            self._status_valid = n >= 0
            self._status_now = now_s
            if math.isfinite(now_s):
                self._last_now_s = now_s
            if n != -2:
                break
        if n < 0:
            # a failed tick (null handle, or a panic the core caught) is a
            # fault, never a command. The output buffer is shared across
            # ticks, so it is zeroed here before anything can read the
            # previous tick's velocity back out of it; the core also zeroes
            # it on every -1 path, and once it has panicked the handle
            # answers -1 until it is freed.
            self._speeds3[0] = 0.0
            self._speeds3[1] = 0.0
            self._speeds3[2] = 0.0
            refused = TempoException(f"tempo_auto_tick_status failed: {last_error()}")
            self._tick_fault = refused
            self._latch_fault_reason(str(refused))
            raise refused
        # a non-finite clock is rejected without draining; TempoAuto filters
        # it before this call, and the distinction holds here too. A tick
        # without a pose drains like any other. n counts every firing the tick
        # queued, and only _FIRED_CAP of them fit the buffer; the rest stay
        # queued for drain_fired on the same loop.
        if n <= _FIRED_CAP and math.isfinite(now_s):
            self._fired_may_be_pending = False
        if n > 0:
            self._resolve_fired(n)
        speeds = self._speeds3
        cmd_speeds = _Speeds(speeds[0], speeds[1], speeds[2])

        segments = self._segments
        post = segments[min(self.current_segment(), len(segments) - 1)]
        # the leg whose controller ran on an earlier tick and is still driving
        driving = active = self._control_session.leg
        try:
            if active >= 0 and (self.phase_code() != 2 or self.current_segment() != active):
                driving = -1
                ended_short = active in self.missed_segments() or self.phase_code() == 6
                if self._last_leg_ended():
                    self._end_control(ended_short)
                else:
                    self._control_session.end(ended_short)
            if post.follow_mode._has_hook and self.phase_code() == 2:
                status = _fast.tempo_auto_control_reference(
                    self._ptr, now_s, self._control_reference)
                cmd_speeds = self._control_session.compute(
                    post.follow_mode, self.current_segment(), pose, now_s,
                    self.segment_elapsed_s(now_s), cmd_speeds, self._control_reference, status)
                if self._closed or self.phase_code() != 2:
                    return _Speeds.ZERO
                if _fast.tempo_auto_record_output_v1(
                        self._ptr, now_s, cmd_speeds.vx_mps, cmd_speeds.vy_mps,
                        cmd_speeds.omega_rad_ps) < 0:
                    raise TempoException(f"recording controller output failed: {last_error()}")
            elif self._control_session.follower is not None or self._control_session.leg >= 0:
                self._control_session.end(self.phase_code() == 6)
        except Exception as error:
            self._tick_fault = error
            self._latch_fault_reason(
                f"custom controller failed: {type(error).__name__}: {error}", driving)
            raise
        return cmd_speeds

    def is_tick_fault(self, error: BaseException) -> bool:
        """True if ``error`` is the one the last tick fault raised."""
        return error is self._tick_fault

    def fault_reason(self) -> Optional[str]:
        """why the run faulted, or None while nothing has faulted."""
        return self._fault_reason

    def fault_after_last_leg(self) -> bool:
        """whether the fault is a custom controller's end() raising after the
        route's last leg ended without failing, which does not fail the
        drive."""
        return self._fault_after_last_leg

    def _last_leg_ended(self) -> bool:
        """whether the route's last leg is over and did not fail: the core is
        in POST_BLOCKING on it, or DONE. It arrived, or it ended outside its
        tolerance, which is a missed arrival and not a failure. A skipped leg
        counts as failed. WAITING does not count, since its index names the
        leg about to start."""
        last = len(self._segments) - 1
        phase = self.phase_code()
        if phase != 5 and (phase != 3 or self.current_segment() < last):
            return False
        return last not in self.failed_segments()

    def faulted_leg(self) -> int:
        """the leg that was driving when the fault hit and had not ended, -1
        for none: an arrived or failed leg, or one that never drove."""
        if self._fault_leg is None:
            self._fault_leg = self._leg_driving(self._status_block())
        return self._fault_leg

    @staticmethod
    def _leg_driving(block: Any) -> int:
        """the leg status ``block`` reports under way, -1 for none."""
        return int(block[_S_SEGMENT]) if int(block[_S_PHASE]) in _LEG_DRIVING_PHASES else -1

    def _latch_fault_reason(self, reason: str, leg: Optional[int] = None) -> None:
        """keep the first fault's reason and the leg it caught driving:
        ``leg``, or else the one the last successful tick's status names,
        which a refused tick leaves in place."""
        if self._fault_reason is None:
            self._fault_reason = reason
            self._fault_leg = self._leg_driving(self._status) if leg is None else leg

    # coordination + queries

    def drain_fired(self) -> List[Any]:
        # the notify seams (blocking-done, arrival, failure) fire runDuring /
        # fail-case references outside any tick; pull those from the core
        # before flushing, so they land in the same wrapper loop.
        if self._fired_may_be_pending:
            self._drain_fired_into_queue()
        if not self._fired:
            return []
        out = list(self._fired)
        self._fired.clear()
        return out

    def _drain_fired_into_queue(self) -> None:
        # a drain writes at most _FIRED_CAP firings, and a full buffer may
        # leave more queued, so drain until one comes back short. Each pass
        # takes a full buffer off a finite queue.
        while True:
            n = _fast.tempo_auto_drain_fired(self._ptr, self._fired_buf, _FIRED_CAP)
            self._resolve_fired(n)
            if n < _FIRED_CAP:
                break
        self._fired_may_be_pending = False

    def take_fired_arrival(self) -> Any:
        """the arrive_with command the core fired (kind 3) since the last
        call, or None. Drains the core's queue first, so a handoff a notify
        fired is seen on the same loop."""
        if self._fired_may_be_pending:
            self._drain_fired_into_queue()
        arrival, self._fired_arrival = self._fired_arrival, None
        return arrival

    def _resolve_fired(self, n: int) -> None:
        for i in range(min(max(n, 0), _FIRED_CAP)):
            s = self._segments[self._fired_buf[3 * i]]
            kind = self._fired_buf[3 * i + 1]
            index = self._fired_buf[3 * i + 2]
            if kind == 0:
                cmd = s.run_during[index]
            elif kind in (1, 4):
                cmd = s.timed_triggers[index].command
            elif kind == 3:
                self._fired_arrival = s.arrive_with
                continue
            else:
                cmd = s.fail_case_fallback
            if cmd is not None:
                self._fired.append((cmd, kind == 4))

    def current_target_heading(self) -> Optional[float]:
        """the current leg's end heading in the runtime frame, None for
        face-travel."""
        block = self._status_block()
        if not block[_S_HAS_TARGET_HEADING]:
            return None
        return block[_S_TARGET_HEADING]

    def _slots(self) -> Any:
        """the route's tree checks by slot and this runtime's tick answers."""
        return self._tree_slots

    def current_spec(self) -> Any:
        return self._segments[min(self.current_segment(),
                                  len(self._segments) - 1)]

    def _invalidate(self) -> None:
        self._status_valid = False

    def _status_block(self) -> Any:
        """the status block as of the last tick or notify, asked of the core
        when one dropped it."""
        if not self._status_valid:
            self._refresh_status(self._last_now_s)
        return self._status

    def _status_at(self, now_s: float) -> Any:
        """the status block at ``now_s``, for the slots that depend on the
        time."""
        if not self._status_valid or now_s != self._status_now:
            self._refresh_status(now_s)
        return self._status

    def _refresh_status(self, now_s: float) -> None:
        if _fast.tempo_auto_status(self._ptr, now_s, self._status, _STATUS_LEN) < 0:
            if self._ptr:
                # a live handle the core could not read: the reason is latched
                # for the owner to end the auto on, as a refused tick's is.
                self._latch_fault_reason(
                    f"the core could not read the auto's status: {last_error()}")
            # nothing stands, and a phase read of a refused handle is
            # CANCELLED, as the single phase query answers a null one.
            for slot in range(_STATUS_LEN):
                self._status[slot] = 0.0
            self._status[_S_PHASE] = 6.0
            self._status[_S_ELAPSED] = math.nan
        self._status_valid = True
        self._status_now = now_s

    # the status reads the loop makes most take a valid block in place:
    # :meth:`_status_block` written out

    def current_segment(self) -> int:
        block = self._status if self._status_valid else self._status_block()
        return int(block[_S_SEGMENT])

    def phase_code(self) -> int:
        block = self._status if self._status_valid else self._status_block()
        return int(block[_S_PHASE])

    def phase_and_segment(self) -> Tuple[int, int]:
        """:meth:`phase_code` and :meth:`current_segment` from one status read."""
        block = self._status if self._status_valid else self._status_block()
        return int(block[_S_PHASE]), int(block[_S_SEGMENT])

    def is_complete(self) -> bool:
        # CANCELLED, or DONE with the last command at rest: a route that ends
        # while the robot moves keeps ticking after DONE, slowing within the
        # last leg's limits, until the core reports it complete. A null handle
        # or a caught panic reads as CANCELLED.
        phase = self.phase_code()
        if phase == 6:
            return True
        return phase == 5 and _lib.tempo_auto_is_complete(self._ptr) != 0

    def set_measured_motion(self, vx_mps: float, vy_mps: float, omega_rad_ps: float) -> None:
        """the robot's measured robot-relative motion, for the core's command bound."""
        _fast.tempo_auto_set_measured_motion_v1(self._ptr, vx_mps, vy_mps, omega_rad_ps)

    def notify_blocking_done(self, now_s: float) -> None:
        self._fired_may_be_pending = True
        self._last_now_s = now_s
        _lib.tempo_auto_notify_blocking_done(self._ptr, now_s)
        self._invalidate()

    def notify_arrived(self, now_s: float) -> None:
        self._fired_may_be_pending = True
        self._last_now_s = now_s
        _lib.tempo_auto_notify_arrived(self._ptr, now_s)
        self._invalidate()
        if self.phase_code() != 2:
            self._end_control(False)

    def notify_handoff_refused(self, now_s: float) -> None:
        self._fired_may_be_pending = True
        self._last_now_s = now_s
        _lib.tempo_auto_notify_handoff_refused(self._ptr, now_s)
        self._invalidate()

    def notify_handoff_done(self, now_s: float) -> None:
        self._fired_may_be_pending = True
        self._last_now_s = now_s
        _lib.tempo_auto_notify_handoff_done(self._ptr, now_s)
        self._invalidate()

    def notify_failed(self, now_s: float) -> None:
        self._fired_may_be_pending = True
        self._last_now_s = now_s
        _lib.tempo_auto_notify_failed(self._ptr, now_s)
        self._invalidate()
        self._end_control(True)

    def runtime_start_pose(self) -> Optional[_Pose]:
        """None when the core refuses the read; _out3 then still holds the
        previous read, which may be an expected pose."""
        if not _lib.tempo_auto_runtime_start_pose(self._ptr, self._out3):
            return None
        return _Pose(self._out3[0], self._out3[1], self._out3[2])

    def wedged(self) -> bool:
        return bool(self._status_block()[_S_WEDGED])

    def expected_pose(self, now_s: float) -> Optional[_Pose]:
        block = self._status_at(now_s)
        if not block[_S_HAS_EXPECTED]:
            return None
        return _Pose(block[_S_EXPECTED_X], block[_S_EXPECTED_Y],
                      block[_S_EXPECTED_HEADING])

    def current_target(self) -> Optional[_Point]:
        block = self._status_block()
        if not block[_S_HAS_TARGET]:
            return None
        return _Point(block[_S_TARGET_X], block[_S_TARGET_Y])

    def current_target_distance(self, pose: _Pose) -> float:
        """Read the tick's core distance when checking the same XY."""
        block = self._status_block()
        if not block[_S_HAS_TARGET]:
            return math.nan
        if pose.x_m == block[_S_TICK_X] and pose.y_m == block[_S_TICK_Y]:
            return block[_S_TARGET_DISTANCE]
        from ._core_math import hypot
        return hypot(pose.x_m - block[_S_TARGET_X], pose.y_m - block[_S_TARGET_Y])

    def plan_key(self) -> int:
        """identifies the plan ``planned_pose_values`` samples: the plan's
        serial in the high 32 bits and its control revision in the low 32, 0
        for none. While it stands that polyline stands."""
        block = self._status_block()
        return (int(block[_S_PATH_SERIAL]) << 32) | int(block[_S_PATH_REVISION])

    def ahead_key(self) -> int:
        """identifies the look-ahead polyline ``planned_pose_values_ahead``
        samples, 0 for none."""
        block = self._status_block()
        return (int(block[_S_AHEAD_HIGH]) << 32) | int(block[_S_AHEAD_LOW])

    def skipped_count(self) -> int:
        """how many legs the core dropped, without reading their indices."""
        return int(self._status_block()[_S_SKIPPED])

    def missed_count(self) -> int:
        """how many legs ended out of tolerance, without reading their
        indices."""
        return int(self._status_block()[_S_MISSED])

    def progress_raw(self, now_s: float) -> Optional[tuple]:
        """None when the core refuses the read, as runtime_start_pose."""
        if not _lib.tempo_auto_progress(self._ptr, now_s, self._out3):
            return None
        return int(self._out3[0]), int(self._out3[1]), self._out3[2]

    def planned_poses(self, count: int) -> List[_Pose]:
        requested = max(0, min(_POSE_SAMPLE_CAP, operator.index(count)))
        buf = (ctypes.c_double * (3 * max(requested, 1)))()
        n = _lib.tempo_auto_planned_poses(self._ptr, requested, buf)
        return [_Pose(buf[3 * i], buf[3 * i + 1], buf[3 * i + 2])
                for i in range(n)]

    def planned_poses_ahead(self, count_per_unit: int) -> List[_Pose]:
        max_total = max(count_per_unit, 1) * 8
        buf = (ctypes.c_double * (3 * max_total))()
        n = _lib.tempo_auto_planned_poses_ahead(
            self._ptr, count_per_unit, buf, max_total)
        return [_Pose(buf[3 * i], buf[3 * i + 1], buf[3 * i + 2])
                for i in range(n)]

    def planned_pose_values(self, count: int) -> List[float]:
        """planned_poses as flat ``[x, y, heading, ...]`` values, for a caller
        that builds its own pose type from them (the WPILib adapter's
        telemetry); the core writes into a buffer the runtime keeps."""
        requested = max(0, min(_POSE_SAMPLE_CAP, operator.index(count)))
        buf = self._pose_values(3 * max(requested, 1))
        n = _lib.tempo_auto_planned_poses(self._ptr, requested, buf)
        return buf[:3 * n]

    def planned_pose_values_ahead(self, count_per_unit: int) -> List[float]:
        """planned_poses_ahead as flat values, as planned_pose_values."""
        max_total = max(count_per_unit, 1) * 8
        buf = self._pose_values(3 * max_total)
        n = _lib.tempo_auto_planned_poses_ahead(
            self._ptr, count_per_unit, buf, max_total)
        return buf[:3 * n]

    def planned_pose_bytes(self, count: int) -> bytes:
        """planned_pose_values as the core writes them, native doubles in
        bytes, which the same plan reads the same."""
        requested = max(0, min(_POSE_SAMPLE_CAP, operator.index(count)))
        buf = self._pose_values(3 * max(requested, 1))
        n = _lib.tempo_auto_planned_poses(self._ptr, requested, buf)
        return ctypes.string_at(buf, 24 * max(n, 0))

    def _pose_values(self, doubles: int) -> Any:
        if doubles > _RETAINED_POSE_DOUBLES:
            return (ctypes.c_double * doubles)()
        if self._pose_values_buf is None:
            self._pose_values_buf = (ctypes.c_double * _RETAINED_POSE_DOUBLES)()
        return self._pose_values_buf

    def replan_stats(self) -> tuple:
        """(completed, last_replan_at_s_or_nan, failed)."""
        block = self._status_block()
        # the count is a u32 the core writes as a double.
        return int(block[_S_REPLANS]), block[_S_LAST_REPLAN], bool(block[_S_REPLAN_FAILED])

    def segment_elapsed_s(self, now_s: float) -> float:
        return self._status_at(now_s)[_S_ELAPSED]

    def skipped_segments(self) -> List[int]:
        """Legs the core dropped for want of a route, in drive order."""
        return self._segment_list(_fast.tempo_auto_skipped_segments)

    def missed_segments(self) -> List[int]:
        """Legs the core drove but which ended out of tolerance, in drive order."""
        return self._segment_list(_fast.tempo_auto_missed_segments)

    def failed_segments(self) -> List[int]:
        """Legs that failed, in drive order: gave up on their time, stalled,
        owed a required crossing or had no route."""
        return self._segment_list(_fast.tempo_auto_failed_segments_v1)

    def _segment_list(self, query: Any) -> List[int]:
        # Query the count to allocate the buffer, then return only the entries
        # written by the second call, bounded by the buffer size.
        n = query(self._ptr, None, 0)
        if n <= 0:
            return []
        buf = (ctypes.c_uint32 * n)()
        written = query(self._ptr, buf, n)
        return [int(buf[i]) for i in range(max(0, min(written, n)))]

    def apply_gains(self, gains: Any) -> None:
        _lib.tempo_auto_apply_gains(
            self._ptr,
            gains.kp_xy, gains.ki_xy, gains.kd_xy,
            gains.kp_theta, gains.ki_theta, gains.kd_theta)

    def cancel(self) -> None:
        self._fired_may_be_pending = True
        _lib.tempo_auto_cancel(self._ptr)
        self._invalidate()
        self._end_control(True)

    def _end_control(self, interrupted):
        """end the leg's custom controller. One whose end() raises here,
        outside a tick (the leg ended by an arrival, a failure notification, a
        cancel or a close), latches the reason and raises nothing, as Java's
        NativeAutoRuntime.endControl and C++ TempoAuto::end_control do. The run
        is cancelled and the command ends on it, unless the route's last leg
        has ended without failing: that drive is over, and what follows it
        still runs."""
        try:
            self._control_session.end(interrupted)
        except Exception as error:
            ended = not self._closed and self._last_leg_ended()
            if self._fault_reason is None:
                self._fault_after_last_leg = ended
            self._latch_fault_reason(
                f"custom controller cleanup failed: {type(error).__name__}: {error}", -1)
            if ended:
                return
            self._fired_may_be_pending = True
            _lib.tempo_auto_cancel(self._ptr)
            self._invalidate()

    def close(self) -> None:
        """end the route's controller here, and free the core runtime on the
        background helper: dropping its plans, caches and pack count costs a
        roboRIO loop more than a millisecond. The handle is never used from
        here on."""
        if not self._closed:
            self._closed = True
            try:
                self._end_control(True)
            finally:
                from . import _background
                # the task holds the handle alone: what this object holds is
                # released on the thread that drops it, never on the helper.
                ptr = self._ptr
                _background.release(lambda: _lib.tempo_auto_free(ptr))

    def __del__(self) -> None:
        # Backstop for a handle whose owner never closed it. The explicit
        # close() is the contract; this keeps a dropped runtime from pinning
        # its native memory (and its game pack) for the life of the process.
        # It frees here: the interpreter may be tearing down its threads.
        try:
            if not getattr(self, "_closed", True):
                self._closed = True
                try:
                    self._end_control(True)
                finally:
                    _lib.tempo_auto_free(self._ptr)
        except Exception:  # noqa: BLE001 - interpreter teardown may have unloaded _lib
            pass


def decode_zones(raw: Tuple[int, bytes, bytes]) -> List[Tuple[int, str, List[float]]]:
    """the zones :meth:`NativeAutoRuntime.log_zones_raw` read as ``raw``, as
    :meth:`NativeAutoRuntime.log_zones` returns them."""
    count, packed, names = raw
    points = array.array("d")
    points.frombytes(packed)
    name_list = names.decode("utf-8").split("\n")
    zones = []
    at = 0
    for i in range(count):
        kind = int(points[at])
        corners = int(points[at + 1])
        at += 2
        outline = points[at:at + 2 * corners].tolist()
        at += 2 * corners
        zones.append((kind, name_list[i], outline))
    return zones
