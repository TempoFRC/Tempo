"""
what one run of a route command hands its logging consumers, the twin of the
Java ``RouteLog``. The consumers are read from the installed wiring as the run
starts, and the core is asked for the items that have one; a run with no
consumer has no route log, so its loop does no logging work.

each loop, after the route's tick: the robot pose and commanded speeds, then
the core's per-tick values (planned pose, target, error, planned speeds), its
events in the order they happened, the path when the plan key moves, the zones
when the leg changes, the state when it changes, and the loop's timing last.
Building a path or zones takes milliseconds of Python on a roboRIO, so a loop
that starts a leg, which also takes the leg's plan, leaves them to the loops
after it, and a path the warm-up did not build ahead is built a few poses a
loop and handed over once whole.
"""

from __future__ import annotations
from .. import _console

import ctypes
import math
import struct
import sys
import time
from typing import Any, List, Optional

from .. import _wpi_compat
from .. import logging as _logging
from ..logging import (
    TempoArrival, TempoCommandEvent, TempoConnect, TempoGiveUp, TempoPrePlan,
    TempoReplan, TempoRotationEvent, TempoState, TempoTiming, TempoWarning, TempoZone)
from .._native_auto import LOG_EVENT_LEN, decode_zones

from .._geometry import out_point_values, out_pose, out_pose_bytes

Pose2d, Rotation2d, Transform2d, ChassisSpeeds = (
    _wpi_compat.wpimath_type(name)
    for name in ("Pose2d", "Rotation2d", "Transform2d", "ChassisSpeeds"))

# the planned path's sample count, the polyline dashboards draw.
PATH_SAMPLES = 250
# poses of a new path built per loop: about 0.6 ms of a roboRIO's loop, so a
# 250-sample path is handed over on its fourth loop (2026-11-03)
_PATH_CHUNK = 64
_FRAME_LEN = 21
# events one read takes; a loop's events beyond these are read again in the
# same loop.
_EVENT_CAP = 16
_TEXT_CAP = 4096
_Item = _logging.TempoLogging.Item
_REASONS = list(TempoReplan.Reason)
_CAUSES = list(TempoGiveUp.Cause)
_CODES = list(TempoWarning.Code)
# how often the dropped-events line prints at most, seconds
_REPEAT_S = 5.0
_ZONE_KINDS = list(TempoZone.Kind)
# the core reads these items; the rest are the binding's own.
_CORE_FRAME_ITEMS = ((1 << _Item.PLANNED_POSE) | (1 << _Item.TARGET) | (1 << _Item.ERROR)
                     | (1 << _Item.PLANNED_SPEEDS) | (1 << _Item.TIMING))
_CORE_EVENT_ITEMS = ((1 << _Item.REPLANS) | (1 << _Item.GIVE_UPS)
                     | (1 << _Item.ROTATION_EVENTS) | (1 << _Item.ARRIVALS)
                     | (1 << _Item.WARNINGS))


# the frame's values as floats, read out of the buffer in one call
_FRAME = struct.Struct(f"{_FRAME_LEN}d")
# robotpy 2027's Rotation2d reads an angle back wrapped to (-pi, pi], atan2 of
# its sine and cosine; 2026's keeps it. The error's rotation goes to a sink as
# a Rotation2d reads it back, computed here without making one.
_WRAPS = Rotation2d(4.0).radians() != 4.0


def _read_back(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle)) if _WRAPS else angle


def _new_buffers() -> tuple:
    """the frame, events and text buffers one route log's reads fill."""
    return ((ctypes.c_double * _FRAME_LEN)(),
            (ctypes.c_double * (_EVENT_CAP * LOG_EVENT_LEN))(),
            ctypes.create_string_buffer(_TEXT_CAP))


# buffers made while the robot is disabled (:func:`preview`) for the route
# logs of the runs ahead, so a run's first loop allocates none
_spare_buffers: List[tuple] = []
_SPARE_BUFFERS = 4


# the attributes a route log takes from the installed wiring, worked out for
# the last wiring a run started under
_settled_wiring: List[Any] = [None, None]


def _settled(wiring: Any) -> dict:
    """what a route log takes from ``wiring``: its consumers, the sinks
    behind them and what the core is asked to read."""
    if _settled_wiring[0] is wiring:
        return _settled_wiring[1]
    get = wiring.consumer
    out: dict = {}
    out["_pose"] = get(_Item.POSE)
    out["_planned_pose"] = get(_Item.PLANNED_POSE)
    out["_path"] = get(_Item.PATH)
    out["_target"] = get(_Item.TARGET)
    out["_error"] = get(_Item.ERROR)
    out["_speeds"] = get(_Item.SPEEDS)
    out["_planned_speeds"] = get(_Item.PLANNED_SPEEDS)
    out["_replans"] = get(_Item.REPLANS)
    out["_give_ups"] = get(_Item.GIVE_UPS)
    out["_commands"] = get(_Item.COMMANDS)
    out["_rotation_events"] = get(_Item.ROTATION_EVENTS)
    out["_arrivals"] = get(_Item.ARRIVALS)
    out["_warnings"] = get(_Item.WARNINGS)
    out["_state"] = get(_Item.STATE)
    out["_zones"] = get(_Item.ZONES)
    out["_timing"] = get(_Item.TIMING)
    # whether loop timing is logged, so the route measures its loop
    out["times_loops"] = out["_timing"] is not None
    # an item a sink alone consumes is written to the sink here, the
    # numbers straight from the frame (``logging._sink_consumer``);
    # another consumer gets the object
    out["_pose_sink"] = getattr(out["_pose"], "_sink_keys", None)
    out["_planned_pose_sink"] = getattr(out["_planned_pose"], "_sink_keys", None)
    out["_target_sink"] = getattr(out["_target"], "_sink_keys", None)
    out["_error_sink"] = getattr(out["_error"], "_sink_keys", None)
    out["_speeds_sink"] = getattr(out["_speeds"], "_sink_keys", None)
    out["_planned_speeds_sink"] = getattr(out["_planned_speeds"], "_sink_keys", None)
    out["_timing_sink"] = getattr(out["_timing"], "_sink_keys", None)
    out["_reads_core"] = (wiring.mask & (_CORE_FRAME_ITEMS | _CORE_EVENT_ITEMS)) != 0
    core_events = (wiring.mask & _CORE_EVENT_ITEMS) != 0
    out["_event_cap"] = _EVENT_CAP if core_events else 0
    out["_text_cap"] = _TEXT_CAP if wiring.mask & (1 << _Item.WARNINGS) else 0
    _settled_wiring[0], _settled_wiring[1] = wiring, out
    return out


class RouteLog:
    """the consumers of one run, and the buffers the core writes into."""

    def __init__(self, wiring: Any, auto_name: str, step: int) -> None:
        # what the wiring decides is settled once per wiring and copied in:
        # every run's start makes a route log
        self.__dict__.update(_settled(wiring))
        self._frame, self._events, self._text = (
            _spare_buffers.pop() if _spare_buffers else _new_buffers())
        self._auto_name = auto_name
        self._step = step
        # the core read of one runtime, settled on the first loop that reads it
        self._reader: Any = None
        self._reader_auto: Any = None
        self._path_key = -1
        # a path being built a few poses a loop: its plan key, the core's
        # read and the poses built so far
        self._path_pending: Optional[tuple] = None
        self._zones_leg = -1
        # the leg the last loop drove, so a loop that starts a leg is known
        self._leg = -1
        self._state_leg = -1
        self._state_phase: Any = None
        # events the core dropped this run, as last read from frame slot 20.
        self._dropped = 0
        self._dropped_said: Optional[float] = None

    @staticmethod
    def begin(auto: Any, auto_name: str, step: int) -> Optional["RouteLog"]:
        """the log of a run of ``auto``, step ``step`` of the auto named
        ``auto_name``, or None when nothing consumes: the core is asked for the
        items the installed wiring has a consumer for, and for none
        otherwise."""
        wiring = _logging._active_wiring()
        if wiring.mask == 0:
            return None
        auto._set_log_mask(wiring.mask)
        return RouteLog(wiring, auto_name, step)

    def tick(self, auto: Any, robot_pose: Pose2d, commanded: ChassisSpeeds, now_s: float,
             route_tick_s: float) -> None:
        """one loop of the route, at ``now_s`` on its clock: ``robot_pose`` as
        the pose getter answered it, ``commanded`` as the drivetrain was given
        it, and ``route_tick_s`` the loop's own cost so far."""
        written = self._pose_sink
        if written is not None:
            written[0](written[1], robot_pose)
        elif self._pose is not None:
            self._pose(robot_pose)
        written = self._speeds_sink
        if written is not None:
            sink, keys = written
            sink(keys[0], float(commanded.vx))
            sink(keys[1], float(commanded.vy))
            sink(keys[2], float(commanded.omega))
        elif self._speeds is not None:
            self._speeds(commanded)
        frame = self._frame
        read = 0
        if self._reads_core:
            reader = self._reader
            if auto is not self._reader_auto:
                reader = self._reader = auto._log_reader(
                    frame, self._events, self._event_cap, self._text, self._text_cap)
                self._reader_auto = auto
            if reader is not None:
                read = reader(now_s)
        f = _FRAME.unpack_from(frame)
        if self._planned_pose is not None and f[1] == 1.0:
            # a heading in radians converts to the Rotation2d in C++: 29 against
            # 37 us for a Rotation2d made first on a roboRIO (2026-11-04)
            pose = Pose2d(f[2], f[3], f[4])
            written = self._planned_pose_sink
            if written is not None:
                written[0](written[1], pose)
            else:
                self._planned_pose(pose)
        if self._target is not None and f[5] == 1.0:
            heading = 0.0 if math.isnan(f[8]) else f[8]
            pose = Pose2d(f[6], f[7], heading)
            written = self._target_sink
            if written is not None:
                written[0](written[1], pose)
            else:
                self._target(pose)
        if self._error is not None and f[9] == 1.0:
            written = self._error_sink
            if written is not None:
                sink, keys = written
                sink(keys[0], f[10])
                sink(keys[1], f[11])
                sink(keys[2], _read_back(f[12]))
            else:
                self._error(Transform2d(f[10], f[11], Rotation2d(f[12])))
        if self._planned_speeds is not None and f[13] == 1.0:
            written = self._planned_speeds_sink
            if written is not None:
                sink, keys = written
                sink(keys[0], f[14])
                sink(keys[1], f[15])
                sink(keys[2], f[16])
            else:
                self._planned_speeds(ChassisSpeeds(f[14], f[15], f[16]))
        dropped = int(f[20])
        if dropped > self._dropped:
            self.note_dropped(dropped)
        while read > 0:
            text_at = 0
            for i in range(read):
                text_at = self._dispatch(i * LOG_EVENT_LEN, text_at)
            # the core keeps what one read had no room for; it is read again
            # on this loop, and the timing below is the last read's.
            read = reader(now_s) if f[0] > 0 and reader is not None else 0
            f = _FRAME.unpack_from(frame)
        phase, leg, key = auto._phase_segment_key()
        # a loop that starts a leg, the run's first included, leaves the path
        # and the zones to the loops after it, which also take the leg's plan
        starts_leg = leg != self._leg
        self._leg = leg
        handed = False
        if self._path is not None and not starts_leg:
            # the plan the path last handed over stands, and none is being built
            if key != self._path_key or self._path_pending is not None:
                handed = self._path_tick(auto, key)
        if self._zones is not None and leg != self._zones_leg and not starts_leg:
            raw = auto._log_zones_raw()
            if raw is not None:
                self._zones_leg = leg
                self._zones(list(_zones_built(raw)))
                handed = True
        if handed:
            # a consumer is robot code, which can move the route
            phase = auto.phase
        if self._state is not None and (leg != self._state_leg or phase != self._state_phase):
            self._state_leg = leg
            self._state_phase = phase
            self._state(TempoState(self._auto_name, self._step, leg, phase))
        written = self._timing_sink
        if written is not None:
            sink, keys = written
            sink(keys[0], f[17])
            sink(keys[1], float(route_tick_s))
            sink(keys[2], float(int(f[18])))
            sink(keys[3], f[19])
            sink(keys[4], float(self._dropped))
        elif self._timing is not None:
            self._timing(TempoTiming(f[17], route_tick_s, int(f[18]), f[19], self._dropped))

    def note_dropped(self, count: int) -> None:
        """the core has dropped ``count`` events this run: say so on the
        console when the count grows, since a consumer never sees what was
        dropped, the first time and then at most every few seconds, since the
        count can grow every loop."""
        if count > self._dropped:
            self._dropped = count
            now = time.monotonic()
            if self._dropped_said is None or now - self._dropped_said >= _REPEAT_S:
                self._dropped_said = now
                _console.say(f"[Tempo] logging dropped {count} events so far this run: more "
                             "arrived in one loop than the core's queue of 64 holds",
                             file=sys.stderr)

    def _path_tick(self, auto: Any, key: int) -> bool:
        """hand the path over once the plan key has moved: at once where the
        plan's path was built already, as a warm-up builds the first leg's,
        and otherwise once this and the next loops have built
        :data:`_PATH_CHUNK` poses each, a plan that moves on meanwhile
        building from its own start. ``key`` is the plan key now. Returns
        whether it handed one over."""
        if key != self._path_key and (self._path_pending is None
                                      or self._path_pending[0] != key):
            raw = auto._planned_pose_bytes(PATH_SAMPLES)
            if raw == _built_path[0]:
                self._path_pending = None
                self._path_key = key
                self._path(list(_built_path[1]))
                return True
            self._path_pending = (key, raw, [])
        pending = self._path_pending
        if pending is None:
            return False
        key, raw, built = pending
        at = 24 * len(built)
        built += out_pose_bytes(raw[at:at + 24 * _PATH_CHUNK])
        if 24 * len(built) < len(raw) - len(raw) % 24:
            return False
        self._path_pending = None
        _built_path[0], _built_path[1] = raw, built
        self._path_key = key
        self._path(list(built))
        return True

    @property
    def dropped(self) -> int:
        """the events the core has dropped this run, as last read."""
        return self._dropped

    def _dispatch(self, at: int, text_at: int) -> int:
        """one event at ``at`` in the events buffer; returns where the next
        one's text starts."""
        e = self._events
        kind = int(e[at])
        if kind == 5:
            length = int(e[at + 7])
            if self._warnings is not None:
                message = self._text.raw[text_at:text_at + length].decode("utf-8")
                self._warnings(TempoWarning(_CODES[int(e[at + 2])], message))
            return text_at + length
        leg = int(e[at + 1])
        if kind == 1:
            if self._replans is not None:
                self._replans(TempoReplan(leg, _REASONS[int(e[at + 2])], e[at + 3] == 1.0,
                                          e[at + 4]))
        elif kind == 2:
            if self._give_ups is not None:
                where = (None if math.isnan(e[at + 3])
                         else Pose2d(e[at + 3], e[at + 4], Rotation2d(e[at + 5])))
                self._give_ups(TempoGiveUp(leg, _CAUSES[int(e[at + 2])], where))
        elif kind == 3:
            if self._arrivals is not None:
                self._arrivals(TempoArrival(leg, e[at + 2] == 1.0, e[at + 3], e[at + 4]))
        elif kind == 4:
            if self._rotation_events is not None:
                heading = e[at + 3]
                self._rotation_events(TempoRotationEvent(
                    leg, TempoRotationEvent.Kind.AIM, int(e[at + 2]),
                    None if math.isnan(heading) else Rotation2d(heading)))
        return text_at

    def ended(self, auto: Any, phase: Any) -> None:
        """the run was interrupted before its route finished: the state moves
        to ``phase`` on the leg the route was driving, cancelled for a cancel
        and done for a Setlist run's end_when or give_up_after. A route that
        finishes reaches the done phase on its own ticks."""
        if self._state is None:
            return
        leg = auto._current_segment
        if leg == self._state_leg and phase == self._state_phase:
            return
        self._state_leg = leg
        self._state_phase = phase
        self._state(TempoState(self._auto_name, self._step, leg, phase))

    def command(self, name: str, leg: int) -> None:
        """the route started command ``name`` on leg ``leg``."""
        if self._commands is not None:
            self._commands(TempoCommandEvent(name, leg))


# the path and the zones last built, as the core read them and as built,
# shared by every run: a read the same as the last hands over the poses and
# zones built for it. The warm-up builds the first leg's while the robot is
# disabled (:func:`preview`), so the run's first loop only compares them.
_built_path: List[Any] = [None, None]
_built_zones: List[Any] = [None, None]


def _path_from(raw: bytes) -> list:
    """the poses of the planned path the core read as ``raw``
    (``TempoAuto._planned_pose_bytes``)."""
    if raw != _built_path[0]:
        _built_path[0], _built_path[1] = raw, out_pose_bytes(raw)
    return _built_path[1]


def _zones_built(raw: tuple) -> list:
    """the ``TempoZone``s of the zones the core read as ``raw``
    (``TempoAuto._log_zones_raw``)."""
    if raw != _built_zones[0]:
        _built_zones[0], _built_zones[1] = raw, _zones_from(decode_zones(raw))
    return _built_zones[1]


def preview(auto: Any) -> None:
    """build the path and zones the first loop of a run of ``auto``, a
    warmed route whose first plan has landed, hands its consumers, and the
    buffers the route logs of the runs ahead fill, while the robot is
    disabled: building them takes milliseconds of Python on a roboRIO. Does
    nothing when nothing is logged."""
    wiring = _logging._active_wiring()
    if wiring.mask:
        _settled(wiring)
        while len(_spare_buffers) < _SPARE_BUFFERS:
            _spare_buffers.append(_new_buffers())
    if wiring.consumer(_Item.PATH) is not None:
        raw = auto._planned_pose_bytes(PATH_SAMPLES)
        if raw:
            _path_from(raw)
    if wiring.consumer(_Item.ZONES) is not None:
        raw = auto._log_zones_raw()
        if raw is not None and raw[0]:
            _logging._closed_outlines(_zones_built(raw))


def _zones_from(zones: list) -> list:
    """``TempoZone``s from the core's ``(kind, name, corners)`` reads, every
    corner built in one ``out_point_values``."""
    flat: list = []
    for _, _, outline in zones:
        flat += outline
    points = out_point_values(flat)
    out = []
    at = 0
    for kind, name, outline in zones:
        corners = len(outline) // 2
        out.append(TempoZone(_ZONE_KINDS[kind], name, tuple(points[at:at + corners])))
        at += corners
    return out


def connect(step: int, from_pose: Any, to_pose: Any) -> None:
    """a Setlist route, step ``step`` of its auto, drives from ``from_pose``
    to its start ``to_pose`` (Tempo poses) first."""
    connects = _logging._active_wiring().consumer(_Item.CONNECTS)
    if connects is not None:
        connects(TempoConnect(step, out_pose(from_pose),
                              out_pose(to_pose)))


# the pre-planning last handed to the pre_plan consumer, so it hears each
# change once.
_last_pre_plan: Optional[tuple] = None


def pre_plan(auto: str, warmed: Any) -> None:
    """how the pre-planning of the auto named ``auto``, warmed now, stands."""
    global _last_pre_plan
    consumer = _logging._active_wiring().consumer(_Item.PRE_PLAN)
    if consumer is None:
        return
    progress = warmed.warm_progress()
    key = (auto, progress)
    if key == _last_pre_plan:
        return
    _last_pre_plan = key
    consumer(TempoPrePlan(auto, progress.ready, progress.plans_landed, progress.plans_asked))


def _reset_for_testing() -> None:
    """forget the pre-planning last reported, and the path and zones last
    built."""
    global _last_pre_plan
    _last_pre_plan = None
    _built_path[0] = _built_path[1] = None
    _built_zones[0] = _built_zones[1] = None
    _logging._drawn[0] = _logging._drawn[1] = None
