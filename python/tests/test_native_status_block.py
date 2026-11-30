"""the status block the tick returns agrees, slot for slot, with individual
status queries at every point a wrapper reads it: after each tick, after a
notify, at another time than the tick's, and on a handle that is gone. The
core's own test pins the block against the queries tick by tick on recorded
routes; these pin the binding's caching of it. Mirrors the Java
``NativeStatusBlockTest``."""

from __future__ import annotations

import ctypes
import math
import struct

from tempo._native import _lib
from tempo.alliance import Alliance
from tempo.composer import Composer
from tempo._geometry import _Point, _Pose

from .conftest import requires_native

START = _Pose(2.0, 10.0, 0.0)


def _runtime():
    auto = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
            .to(_Point(8.0, 10.0)).run_after(object())
            .to(_Point(8.0, 14.0))._new_runtime_for_testing())
    auto._ensure_native()
    return auto


def _same(a, b):
    return (math.isnan(a) and math.isnan(b)) or a == b


def _single_queries(runtime, now_s):
    """Return individual query results using the status block's field names."""
    ptr = runtime._ptr
    out3 = (ctypes.c_double * 3)()
    out2 = (ctypes.c_double * 2)()
    out1 = (ctypes.c_double * 1)()
    expected = _lib.tempo_auto_expected_pose(ptr, now_s, out3)
    expected_pose = tuple(out3) if expected else None
    target = _lib.tempo_auto_current_target(ptr, out2)
    target_point = tuple(out2) if target else None
    heading = _lib.tempo_auto_current_target_heading(ptr, out1)
    completed = ctypes.c_uint32()
    last_at = ctypes.c_double()
    failed = ctypes.c_uint8()
    _lib.tempo_auto_replan_stats(ptr, completed, last_at, failed)
    return {
        "phase": _lib.tempo_auto_phase(ptr),
        "segment": _lib.tempo_auto_current_segment(ptr),
        "wedged": bool(_lib.tempo_auto_wedged(ptr)),
        "elapsed": _lib.tempo_auto_segment_elapsed(ptr, now_s),
        "expected": expected_pose,
        "target": target_point,
        "heading": out1[0] if heading else None,
        "replans": completed.value,
        "failed": bool(failed.value),
        "skipped": _lib.tempo_auto_skipped_segments(ptr, None, 0),
        "missed": _lib.tempo_auto_missed_segments(ptr, None, 0),
    }


def _assert_agrees(runtime, now_s):
    queried = _single_queries(runtime, now_s)
    assert runtime.phase_code() == queried["phase"]
    assert runtime.current_segment() == queried["segment"]
    assert runtime.wedged() == queried["wedged"]
    assert _same(runtime.segment_elapsed_s(now_s), queried["elapsed"])
    expected = runtime.expected_pose(now_s)
    if queried["expected"] is None:
        assert expected is None
    else:
        assert (expected.x_m, expected.y_m, expected.heading_rad) == queried["expected"]
    target = runtime.current_target()
    if queried["target"] is None:
        assert target is None
    else:
        assert (target.x_m, target.y_m) == queried["target"]
    heading = runtime.current_target_heading()
    assert heading == queried["heading"]
    replans, _last, failed = runtime.replan_stats()
    assert (replans, failed) == (queried["replans"], queried["failed"])
    assert runtime.skipped_count() == queried["skipped"]
    assert runtime.missed_count() == queried["missed"]


@requires_native
def test_the_block_agrees_with_the_single_queries_at_every_read(minimal_pack):
    auto = _runtime()
    runtime = auto._native_rt
    try:
        now = 0.0
        for _ in range(400):
            pose = runtime.expected_pose(now) or START
            auto.tick(_Pose(pose.x_m, pose.y_m, pose.heading_rad), now)
            _assert_agrees(runtime, now)
            # a read at another time than the tick's asks the core again.
            _assert_agrees(runtime, now + 0.37)
            if runtime.phase_code() == 3:
                auto._drain_pending_blocking_commands()
                auto._notify_blocking_done(now)
                _assert_agrees(runtime, now)
            if runtime.is_complete():
                break
            now += 0.02
        assert runtime.is_complete(), "the route ran to its end"
    finally:
        auto.close()


@requires_native
def test_target_distance_uses_tick_result_and_handles_other_poses(minimal_pack, monkeypatch):
    from tempo import _core_math
    auto = _runtime()
    runtime = auto._native_rt
    pose = _Pose(7.6, 9.6, 0.0)
    try:
        auto.tick(pose, 0.0)
        target = runtime.current_target()
        expected = _core_math.hypot(pose.x_m - target.x_m, pose.y_m - target.y_m)
        with monkeypatch.context() as patched:
            def forbidden(*args):
                raise AssertionError("tick distance must not make a math FFI call")
            patched.setattr(_core_math, "hypot", forbidden)
            assert struct.pack("d", runtime.current_target_distance(pose)) == struct.pack("d", expected)
        assert runtime.current_target_distance(START) == _core_math.hypot(
            START.x_m - target.x_m, START.y_m - target.y_m)
        auto._notify_blocking_done(0.0)
        auto.tick(START, 0.02)
        target = runtime.current_target()
        assert runtime.current_target_distance(START) == _core_math.hypot(
            START.x_m - target.x_m, START.y_m - target.y_m)
        invalid = _Pose(math.nan, 10.0, 0.0)
        auto.tick(invalid, 0.04)
        assert math.isnan(runtime.current_target_distance(invalid))
    finally:
        auto.close()


@requires_native
def test_the_plan_key_moves_with_a_replan_and_a_handoff_and_otherwise_stands(minimal_pack):
    auto = _runtime()
    runtime = auto._native_rt
    try:
        keys = []
        now = 0.0
        shoved = False
        for _ in range(600):
            pose = runtime.expected_pose(now) or START
            y = pose.y_m
            if not shoved and pose.x_m > 5.0:
                shoved = True
            if shoved and runtime.current_segment() == 0:
                y += 0.6
            auto.tick(_Pose(pose.x_m, y, pose.heading_rad), now)
            if runtime.phase_code() == 3:
                auto._drain_pending_blocking_commands()
                auto._notify_blocking_done(now)
            keys.append(runtime.plan_key())
            if runtime.is_complete():
                break
            now += 0.02
        assert keys[0] != 0
        changes = sum(1 for before, after in zip(keys, keys[1:]) if before != after)
        assert changes >= 2, "a replan and a handoff each moved the key"
        assert len(set(keys)) <= changes + 1
    finally:
        auto.close()


@requires_native
def test_a_null_handle_reads_cancelled(minimal_pack):
    auto = _runtime()
    runtime = auto._native_rt
    live = runtime._ptr
    try:
        auto.tick(START, 0.0)
        runtime._ptr = 0
        runtime._invalidate()
        assert runtime.phase_code() == 6
        assert runtime.is_complete()
    finally:
        runtime._ptr = live
        auto.close()
