"""
the ``on_failure`` fallback fires when a leg hits its ``give_up_after`` deadline,
or, with no deadline, when the robot stalls.

the wpi wrapper ticks the auto before its DRIVING-phase failure watchdog runs,
and ``fail_case_timeout_s`` is by construction the same deadline as the segment
timeout, so on the first tick past the deadline the sequencer has already
transitioned to POST_BLOCKING and the watchdog no longer evaluates the DRIVING
phase. The sequencer therefore queues the fallback on the timeout transition
itself. Driven here against the core sequencer.
"""

from __future__ import annotations

from tempo.alliance import Alliance
from tempo.composer import Composer
from tempo.tempo_auto import TempoAuto
from tempo._geometry import _Point, _Pose


TICK_S = 0.02
START = _Pose(5.0, 10.0, 0.0)


def _runtime(route):
    return route._new_runtime(route._freeze())


def _run_collecting_scheduled(auto, pose_at, total_time=5.0) -> list:
    """run the auto headless (wrapper-style drain loop), collecting every
    fire-and-forget command it queues. ``pose_at`` supplies the plant."""
    scheduled: list = []
    now = 0.0
    while not auto.is_complete(now) and now < total_time:
        auto.tick(pose_at(now), now)
        scheduled.extend(auto._drain_pending_schedule_commands())
        if auto.phase in (TempoAuto.Phase.PRE_BLOCKING, TempoAuto.Phase.POST_BLOCKING):
            auto._drain_pending_blocking_commands()
            auto._notify_blocking_done(now)
        now += TICK_S
    assert auto.is_complete(now), "auto should complete within the safety cap"
    return scheduled


def test_give_up_timeout_queues_on_failure_fallback(minimal_pack):
    # 10 m leg with a 0.5 s deadline, and a robot that never moves: the leg can
    # only end via the give-up timeout.
    fallback = object()
    route = Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
    route.to(_Point(15.0, 10.0)).give_up_after(0.5).run_on_failure(fallback)
    auto = _runtime(route)
    try:
        scheduled = _run_collecting_scheduled(auto, lambda _t: START)
        assert scheduled.count(fallback) == 1, (
            "on_failure fallback must be queued exactly once on the give-up timeout"
        )
    finally:
        auto.close()


def test_is_failure_fallback_classifies_end_of_auto_ownership(minimal_pack):
    # the wpi wrapper cancels the fire-and-forget commands it
    # scheduled when the auto ends, except on_failure fallbacks (a recovery
    # action outlives the auto). This pins the classification seam; the
    # cancel loop mirrors the blocking-command pattern (the full scheduler
    # lifecycle is commands2-gated).
    fallback, during, unrelated = object(), object(), object()
    route = Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
    route.to(_Point(15.0, 10.0)).run(0, 1, during) \
        .give_up_after(0.5).run_on_failure(fallback)
    auto = _runtime(route)
    try:
        assert auto._is_failure_fallback(fallback)
        assert not auto._is_failure_fallback(during), \
            "a run_during command is auto-owned and must be cancelled at end"
        assert not auto._is_failure_fallback(unrelated)
    finally:
        auto.close()


def test_normal_completion_does_not_queue_fallback(minimal_pack):
    # short leg, generous deadline: the robot arrives well before the give-up
    # timeout, so the fallback stays unfired. Completion is arrival-gated, so a
    # robot parked at the start would exhaust the deadline and fire the
    # fail-case; this plant steps to the target instead.
    fallback = object()
    at_target = _Pose(5.5, 10.0, 0.0)
    route = Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
    route.to(_Point(5.5, 10.0)).give_up_after(20.0).run_on_failure(fallback)
    auto = _runtime(route)
    try:
        scheduled = _run_collecting_scheduled(
            auto, lambda t: START if t < 0.1 else at_target, total_time=25.0)
        assert scheduled.count(fallback) == 0, (
            "fallback must not fire when the leg completes before the deadline"
        )
    finally:
        auto.close()


def test_a_pinned_robot_wedges_a_leg_that_has_no_deadline(minimal_pack):
    # no give_up_after: a stall is the only thing that can fire this fallback.
    # The wrapper's watchdog reads wedged() and the spec below; the policy it
    # applies to them is pinned by test_tempo_command_stall_parity. What this
    # pins is that a real robot held still latches wedged() once 0.75 s pass
    # without headway.
    fallback = object()
    route = Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
    route.to(_Point(15.0, 10.0)).run_on_failure(fallback)
    route.to(_Point(5.0, 12.0))
    auto = _runtime(route)
    try:
        wedged_at = None
        now = 0.0
        while now <= 3.0 and wedged_at is None:
            auto.tick(START, now)
            if auto.phase is TempoAuto.Phase.DRIVING:
                spec = auto._current_segment_spec()
                assert spec.fail_case_fallback is fallback
                assert spec.fail_case_timeout_s is None
                if auto.wedged():
                    wedged_at = now
            now += TICK_S
        assert wedged_at is not None, "a pinned robot never read as stalled"
        assert 0.75 <= wedged_at <= 1.5, f"wedged at {wedged_at} s"
    finally:
        auto.close()
