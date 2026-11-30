"""
Phase progression, driven through the core sequencer.

the phases belong to the Rust core; this wrapper lowers the route, holds the
handle and resolves the command objects the core cannot carry. The phase
properties are pinned by driving real routes on a real pack and reading the
phases back out.
"""

from __future__ import annotations

import math

from tempo.alliance import Alliance
from tempo.arrival import Arrival
from tempo.composer import Composer
from tempo.condition import Condition
from tempo.tempo_auto import TempoAuto
from tempo._geometry import _Point, _Pose, as_speeds


START = _Pose(5.0, 10.0, 0.0)


def _runtime(route):
    return route._new_runtime(route._freeze())


def _advance(auto, pose, now_s):
    """one wrapper loop: tick, then clear any blocking phase that has no work."""
    speeds = auto.tick(pose, now_s)
    if auto.phase in (TempoAuto.Phase.PRE_BLOCKING, TempoAuto.Phase.POST_BLOCKING):
        auto._drain_pending_blocking_commands()
        auto._notify_blocking_done(now_s)
    return speeds


def _drive(auto, pose, until_s=20.0, dt=0.02):
    """Integrate the commanded speeds until the auto finishes. Returns the pose."""
    now = 0.0
    while not auto.is_complete(now) and now < until_s:
        speeds = _advance(auto, pose, now)
        pose = _Pose(
            pose.x + speeds.vx * dt,
            pose.y + speeds.vy * dt,
            pose.rotation().radians() + speeds.omega * dt,
        )
        now += dt
    return pose


# Phase transitions

def test_initial_phase_is_not_started(minimal_pack):
    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(10.0, 10.0)))
    auto = _runtime(route)
    try:
        assert auto.phase is TempoAuto.Phase.NOT_STARTED
    finally:
        auto.close()


def test_warmed_custom_unknown_alliance_matches_resolved_neutral(minimal_pack, monkeypatch):
    from tempo.tempo_facade import Tempo

    monkeypatch.setattr(Tempo, "_alliance_source", lambda: None)
    auto = _runtime(Composer.start_at(START).origin_alliance(Alliance.BLUE)
                    .to(_Point(10.0, 10.0)))
    try:
        auto.warm()
        assert auto.runtime_alliance is Alliance.NEUTRAL
        assert auto.warm_consistent()
    finally:
        auto.close()


def test_no_run_before_goes_to_driving_immediately(minimal_pack):
    # an empty PRE_BLOCKING phase advances inside the tick itself; the wrapper
    # never sees it and no loop cycle is spent commanding zero speeds.
    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(10.0, 10.0)))
    auto = _runtime(route)
    try:
        auto.tick(START, 0.0)
        assert auto.phase is TempoAuto.Phase.DRIVING
    finally:
        auto.close()


def test_run_before_blocks_driving(minimal_pack):
    command = object()
    route = Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
    route.to(_Point(10.0, 10.0)).run_before(command)
    auto = _runtime(route)
    try:
        auto.tick(START, 0.0)
        assert auto.phase is TempoAuto.Phase.PRE_BLOCKING

        assert auto._drain_pending_blocking_commands() == [command]
        assert auto._drain_pending_blocking_commands() == [], \
            "the drain is once per phase entry, not once per tick"
        assert auto.phase is TempoAuto.Phase.PRE_BLOCKING, \
            "draining is not finishing: the leg waits for the wrapper's signal"

        auto._notify_blocking_done(0.5)
        auto.tick(START, 0.52)
        assert auto.phase is TempoAuto.Phase.DRIVING
    finally:
        auto.close()


def test_a_leg_that_runs_out_of_time_still_ends(minimal_pack):
    # give_up_after is the deadline that ends a leg the robot cannot finish. The
    # robot is held at its start pose here, so nothing but the deadline can end it.
    route = Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
    route.to(_Point(19.0, 10.0)).give_up_after(1.0)
    auto = _runtime(route)
    try:
        _advance(auto, START, 0.0)
        assert auto.phase is TempoAuto.Phase.DRIVING
        now = 0.0
        while now < 3.0 and auto.phase is TempoAuto.Phase.DRIVING:
            now += 0.02
            _advance(auto, START, now)
        assert auto.phase is TempoAuto.Phase.DONE, \
            "a leg past its give-up deadline must not hold the auto open"
    finally:
        auto.close()


def test_cancel_sets_cancelled_phase(minimal_pack):
    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(10.0, 10.0)))
    auto = _runtime(route)
    try:
        auto.cancel()
        assert auto.phase is TempoAuto.Phase.CANCELLED
        assert auto.is_complete(0.0)
    finally:
        auto.close()


def test_done_after_all_segments(minimal_pack):
    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(10.0, 10.0)))
    auto = _runtime(route)
    try:
        pose = _drive(auto, START)
        assert auto.phase is TempoAuto.Phase.DONE
        assert math.hypot(pose.x - 10.0, pose.y - 10.0) < 0.2
    finally:
        auto.close()


def test_two_segment_auto_advances(minimal_pack):
    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(10.0, 10.0)).arrival(Arrival.STOP)
             .to(_Point(15.0, 10.0)))
    auto = _runtime(route)
    try:
        pose = START
        now = 0.0
        while auto._current_segment < 1 and now < 20.0:
            speeds = _advance(auto, pose, now)
            pose = _Pose(
                pose.x + speeds.vx * 0.02,
                pose.y + speeds.vy * 0.02,
                pose.rotation().radians() + speeds.omega * 0.02)
            now += 0.02
        assert auto._current_segment == 1, "leg 0 never handed over"
        assert math.hypot(pose.x - 10.0, pose.y - 10.0) < 0.3, \
            "the handover happened somewhere other than leg 0's target"
    finally:
        auto.close()


def test_notify_arrived_by_tolerance_advances(minimal_pack):
    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(10.0, 10.0)))
    auto = _runtime(route)
    try:
        auto.tick(START, 0.0)
        assert auto.phase is TempoAuto.Phase.DRIVING
        # the adapter's seam: a robot inside tolerance and ahead of its
        # reference is over the leg, whatever its trajectory clock still says.
        auto.tick(_Pose(10.0, 10.0, 0.0), 0.5)
        auto._notify_segment_arrived_by_tolerance(0.5)
        auto.tick(_Pose(10.0, 10.0, 0.0), 0.52)
        assert auto.phase is TempoAuto.Phase.DONE
    finally:
        auto.close()


def test_a_nan_pose_never_arrives(minimal_pack):
    """one NaN odometry frame must not end a leg: a NaN distance to the target
    is not inside the translation tolerance."""
    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(10.0, 10.0)))
    auto = _runtime(route)
    try:
        auto.tick(START, 0.0)
        assert auto._arrived_by_tolerance(_Pose(10.0, 10.0, 0.0), 0.05, 0.05)
        for pose in (_Pose(math.nan, 10.0, 0.0), _Pose(10.0, math.nan, 0.0),
                     _Pose(math.nan, math.nan, 0.0)):
            assert not auto._arrived_by_tolerance(pose, 0.05, 0.05), pose
    finally:
        auto.close()


def _match_time_and_drive_across(lost_from, lost_until):
    """the second of each tick on which a ``match_time(2)`` hook came out,
    and of the first tick that commanded motion, the pose non-finite from
    ``lost_from`` to ``lost_until``; every tick without a pose slows the
    command toward a stop."""
    lost = _Pose(math.nan, math.nan, math.nan)
    hook = object()
    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(15.0, 10.0)).run(Condition.match_time(2.0), hook))
    auto = _runtime(route)
    fired, moving = [], None
    last_speed = 0.0
    try:
        for i in range(400):
            now = round(0.02 * i, 2)
            without_pose = lost_from <= now < lost_until
            speeds = auto.tick(lost if without_pose else START, now)
            fired += [now for command in auto._drain_pending_schedule_commands()
                      if command is hook]
            if without_pose:
                assert math.hypot(speeds.vx, speeds.vy) <= last_speed + 1e-12, (
                    f"a tick without a pose slows, at {now}: {speeds}")
            elif moving is None and speeds.vx != 0.0:
                moving = now
            last_speed = math.hypot(speeds.vx, speeds.vy)
    finally:
        auto.close()
    return fired, moving


def test_match_time_counts_from_the_first_tick_when_the_pose_is_missing_at_the_start(minimal_pack):
    """match_time counts from the auto's start, the first tick, with a pose or
    without one: missing for the first 3 s, match_time(2) fires at 2 s, and the
    leg drives only once a pose arrives."""
    fired, moving = _match_time_and_drive_across(0.0, 3.0)
    assert fired == [2.0]
    assert moving is not None and moving >= 3.0


def test_match_time_fires_on_time_while_the_pose_is_lost(minimal_pack):
    """a loss from 1 s to 5 s: match_time(2) fires at 2 s, during the loss."""
    fired, moving = _match_time_and_drive_across(1.0, 5.0)
    assert fired == [2.0]
    assert moving is not None and moving < 1.0


def test_a_reactive_aim_leg_gates_arrival_on_position_alone(minimal_pack):
    """an ``.aim_target(point)`` leg bakes no end heading: the core turns
    toward the point while the profile only holds the start heading, so there is
    no heading for the arrival gate to be within. A waypoint heading keeps it."""
    target = _Point(10.0, 10.0)
    turned = _Pose(10.0, 10.0, math.pi / 2)
    reactive = _runtime(Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
                        .to(target).aim_target(_Point(10.0, 14.0)))
    static = _runtime(Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
                      .to(target.x, target.y, 0.0))
    try:
        reactive.tick(START, 0.0)
        static.tick(START, 0.0)
        assert reactive._current_target_heading_rad() is None
        assert reactive._arrived_by_tolerance(turned, 0.05, 0.05)
        assert static._current_target_heading_rad() == 0.0
        assert not static._arrived_by_tolerance(turned, 0.05, 0.05)
    finally:
        reactive.close()
        static.close()


def test_a_hold_leg_after_a_reactive_aim_gates_arrival_on_the_heading_the_aim_left(minimal_pack):
    """a leg with no rotation holds the heading it starts at. After a reactive
    aim that is the heading the aim left the robot at, which only the core
    knows; the arrival gate asks it instead of holding the route's pre-aim
    heading, which the robot no longer faces."""
    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(10.0, 10.0)).aim_target(_Point(10.0, 14.0))
             .arrival(Arrival.STOP)
             .to(_Point(14.0, 10.0)))
    auto = _runtime(route)
    try:
        pose, now = START, 0.0
        while auto._current_segment < 1 and now < 20.0:
            speeds = _advance(auto, pose, now)
            if auto._arrived_by_tolerance(pose, 0.05, 0.05):
                auto._notify_segment_arrived_by_tolerance(now)
            c, s = math.cos(pose.rotation().radians()), math.sin(pose.rotation().radians())
            pose = _Pose(pose.x + (speeds.vx * c - speeds.vy * s) * 0.02,
                          pose.y + (speeds.vx * s + speeds.vy * c) * 0.02,
                          pose.rotation().radians() + speeds.omega * 0.02)
            now += 0.02
        assert auto._current_segment == 1
        assert abs(pose.rotation().radians()) > 0.3, "the aim turned the robot"
        held = auto._current_target_heading_rad()
        assert held is not None
        assert abs(math.remainder(held - pose.rotation().radians(), math.tau)) < 0.05, (held, pose)
    finally:
        auto.close()


def test_wait_junction(minimal_pack):
    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(10.0, 10.0)).arrival(Arrival.pause(1.5))
             .to(_Point(15.0, 10.0)))
    auto = _runtime(route)
    try:
        pose = START
        now = 0.0
        while auto.phase is not TempoAuto.Phase.WAITING and now < 20.0:
            speeds = _advance(auto, pose, now)
            pose = _Pose(
                pose.x + speeds.vx * 0.02,
                pose.y + speeds.vy * 0.02,
                pose.rotation().radians() + speeds.omega * 0.02)
            now += 0.02
        assert auto.phase is TempoAuto.Phase.WAITING, "the pause never began"
        wait_started = now

        # Still paused most of the way through, and moving nowhere.
        while now < wait_started + 1.0:
            now += 0.02
            speeds = _advance(auto, pose, now)
            assert speeds.vx == 0.0 and speeds.vy == 0.0
        assert auto.phase is TempoAuto.Phase.WAITING

        while now < wait_started + 2.0 and auto.phase is TempoAuto.Phase.WAITING:
            now += 0.02
            _advance(auto, pose, now)
        assert auto.phase is not TempoAuto.Phase.WAITING, "the pause never ended"
    finally:
        auto.close()


def test_drain_schedule_commands_returns_run_during(minimal_pack):
    command = object()
    route = Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
    route.to(_Point(10.0, 10.0)).run(0, 1, command)
    auto = _runtime(route)
    try:
        auto.tick(START, 0.0)
        assert command in auto._drain_pending_schedule_commands(), \
            "runDuring fires at DRIVING entry"
    finally:
        auto.close()


def test_a_later_leg_plans_from_where_the_robot_actually_is(minimal_pack):
    """Leg 1 plans from the robot's real handoff pose, not the auto's start.

    the robot is shoved sideways while leg 0's POST_BLOCKING is open, so leg 1's
    planned path has to begin at the shoved pose rather than at the authored
    start pose.
    """
    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(10.0, 10.0)).arrival(Arrival.STOP)
             .to(_Point(15.0, 10.0)))
    auto = _runtime(route)
    try:
        pose = START
        now = 0.0
        while auto._current_segment < 1 and now < 20.0:
            speeds = _advance(auto, pose, now)
            pose = _Pose(
                pose.x + speeds.vx * 0.02,
                pose.y + speeds.vy * 0.02,
                pose.rotation().radians() + speeds.omega * 0.02)
            now += 0.02
        assert auto._current_segment == 1, "leg 0 never handed over"

        # where leg 1 actually starts driving from, once it has a plan.
        while auto.phase is not TempoAuto.Phase.DRIVING and now < 20.0:
            now += 0.02
            _advance(auto, pose, now)
        planned = auto._planned_poses(2)
        assert planned, "leg 1 has no planned path"
        head = planned[0]
        assert math.hypot(head.x - pose.x, head.y - pose.y) < 0.5, \
            (f"leg 1 planned from {head}, not from the robot at {pose}"
             f" (the auto started at {START})")
        assert math.hypot(head.x - START.x, head.y - START.y) > 1.0, \
            "leg 1 planned from the auto's start pose"
    finally:
        auto.close()


def test_mirrored_heading_spec_is_built_once_per_segment(minimal_pack):
    """on the opposite alliance the arrival predicate reads a mirrored
    HeadingSpec every DRIVING tick; it is built once per segment, not per tick."""
    from tempo.tempo_facade import Tempo

    Tempo._alliance_source_for_testing(lambda: Alliance.RED)
    route = (Composer.start_at(START).origin_alliance(Alliance.BLUE)
             .to(_Pose(10.0, 10.0, math.pi / 2)))
    auto = _runtime(route)
    try:
        auto.tick(auto._runtime_start_pose(), 0.0)
        assert auto.is_flipped
        first = auto._current__heading_spec()
        second = auto._current__heading_spec()
        assert first is second, "the mirrored profile must be cached per segment"
        assert first is not auto._segments_view()[0].rotation, "it is the mirrored copy"
    finally:
        auto.close()


def test_a_closed_auto_never_rebuilds_a_core_runtime(minimal_pack, monkeypatch):
    """after close(), a non-cancelled auto's tick() is rest and changes nothing,
    and its start pose comes from the snapshot taken at close; no
    tempo_auto_new_v2 call follows the close."""
    from tempo import _native as native_module
    from tempo._geometry import _Speeds

    real_new = native_module._lib.tempo_auto_new_v2
    builds = []

    def counting(*args):
        builds.append(1)
        return real_new(*args)

    monkeypatch.setattr(native_module._lib, "tempo_auto_new_v2", counting)

    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(10.0, 10.0)))
    with _runtime(route) as auto:
        auto.tick(START, 0.0)
        auto.tick(START, 0.02)
        snapshot = auto._runtime_start_pose()
        phase = auto.phase
    assert len(builds) == 1
    assert phase is TempoAuto.Phase.DRIVING, "closed while driving, not cancelled"

    assert as_speeds(auto.tick(START, 0.04)) == _Speeds.ZERO
    assert auto._runtime_start_pose() == snapshot
    assert auto.phase is phase
    assert len(builds) == 1, "a closed auto must not rebuild its core runtime"

    # the same holds for an auto closed before it ever resolved a runtime.
    cold = _runtime(route)
    cold.close()
    assert as_speeds(cold.tick(START, 0.0)) == _Speeds.ZERO
    assert cold._runtime_start_pose() == START
    assert len(builds) == 1
