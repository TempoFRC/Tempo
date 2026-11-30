"""Junction.Smooth carries velocity through the waypoint (the documented
``velocityFraction * min(maxV)`` semantics) instead of stopping and replanning
from rest. End-to-end through the real native replanner."""

from __future__ import annotations

import contextlib
import math

from .conftest import requires_native
from tempo import Alliance, Tempo
from tempo._geometry import _Point, _Pose
from tempo.config import TempoConfig
from tempo.junction import Junction
from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints
from tempo.composer import SegmentSpec
from tempo.arrival import Arrival
from tempo.config import _ResolvedConfig

_PACK = (
    '[meta]\nname="J"\nyear=2026\nversion=1\n\n'
    '[field]\nlengthM=16.0\nwidthM=8.0\norigin="alwaysBlue"\nsymmetry="none"\n'
)

_VMAX, _AMAX = 4.0, 3.0


def _config() -> TempoConfig:
    return _ResolvedConfig(
        replan_settings=ReplanSettings.defaults(),
        constraints=TrajectoryConstraints(_VMAX, _AMAX, _AMAX),
        gains=FollowerGains.defaults(),
        robot_radius_m=0.3,
    )


@contextlib.contextmanager
def _facade():
    """install this file's config/pack on the Tempo facade and restore the
    previous state afterwards (session fixtures share the facade; calling
    configure()/reset_for_testing() here would close their pack)."""
    import tempo.tempo_facade as facade
    from tempo.game_pack import GamePack

    prev_cfg = facade.Tempo._active_config
    prev_pack = facade.Tempo._active_pack
    pack = GamePack.from_toml(_PACK)
    facade.Tempo._active_config = _config()
    facade.Tempo._active_pack = pack
    try:
        yield
    finally:
        facade.Tempo._active_config = prev_cfg
        facade.Tempo._active_pack = prev_pack
        pack.close()


def _run_two_leg_auto(exit_junction) -> tuple:
    """Drive (1,4) -> (6,4) -> (11,4) and return (duration_s, min mid-path
    commanded speed): the speed low-point between 4 m and 8 m, bracketing the
    junction at x=6."""
    route = (Tempo.composer(_Pose(1.0, 4.0, 0.0))
             .origin_alliance(Alliance.BLUE)
             .limits(TrajectoryConstraints(_VMAX, _AMAX, _AMAX))
             .to(_Point(6.0, 4.0)))
    # the junction is authored on the leg it leaves; the next to(...) carries it
    # on as that segment's entry junction.
    exit_junction(route)
    auto = route.to(_Point(11.0, 4.0))._new_runtime_for_testing()
    pose = _Pose(1.0, 4.0, 0.0)
    t, tick = 0.0, 0.02
    min_mid_speed = float("inf")
    try:
        while t <= 30.0:
            cmd = auto.tick(pose, t)
            if auto.phase in (auto.Phase.PRE_BLOCKING, auto.Phase.POST_BLOCKING):
                auto._notify_blocking_done(t)
                continue
            if auto.is_complete(t):
                break
            if 4.0 <= pose.x <= 8.0:
                min_mid_speed = min(min_mid_speed, math.hypot(cmd.vx, cmd.vy))
            cos, sin = math.cos(pose.rotation().radians()), math.sin(pose.rotation().radians())
            pose = _Pose(
                pose.x + (cmd.vx * cos - cmd.vy * sin) * tick,
                pose.y + (cmd.vx * sin + cmd.vy * cos) * tick,
                pose.rotation().radians() + cmd.omega * tick,
            )
            t += tick
        assert auto.is_complete(t), "auto never completed"
        assert abs(pose.x - 11.0) < 0.15 and abs(pose.y - 4.0) < 0.15, (
            f"missed final target: ({pose.x:.2f}, {pose.y:.2f})"
        )
        return t, min_mid_speed
    finally:
        auto.cancel()



def _path_length_m(poses) -> float:
    """Arc length of a sampled polyline, the observable size of one planning unit."""
    return sum(
        math.hypot(b.x - a.x, b.y - a.y)
        for a, b in zip(poses, poses[1:])
    )

@requires_native
def test_smooth_junction_carries_velocity_through_waypoint() -> None:
    with _facade():
        duration, min_mid_speed = _run_two_leg_auto(lambda c: c.arrival(Arrival.through(1.0)))
        # smooth(1.0) = carry min(maxV) fully through the junction: the robot
        # must never drop anywhere near rest around x=6.
        assert min_mid_speed > 3.0, (
            f"speed dropped to {min_mid_speed:.2f} m/s at the junction - "
            "Smooth is behaving like Stop"
        )
        # 10 m with one flow-through junction: near the 3.83 s kinematic
        # optimum, far under the ~5.2 s stop-at-waypoint time.
        assert duration < 4.6, f"took {duration:.2f} s - junction stop suspected"


@requires_native
def test_stop_junction_still_stops() -> None:
    with _facade():
        _, min_mid_speed = _run_two_leg_auto(lambda c: c.arrival(Arrival.STOP))
        assert min_mid_speed < 0.5, (
            f"Stop junction should brake to rest at the waypoint, "
            f"got {min_mid_speed:.2f} m/s"
        )


def _min_speed_near(points: list, corner: _Point, blend: float) -> float:
    """Drive through ``points`` and return the lowest commanded speed within
    1.5 m of ``corner``."""
    c = (Tempo.composer(_Pose(points[0].x, points[0].y, 0.0))
         .origin_alliance(Alliance.BLUE)
         .limits(TrajectoryConstraints(_VMAX, _AMAX, _AMAX))
            .arrival(Arrival.through(blend)))
    for p in points[1:]:
        c = c.to(p)
    auto = c._new_runtime_for_testing()
    pose = _Pose(points[0].x, points[0].y, 0.0)
    t, tick = 0.0, 0.02
    lowest = float("inf")
    try:
        while t <= 30.0:
            cmd = auto.tick(pose, t)
            if auto.phase in (auto.Phase.PRE_BLOCKING, auto.Phase.POST_BLOCKING):
                auto._notify_blocking_done(t)
                continue
            if auto.is_complete(t):
                break
            if math.hypot(pose.x - corner.x, pose.y - corner.y) < 1.5:
                lowest = min(lowest, math.hypot(cmd.vx, cmd.vy))
            cos, sin = math.cos(pose.rotation().radians()), math.sin(pose.rotation().radians())
            pose = _Pose(
                pose.x + (cmd.vx * cos - cmd.vy * sin) * tick,
                pose.y + (cmd.vx * sin + cmd.vy * cos) * tick,
                pose.rotation().radians() + cmd.omega * tick,
            )
            t += tick
        assert auto.is_complete(t), "auto never completed"
        return lowest
    finally:
        auto.cancel()


@requires_native
def test_smooth_junction_right_angle_corners_on_an_arc() -> None:
    """Merged groups drive a curved arc through a right-angle corner, so speed
    there is centripetal-limited: above rest and below vmax."""
    with _facade():
        corner = _Point(8.0, 4.0)
        lowest = _min_speed_near(
            [_Point(2.0, 4.0), corner, _Point(8.0, 7.0)], corner, 1.0)
        assert 0.5 < lowest < 3.5, (
            f"corner speed {lowest:.2f} m/s - expected a curvature-limited arc "
            "(>0.5: not a stop; <3.5: not teleporting the velocity vector)"
        )


@requires_native
def test_smooth_junction_shallow_angle_carries_partial_velocity() -> None:
    """a shallow bend keeps most of the carry velocity (cos-of-turn-angle scale)."""
    with _facade():
        corner = _Point(8.0, 4.0)
        # ~26 degree bend: cos = 0.89 -> carry ~3.6 m/s.
        lowest = _min_speed_near(
            [_Point(2.0, 4.0), corner, _Point(14.0, 7.0)], corner, 1.0)
        assert lowest > 2.0, (
            f"shallow bend should flow through, dropped to {lowest:.2f} m/s"
        )


@requires_native
def test_smooth_run_merges_into_one_flowing_plan() -> None:
    """two smooth-joined collinear segments = one via plan: total time near
    the one-shot optimum, far under stop-at-waypoint."""
    with _facade():
        duration, min_mid_speed = _run_two_leg_auto(lambda c: c.arrival(Arrival.through(1.0)))
        assert duration < 4.2, f"took {duration:.2f}s - not merged into one plan"
        assert min_mid_speed > 3.5, f"slowed mid-plan: {min_mid_speed:.2f} m/s"


@requires_native
def test_standard_segments_merge_and_drive_from_start_of_closed_loop() -> None:
    """a closed-loop group must leave its start before its arrival gate can finish."""
    from tempo.control_law import Control

    with _facade():
        auto = (Tempo.composer(_Pose(4.0, 4.0, 0.0))
                .origin_alliance(Alliance.BLUE)
                .limits(TrajectoryConstraints(_VMAX, _AMAX, _AMAX))
                    .arrival(Arrival.through(1.0)).control(Control.standard())
                .to(_Point(10.0, 4.0))
                .to(_Point(10.0, 7.0))
                .to(_Point(4.0, 7.0))
                .to(_Point(4.0, 4.0))  # back to the start -> closed loop
                ._new_runtime_for_testing())
        # all four standard legs must merge into ONE flow-through group. The
        # grouping lives in the core and is not visible from out here, so it is
        # read off the plan itself: one group is one trajectory spanning the
        # whole 18 m loop, where an unmerged first leg would be 6 m long.
        auto.tick(_Pose(4.0, 4.0, 0.0), 0.0)
        assert _path_length_m(auto._planned_poses(300)) > 15.0, (
            "expected one merged flow-through plan over the whole closed loop"
        )
        pose = _Pose(4.0, 4.0, 0.0)
        t, tick = 0.0, 0.02
        early_speed = 0.0
        max_dist_from_start = 0.0
        try:
            while t <= 30.0:
                cmd = auto.tick(pose, t)
                if auto.phase in (auto.Phase.PRE_BLOCKING, auto.Phase.POST_BLOCKING):
                    auto._notify_blocking_done(t)
                    continue
                if auto.is_complete(t):
                    break
                speed = math.hypot(cmd.vx, cmd.vy)
                if t <= 0.5:
                    early_speed = max(early_speed, speed)
                max_dist_from_start = max(
                    max_dist_from_start, math.hypot(pose.x - 4.0, pose.y - 4.0))
                cos, sin = math.cos(pose.rotation().radians()), math.sin(pose.rotation().radians())
                pose = _Pose(
                    pose.x + (cmd.vx * cos - cmd.vy * sin) * tick,
                    pose.y + (cmd.vx * sin + cmd.vy * cos) * tick,
                    pose.rotation().radians() + cmd.omega * tick,
                )
                t += tick
            assert early_speed > 0.5, (
                f"closed loop did not accelerate within 0.5 s: {early_speed} m/s"
            )
            assert auto.is_complete(t), "auto never completed"
            assert max_dist_from_start > 3.0, (
                f"robot never left the start region (max dist {max_dist_from_start:.2f} m)"
            )
            assert math.hypot(pose.x - 4.0, pose.y - 4.0) < 0.40, (
                f"did not return to the loop start: ({pose.x:.2f}, {pose.y:.2f})"
            )
        finally:
            auto.cancel()


@requires_native
def test_unmergeable_segments_keep_per_segment_behavior() -> None:
    with _facade():
        sentinel = object()
        auto = (Tempo.composer(_Pose(1.0, 4.0, 0.0))
                .origin_alliance(Alliance.BLUE)
                .limits(TrajectoryConstraints(_VMAX, _AMAX, _AMAX))
                    .arrival(Arrival.through(1.0))
                .to(_Point(6.0, 4.0))
                .to(_Point(11.0, 4.0)).run_before(sentinel)
                ._new_runtime_for_testing())
        pose = _Pose(1.0, 4.0, 0.0)
        t, tick = 0.0, 0.02
        collected = []
        try:
            while t <= 30.0:
                cmd = auto.tick(pose, t)
                if auto.phase in (auto.Phase.PRE_BLOCKING, auto.Phase.POST_BLOCKING):
                    collected += auto._drain_pending_blocking_commands()
                    auto._notify_blocking_done(t)
                    continue
                if auto.is_complete(t):
                    break
                cos, sin = math.cos(pose.rotation().radians()), math.sin(pose.rotation().radians())
                pose = _Pose(
                    pose.x + (cmd.vx * cos - cmd.vy * sin) * tick,
                    pose.y + (cmd.vx * sin + cmd.vy * cos) * tick,
                    pose.rotation().radians() + cmd.omega * tick,
                )
                t += tick
            assert auto.is_complete(t)
            assert sentinel in collected, "blocking run_before was not surfaced"
            assert abs(pose.x - 11.0) < 0.15 and abs(pose.y - 4.0) < 0.15
        finally:
            auto.cancel()


@requires_native
def test_tolerance_arrival_does_not_terminate_merged_group_at_interior_via() -> None:
    """the WPILib adapter calls notify_segment_arrived_by_tolerance()
    whenever the robot is within the configured tolerance of
    current_segment_target().  Inside a
    merged Smooth group, current_segment_target() tracks the interior leg's target.
    the merged arc passes through each via, so that notification can land
    mid-group, where acting on it would end the entire driving phase early.

    Route (2,4)->(8,4)->(8,7) merged into one group, with a
    generous-but-realistic global tolerance of 0.30 m (teams configure this in
    TempoConfig; merged groups must survive any value). At 4 m/s the robot
    enters the 0.30 m radius around the corner via before the via's planned
    crossing time, so the segment index is still interior when the adapter's
    tolerance check fires. A notification taken there splinters the group:
    the remainder replans as a fresh segment that corners at a hard vertex
    (angle-clamped to rest at 90 degrees), destroying the arc. The merged plan
    must instead survive and carry curvature-limited speed through the corner.

    the loop below mimics the adapter's per-tick order: tick() first, then
    the tolerance check."""
    with _facade():
        corner = _Point(8.0, 4.0)
        auto = (Tempo.composer(_Pose(2.0, 4.0, 0.0))
                .origin_alliance(Alliance.BLUE)
                .limits(TrajectoryConstraints(_VMAX, _AMAX, _AMAX))
                    .arrival(Arrival.through(1.0))
                .to(corner)
                .to(_Point(8.0, 7.0))
                ._new_runtime_for_testing())
        # sanity: both legs must merge into one group. Read off the plan, which
        # is where merging is observable: a merged plan runs through the
        # corner to the far target, an unmerged one stops at the corner.
        auto.tick(_Pose(2.0, 4.0, 0.0), 0.0)
        merged = auto._planned_poses(300)
        assert merged, "the route produced no plan"
        assert math.hypot(merged[-1].x - 8.0, merged[-1].y - 7.0) < 0.35, (
            f"expected one merged plan ending at (8, 7), got "
            f"({merged[-1].x:.2f}, {merged[-1].y:.2f})"
        )
        pose = _Pose(2.0, 4.0, 0.0)
        t, tick = 0.0, 0.02
        _TOL = 0.30  # a realistic team-configured global tolerance (see docstring)
        lowest_near_corner = float("inf")
        try:
            while t <= 30.0:
                cmd = auto.tick(pose, t)
                if auto.phase in (auto.Phase.PRE_BLOCKING, auto.Phase.POST_BLOCKING):
                    auto._notify_blocking_done(t)
                    continue
                if auto.is_complete(t):
                    break
                # Mimic the adapter: check tolerance against the current segment target.
                target = auto._current_segment_target()
                if target is not None:
                    dist = math.hypot(pose.x - target.x, pose.y - target.y)
                    if dist <= _TOL:
                        auto._notify_segment_arrived_by_tolerance(t)
                if math.hypot(pose.x - corner.x, pose.y - corner.y) < 1.5:
                    lowest_near_corner = min(
                        lowest_near_corner, math.hypot(cmd.vx, cmd.vy))
                cos, sin = math.cos(pose.rotation().radians()), math.sin(pose.rotation().radians())
                pose = _Pose(
                    pose.x + (cmd.vx * cos - cmd.vy * sin) * tick,
                    pose.y + (cmd.vx * sin + cmd.vy * cos) * tick,
                    pose.rotation().radians() + cmd.omega * tick,
                )
                t += tick
            assert auto.is_complete(t), "auto never completed"
            # the merged arc must survive the adapter's tolerance checks: a
            # splintered group corners at a vertex and drops to ~0 m/s here.
            assert lowest_near_corner > 0.5, (
                f"corner speed {lowest_near_corner:.2f} m/s - the tolerance "
                "notification splintered the merged group at the interior via"
            )
            # tolerance arrival at the final target ends the route.
            assert math.hypot(pose.x - 8.0, pose.y - 7.0) < 0.35, (
                f"missed final target: ({pose.x:.2f}, {pose.y:.2f})"
            )
        finally:
            auto.cancel()


@requires_native
def test_smooth_run_during_fires_after_via_crossed() -> None:
    """run_during on segment 2 fires only after the robot passes x > 5.5
    (the via at x=6 has been crossed).  The command must appear via
    drain_pending_schedule_commands() after the via crossing, not before."""
    with _facade():
        marker = object()
        auto = (Tempo.composer(_Pose(1.0, 4.0, 0.0))
                .origin_alliance(Alliance.BLUE)
                .limits(TrajectoryConstraints(_VMAX, _AMAX, _AMAX))
                    .arrival(Arrival.through(1.0))
                .to(_Point(6.0, 4.0))
                .to(_Point(11.0, 4.0)).run(0, 1, marker)
                ._new_runtime_for_testing())
        pose = _Pose(1.0, 4.0, 0.0)
        t, tick = 0.0, 0.02
        fired_at_x = None
        try:
            while t <= 30.0:
                cmd = auto.tick(pose, t)
                if auto.phase in (auto.Phase.PRE_BLOCKING, auto.Phase.POST_BLOCKING):
                    auto._notify_blocking_done(t)
                    continue
                if auto.is_complete(t):
                    break
                scheduled = auto._drain_pending_schedule_commands()
                if marker in scheduled and fired_at_x is None:
                    fired_at_x = pose.x
                cos, sin = math.cos(pose.rotation().radians()), math.sin(pose.rotation().radians())
                pose = _Pose(
                    pose.x + (cmd.vx * cos - cmd.vy * sin) * tick,
                    pose.y + (cmd.vx * sin + cmd.vy * cos) * tick,
                    pose.rotation().radians() + cmd.omega * tick,
                )
                t += tick
            assert auto.is_complete(t), "auto never completed"
            assert fired_at_x is not None, (
                "run_during marker was never fired: check via advancement in _tick_driving"
            )
            assert fired_at_x > 5.5, (
                f"run_during marker fired too early at x={fired_at_x:.2f} "
                f"(expected after via at x=6)"
            )
        finally:
            auto.cancel()


def test_a_junction_refuses_a_value_that_is_not_a_number():
    import pytest
    for fraction in (0.0, 1.5, math.nan):
        with pytest.raises(ValueError, match=r"velocity_fraction must be in \(0, 1\]; got"):
            Junction.smooth(fraction)
    for seconds in (-0.1, math.nan):
        with pytest.raises(ValueError, match="duration_s must be non-negative; got"):
            Junction.wait(seconds)
