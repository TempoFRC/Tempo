"""
timing regression tests for TempoAuto, driven through the core sequencer.

two properties are pinned here: every leg after the first is planned from the
robot's current pose rather than from the auto start pose, and a ``run_before``
command's duration is not charged to the leg's trajectory clock.

both are pinned through what reaches the robot, since there is no host phase
machine whose ``Replanner.build`` arguments could be spied on: a leg whose clock
started too early does not drive, and a leg planned from the wrong pose starts
somewhere else.
"""

from __future__ import annotations

import math

from tempo.alliance import Alliance
from tempo.arrival import Arrival
from tempo.composer import Composer
from tempo.tempo_auto import TempoAuto
from tempo._geometry import _Point, _Pose


START = _Pose(5.0, 10.0, 0.0)


class BlockingCommand:
    """Simulates a WPILib command that takes `delay_s` seconds to finish."""

    def __init__(self, delay_s: float):
        self.delay_s = delay_s
        self.started_at: float | None = None

    def start(self, now: float) -> None:
        if self.started_at is None:
            self.started_at = now

    def is_done(self, now: float) -> bool:
        return self.started_at is not None and (now - self.started_at) >= self.delay_s


def _runtime(route):
    return route._new_runtime(route._freeze())


def _run_with_blocking_cmds(auto, total_time: float = 15.0, dt: float = 0.02):
    """
    run the auto for up to `total_time` seconds, simulating the wrapper's
    blocking command logic.

    returns (final_pose, total_drive_ticks, elapsed_time).
    """
    now = 0.0
    pose = START
    active_blocking: list[BlockingCommand] = []
    total_drive_ticks = 0

    while not auto.is_complete(now) and now < total_time:
        speeds = auto.tick(pose, now)

        if auto.phase == TempoAuto.Phase.DRIVING:
            pose = _Pose(
                pose.x + speeds.vx * dt,
                pose.y + speeds.vy * dt,
                pose.rotation().radians() + speeds.omega * dt,
            )
            total_drive_ticks += 1

        if auto.phase in (TempoAuto.Phase.PRE_BLOCKING, TempoAuto.Phase.POST_BLOCKING):
            for cmd in auto._drain_pending_blocking_commands():
                if isinstance(cmd, BlockingCommand):
                    cmd.start(now)
                    active_blocking.append(cmd)

            active_blocking = [c for c in active_blocking if not c.is_done(now)]
            if not active_blocking:
                auto._notify_blocking_done(now)

        now += dt

    return pose, total_drive_ticks, now


# run_before and the trajectory clock

def test_long_run_before_does_not_skip_segment(minimal_pack):
    """
    a run_before that takes 3 s does not consume the leg's trajectory clock.
    the plan is built at DRIVING entry, so the clock starts there; a clock
    started at PRE_BLOCKING entry would read as complete on the first driving
    tick and the leg would be skipped.
    """
    long_cmd = BlockingCommand(delay_s=3.0)
    route = Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
    route.to(_Point(13.0, 10.0)).run_before(long_cmd)
    auto = _runtime(route)
    try:
        pose, drive_ticks, _elapsed = _run_with_blocking_cmds(auto)

        assert long_cmd.started_at is not None, "run_before was never handed over"
        assert drive_ticks > 5, (
            f"Only {drive_ticks} drive ticks: the trajectory read as complete "
            f"before a single DRIVING tick, so the segment was skipped."
        )
        assert pose.x > START.x + 1.0, (
            f"Robot barely moved (x={pose.x:.2f}). Segment was effectively skipped."
        )
    finally:
        auto.close()


# per-leg planning origin

def test_second_segment_planned_from_current_pose(minimal_pack):
    """
    in a two-segment auto, segment 1 is planned from the robot's pose when
    segment 0 finishes, not from the auto start pose. Pinned on the head of leg
    1's planned path, which is where its plan begins.
    """
    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(10.0, 10.0)).arrival(Arrival.STOP)
             .to(_Point(15.0, 10.0)))
    auto = _runtime(route)
    try:
        now = 0.0
        pose = START
        while auto._current_segment < 1 and now < 15.0:
            speeds = auto.tick(pose, now)
            if auto.phase == TempoAuto.Phase.DRIVING:
                pose = _Pose(
                    pose.x + speeds.vx * 0.02,
                    pose.y + speeds.vy * 0.02,
                    pose.rotation().radians() + speeds.omega * 0.02)
            if auto.phase in (TempoAuto.Phase.PRE_BLOCKING,
                              TempoAuto.Phase.POST_BLOCKING):
                auto._drain_pending_blocking_commands()
                auto._notify_blocking_done(now)
            now += 0.02
        assert auto._current_segment == 1, "leg 0 never handed over"

        while auto.phase is not TempoAuto.Phase.DRIVING and now < 15.0:
            auto.tick(pose, now)
            if auto.phase in (TempoAuto.Phase.PRE_BLOCKING,
                              TempoAuto.Phase.POST_BLOCKING):
                auto._drain_pending_blocking_commands()
                auto._notify_blocking_done(now)
            now += 0.02

        planned = auto._planned_poses(2)
        assert planned, "leg 1 has no planned path"
        head = planned[0]
        assert math.hypot(head.x - pose.x, head.y - pose.y) < 0.5, (
            f"Segment 1 planned from ({head.x:.2f}, {head.y:.2f}), not from the "
            f"robot at ({pose.x:.2f}, {pose.y:.2f})."
        )
        assert head.x > START.x + 1.0, (
            "Segment 1 was planned from the auto start pose."
        )
    finally:
        auto.close()
