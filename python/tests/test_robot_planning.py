"""a route command whose runtime plans in the core's robot mode, where no tick
plans: a leg start whose plan a worker has not made holds, reading WAITING,
while a robot that was moving slows within the leg's acceleration limit, and a
leg whose plan cannot be taken at blocking-done holds in its blocking phase
until a worker plans it from where the robot stands.

the suite replays (``TEMPO_PLANNING_MODE=replay``), so the command's runtime
asks for the robot mode itself, with no wait on a worker, so every plan not
made before its tick holds for at least that tick. Mirrors the Java
``TempoCommandRobotPlanningTest``.
"""

from __future__ import annotations

import ctypes
import math

import pytest

# the robotpy stack is optional; CI installs pytest only. These tests import it at
# module scope, so collection must skip rather than error when it is absent.
pytest.importorskip("commands2")

import commands2  # type: ignore[import]

from tempo import Alliance, Arrival, Composer
from tempo._geometry import _Point, _Pose
from tempo._native import _lib
from tempo.tempo_auto import TempoAuto

from ._setlist_harness import DT, harness  # noqa: F401  (fixture)

_CLOSE, _HELD, _RELEASE, _REMOVE = 0, 1, 2, 3


def _plan_gate(op: int) -> int:
    """the core's test-only plan gate on this thread's planning jobs: while
    closed, each job the thread submits waits in the gate, holding no worker,
    until released; a release returns 0 once every held plan has landed."""
    gate = _lib.tempo_test_plan_gate_v1
    gate.restype = ctypes.c_uint32
    gate.argtypes = [ctypes.c_uint32]
    return gate(op)


def test_a_robot_runtime_holds_at_blocking_done_and_coasts_into_a_held_leg(harness):
    from tempo.wpi.tempo_command import TempoCommand
    from tempo._geometry import as_pose, out_pose

    # no look-ahead plans, so each leg start asks a worker for its plan; the
    # first leg's runBefore ends at once, and a stop at the first target, which
    # a robot that trails its commands reaches within tolerance still slowing
    path = (Composer.start_at(_Pose(2.0, 2.0, 0.0)).origin_alliance(Alliance.NEUTRAL)
            .preplan_ahead(0)
            .to(_Point(8.0, 2.0)).run_before(commands2.InstantCommand())
            .arrival(Arrival.STOP)
            .to(_Point(14.0, 2.0)))
    held_at_blocking_done = []

    def runtime():
        auto = path._new_runtime_for_testing()
        auto._robot_planning(0.0)
        notify = auto._notify_blocking_done

        def notified(now_s: float) -> None:
            notify(now_s)
            if auto._current_segment == 0:
                # the plan from where the robot stands is a worker's, so the
                # leg stays in its blocking phase until a later tick takes it
                held_at_blocking_done.append(auto.phase is TempoAuto.Phase.PRE_BLOCKING)

        auto._notify_blocking_done = notified
        return auto

    from ._robotpy import ChassisSpeeds

    def delivered(speeds) -> None:
        # the drivetrain delivers 85% of each command
        harness._command(ChassisSpeeds(0.85 * speeds.vx, 0.85 * speeds.vy, speeds.omega))

    command = TempoCommand(
        harness.drive, lambda: out_pose(harness.pose()),
        lambda pose: harness.place(as_pose(pose)), delivered,
        runtime, "force_no_reset", _clock=lambda: harness.t, _scheduler=harness.scheduler)
    # 0.5 m off the authored start, so blocking-done cannot take the plan made
    # from that start
    harness.place(_Pose(2.0, 2.5, 0.0))
    seen = []
    # a plan is held in the gate until the tick the test waits for has been
    # seen: the first leg's plan from where the robot stands once
    # blocking-done is signalled, and the second leg's while the robot is still
    # moving. Every other plan the first leg asks for is released as it is
    # held. A release returns once the plan has landed, so the next tick takes
    # it before simulated time moves on.
    held = {"in_blocking": False, "while_moving": False}

    def every_loop() -> None:
        auto = command._auto
        seen.append((auto.phase, auto._current_segment))
        if held["while_moving"] or _plan_gate(_HELD) == 0:
            return
        segment = auto._current_segment
        blocking = (segment == 0 and bool(held_at_blocking_done)
                    and auto.phase is TempoAuto.Phase.PRE_BLOCKING)
        moving = (segment == 1 and auto.phase is TempoAuto.Phase.WAITING
                  and math.hypot(harness._speeds.vx, harness._speeds.vy) > 0.0)
        if blocking or moving or segment == 0:
            assert _plan_gate(_RELEASE) == 0, "a held plan did not land"
            held["in_blocking"] = held["in_blocking"] or blocking
            held["while_moving"] = moving
            if not moving:
                _plan_gate(_CLOSE)

    _plan_gate(_CLOSE)
    try:
        assert harness.run(command, 0, 30.0, every_loop), "the route ends"
    finally:
        _plan_gate(_REMOVE)
    assert held["in_blocking"], "the first leg's plan was held past blocking-done"
    assert held["while_moving"], "the second leg's plan was held while the robot moved"
    assert held_at_blocking_done and held_at_blocking_done[0], \
        "the first leg held in its blocking phase"
    limit = 6.0
    coasting = 0
    worst = 0.0
    previous = None
    for (phase, segment), tick in zip(seen, harness.ticks):
        speeds = tick.speeds
        heading = tick.pose.heading_rad
        field = (speeds.vx * math.cos(heading) - speeds.vy * math.sin(heading),
                 speeds.vx * math.sin(heading) + speeds.vy * math.cos(heading))
        if phase is TempoAuto.Phase.WAITING and segment == 1:
            if math.hypot(*field) > 0.0:
                coasting += 1
            if previous is not None:
                worst = max(worst, math.hypot(field[0] - previous[0],
                                              field[1] - previous[1]) / DT)
        previous = field
    assert coasting > 0, "the robot coasted into the second leg's hold"
    assert worst <= limit + 1e-6, f"a held tick changed the command at {worst} m/s²"
    assert math.hypot(harness.pose().x_m - 14.0, harness.pose().y_m - 2.0) < 0.1
