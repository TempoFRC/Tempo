"""Python parity for Field and TempoAuto.

SimRun/SimAssert drive a full Composer route, whose freeze path runs through
``tempo.wpi`` and needs commands2, so those tests use ``importorskip``.
Native-only tests run without commands2.
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from tempo import Field
from tempo._geometry import _Point, _Pose

from .conftest import requires_native


@requires_native
def test_field_is_one_noun_over_the_pack(minimal_pack):
    assert Field.length() == 20.0
    assert Field.width() == 20.0
    center = Field.center()
    mirrored = Field.mirror(_Point(2.0, center.y))
    assert mirrored.x == pytest.approx(2.0 * center.x - 2.0)
    assert mirrored.y == pytest.approx(center.y)


@requires_native
def test_sim_run_drives_the_whole_route(minimal_pack):
    pytest.importorskip("commands2")  # freeze path runs through tempo.wpi
    from tempo import Alliance, SimAssert, SimRun, Tempo

    route = (
        Tempo.composer(_Pose(2.0, 10.0, 0.0))
        .origin_alliance(Alliance.NEUTRAL)
        .to(_Point(6.0, 10.0))
    )
    run = SimRun.of(route).go()
    assert run.duration_s > 0.5
    assert math.hypot(run.final_pose.x - 6.0, run.final_pose.y - 10.0) < 0.5

    route2 = (
        Tempo.composer(_Pose(2.0, 10.0, 0.0))
        .origin_alliance(Alliance.NEUTRAL)
        .to(_Point(6.0, 10.0))
    )
    with pytest.raises(AssertionError, match="bound"):
        SimAssert.that(route2).finishes_within(0.1).check()


def test_a_failed_physics_step_fails_the_run_instead_of_repeating_a_tick():
    # the core reports 0 from tempo_sim_physics_step only after a panic inside
    # the step, which leaves the output buffer holding the previous tick. Java
    # and C++ fail the run on the same status.
    from tempo.sim.sim_run import _require_stepped
    from tempo.types import TempoException

    _require_stepped(1)
    with pytest.raises(TempoException) as failure:
        _require_stepped(0)
    assert str(failure.value).startswith("tempo: sim physics step failed: ")


@requires_native
def test_a_shoved_auto_reports_its_replans(minimal_pack):
    pytest.importorskip("commands2")  # freeze path runs through tempo.wpi
    from tempo import Alliance
    from tempo.composer import Composer

    auto = (
        Composer.start_at(_Pose(2.0, 10.0, 0.0))
        .origin_alliance(Alliance.NEUTRAL)
        .to(_Point(10.0, 10.0))
        ._new_runtime_for_testing()
    )
    try:
        pose = _Pose(2.0, 10.0, 0.0)
        t = 0.0
        for _ in range(50):
            if auto.phase == auto.Phase.DRIVING:
                break
            auto.tick(pose, t)
            if auto.phase in (auto.Phase.PRE_BLOCKING, auto.Phase.POST_BLOCKING):
                auto._drain_pending_blocking_commands()
                auto._notify_blocking_done(t)
            t += 0.02
        assert auto.phase == auto.Phase.DRIVING
        assert auto.replans() == 0
        assert auto.last_replan_at() is None

        for _ in range(10):
            cmd = auto.tick(pose, t)
            pose = _Pose(pose.x + cmd.vx * 0.02, pose.y + cmd.vy * 0.02,
                          pose.rotation().radians())
            t += 0.02
        pose = _Pose(pose.x, pose.y + 2.0, pose.rotation().radians())  # the shove
        for _ in range(30):
            cmd = auto.tick(pose, t)
            pose = _Pose(pose.x + cmd.vx * 0.02, pose.y + cmd.vy * 0.02,
                          pose.rotation().radians())
            t += 0.02

        assert auto.replans() >= 1, "a 2 m shove must trigger a replan"
        assert auto.last_replan_at() is not None
        assert not auto.replan_failed()
    finally:
        auto.close()


@requires_native
def test_apply_gains_changes_the_live_correction(minimal_pack):
    from tempo._heading_spec import HeadingSpec
    from tempo.alliance import Alliance
    from tempo.replanner import Replanner
    from tempo.tempo_facade import Tempo
    from tempo.types import FollowerGains

    r = Replanner.build(
        Tempo.pack(), Tempo.config(), Alliance.NEUTRAL, HeadingSpec.hold(0.0),
        _Pose(2.0, 10.0, 0.0), _Point(10.0, 10.0), 0.0)
    try:
        off = _Pose(3.0, 10.5, 0.0)  # off-path: PID corrects toward the path
        with_pid = r.tick(off, 0.2)
        r._set_gains(FollowerGains(0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
        without_pid = r.tick(off, 0.22)
        assert abs(with_pid.vy - without_pid.vy) > 1e-6, (
            f"zeroing the PID live must change the correction "
            f"({with_pid.vy} vs {without_pid.vy})")
    finally:
        r.close()
