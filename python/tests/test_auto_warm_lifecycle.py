"""preparation and invalid sensor frames cannot consume runtime behavior."""

import math

import pytest

from tempo import Alliance, Composer, Condition, Control
from tempo._geometry import _Point, _Pose, as_speeds
from tempo.tempo_auto import TempoAuto
from tempo._geometry import _Speeds

from .conftest import requires_native

START = _Pose(2.0, 5.0, 0.0)


@requires_native
def test_warm_cannot_resurrect_cancelled_unstarted_runtime(minimal_pack):
    auto = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
            .to(_Point(6, 5))._new_runtime_for_testing())
    try:
        auto.cancel()
        auto.warm()
        assert auto.phase is TempoAuto.Phase.CANCELLED
        assert auto.is_complete(0.0)
        assert as_speeds(auto.tick(START, 0.0)) == _Speeds.ZERO
        assert auto._native_rt is None
    finally:
        auto.close()


@requires_native
def test_warm_never_samples_guards_or_runs_control_hooks(minimal_pack):
    calls = []
    enabled = [False]

    def guard():
        calls.append("guard")
        return not enabled[0]

    def hook(context):
        calls.append("hook")
        return context.suggested

    def route():
        return (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
                .control(Control.custom(hook)).to(_Point(6, 5))
                .end_when(guard).run(Condition.match_time(0), "start")
                .to(_Point(8, 5))._new_runtime_for_testing())

    warmed, cold = route(), route()
    try:
        warmed.warm()
        warmed.warm()
        assert calls == []
        assert warmed.phase is TempoAuto.Phase.NOT_STARTED
        assert warmed._current_segment == 0
        assert warmed._planned_poses(8)
        assert warmed._drain_pending_schedule_commands() == []
        assert math.isnan(warmed._auto_start_time_s)
        enabled[0] = True
        for now in [12.0, 12.02, 12.1]:
            assert warmed.tick(START, now) == cold.tick(START, now)
            assert warmed._current_segment == cold._current_segment == 0
            assert warmed._drain_pending_schedule_commands() == cold._drain_pending_schedule_commands()
    finally:
        warmed.close()
        cold.close()


@requires_native
def test_warm_does_not_offer_blocking_hooks_until_first_tick(minimal_pack):
    auto = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
            .to(_Point(6, 5)).run_before("prepare")
            ._new_runtime_for_testing())
    try:
        auto.warm()
        assert auto._drain_pending_blocking_commands() == []
        auto.tick(START, 15.0)
        assert auto._drain_pending_blocking_commands() == ["prepare"]
    finally:
        auto.close()


@requires_native
@pytest.mark.parametrize("started", [False, True])
def test_nonfinite_ticks_run_no_robot_code_and_only_a_finite_clock_starts_the_auto(
        minimal_pack, started):
    calls = []

    def guard():
        calls.append("guard")
        return False

    def hook(_):
        calls.append("hook")
        return _Speeds(1.0, 0.0, 0.0)

    # a leg's Condition.when trigger, an aim's when activation and an aim supplier
    sampled = {"when": 0, "aim_when": 0, "supplier": 0}

    def counted(name, answer):
        def call():
            sampled[name] += 1
            return answer
        return call

    auto = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
            .control(Control.custom(hook)).to(_Point(6, 5))
            .end_when(guard)
            .run(Condition.when(counted("when", False)), object())
            .aim_target(Condition.when(counted("aim_when", False)), _Point(6, 9))
            .aim_target(counted("supplier", 0.0))
            ._new_runtime_for_testing())
    try:
        if started:
            auto.tick(START, 10.0)
            assert all(count > 0 for count in sampled.values()), sampled
        calls.clear()
        sampled.update(dict.fromkeys(sampled, 0))
        for now in (math.nan, math.inf):
            assert as_speeds(auto.tick(START, now)) == _Speeds.ZERO
            assert calls == []
        if not started:
            assert math.isnan(auto._auto_start_time_s)
        # a tick without a pose is a loop of the auto: it starts the auto clock,
        # and still runs no end_when guard or controller.
        for pose in (_Pose(math.nan, 5, 0), _Pose(2, 5, math.nan)):
            assert as_speeds(auto.tick(pose, 10.02)) == _Speeds.ZERO
            assert calls == []
        assert auto._auto_start_time_s == (10.0 if started else 10.02)
        assert sampled == {"when": 0, "aim_when": 0, "supplier": 0}
        assert as_speeds(auto.tick(START, 10.04)) == _Speeds(1.0, 0.0, 0.0)
        assert calls == ["guard", "hook"]
        assert all(count > 0 for count in sampled.values()), sampled
    finally:
        auto.close()
