"""a config section given a callable in place of a number reads it when the
config resolves, and the poller installs a rebuilt config when a callable
answers something new, at most every 200 ms. Mirrors Java LiveConfigTest and
LiveLimitsTest."""

from __future__ import annotations

from dataclasses import replace

import pytest

from tempo import _live_config
from tempo.alliance import Alliance
from tempo.composer import Composer
from tempo.config import (
    LimitsConfigs, MecanumConfigs, ModuleConfigs, RobotFootprint, TankConfigs, TankSideConfigs,
    TempoConfig,
)
from tempo.speed import Speed
from tempo.tempo_facade import Tempo
from tempo.types import FollowerGains, PIDConstants, TrajectoryConstraints
from tempo._geometry import _Point, _Pose

from .conftest import requires_native


@pytest.fixture(autouse=True)
def _reset():
    yield
    _live_config._reset_for_testing()
    Tempo._active_config = None


def _written(limits, pid=None):
    config = (TempoConfig().with_mecanum(MecanumConfigs())
              .with_footprint(RobotFootprint.circle(0.4)).with_limits(limits))
    return config if pid is None else config.with_pid(*pid)


def _mecanum(limits, pid=None):
    return _written(limits, pid)._resolved()


def _install(config):
    Tempo._active_config = config
    return config


def test_a_config_of_plain_numbers_is_not_live():
    config = _mecanum(LimitsConfigs.of(TrajectoryConstraints(5.0, 6.0, 7.0)), (5.0, 4.0))
    assert not _live_config.is_live(config)


def test_callables_are_read_when_the_config_resolves():
    config = (_written(LimitsConfigs().max_velocity(lambda: 3.0).max_acceleration(4.0))
        .with_tunable_pid(lambda: PIDConstants(5.0, 0.0, 0.2), lambda: PIDConstants(3.0))
        .with_tolerance(lambda: 0.08, lambda: 0.1)
        .with_obstacle_margin(lambda: 0.2)
        )._resolved()
    assert _live_config.is_live(config)
    assert config.gains == FollowerGains(5.0, 0.0, 0.2, 3.0, 0.0, 0.0)
    assert config.constraints.max_velocity_mps == 3.0
    assert config.default_translation_tolerance_m == 0.08
    assert config.default_rotation_tolerance_rad == 0.1
    assert config.obstacle_margin_m == 0.2


def test_a_changed_callable_installs_a_rebuilt_config():
    kp, speed, margin = [5.0], [3.0], [0.1]
    before = _install(_written(
            LimitsConfigs().max_velocity(lambda: speed[0]).max_acceleration(4.0),
            (lambda: kp[0], 3.0))
        .with_obstacle_margin(lambda: margin[0])
        ._resolved())
    assert not _live_config.poll_now()
    assert Tempo._active_config is before

    kp[0], speed[0], margin[0] = 7.0, 2.5, 0.0
    assert _live_config.poll_now()
    after = Tempo._active_config
    assert after is not before
    assert after.gains.kp_xy == 7.0
    assert after.constraints.max_velocity_mps == 2.5
    assert after.obstacle_margin_m == 0.0
    assert _live_config.is_live(after), "a rebuilt config stays live"
    assert not _live_config.same_planning(before, after)


def test_a_gain_change_alone_leaves_planning_as_it_was():
    kp = [5.0]
    before = _install(_mecanum(LimitsConfigs.of(TrajectoryConstraints(5.0, 6.0, 7.0)),
                               (lambda: kp[0], 3.0)))
    kp[0] = 9.0
    assert _live_config.poll_now()
    assert _live_config.same_planning(before, Tempo._active_config)


def test_sample_at_most_every_200_milliseconds():
    reads = [0]

    def kp():
        reads[0] += 1
        return 5.0

    _install(_mecanum(LimitsConfigs.of(TrajectoryConstraints(5.0, 6.0, 7.0)), (kp, 3.0)))
    at_build = reads[0]
    for tick in range(50):
        _live_config.poll(tick * 0.02)
    # one second of 20 ms ticks samples at 0, 200, 400, 600 and 800 ms.
    assert reads[0] - at_build == 5


def test_an_invalid_live_value_keeps_the_active_config():
    tolerance = [0.05]
    before = _install(_written(LimitsConfigs.of(TrajectoryConstraints(5.0, 6.0, 7.0)))
                      .with_tolerance(lambda: tolerance[0], 0.05)._resolved())
    tolerance[0] = -1.0
    assert not _live_config.poll_now()
    assert Tempo._active_config is before
    tolerance[0] = 0.1
    assert _live_config.poll_now()
    assert Tempo._active_config.default_translation_tolerance_m == 0.1


def test_a_plain_number_given_after_a_callable_is_not_live():
    config = (_written(LimitsConfigs.of(TrajectoryConstraints(5.0, 6.0, 7.0)))
              .with_tolerance(lambda: 0.08, lambda: 0.1)
              .with_tolerance(0.05, 0.05)
              )._resolved()
    assert not _live_config.is_live(config)


def test_an_invalid_callable_value_at_resolve_raises():
    with pytest.raises(ValueError):
        (_written(LimitsConfigs.of(TrajectoryConstraints(5.0, 6.0, 7.0)))
         .with_tolerance(lambda: float("nan"), 0.05))._resolved()


@requires_native
def test_a_leg_at_a_speed_takes_the_live_limit_and_explicit_limits_stay(minimal_pack):
    speed = [3.0]
    _install(_mecanum(LimitsConfigs().max_velocity(lambda: speed[0])
                      .max_acceleration(4.0)))
    route = (Composer.start_at(_Pose(2.0, 2.0, 0.0)).origin_alliance(Alliance.BLUE)
             .to(_Point(4.0, 2.0))
             .speed(Speed.CAREFUL).to(_Point(6.0, 2.0))
             .limits(1.0, 1.0, 1.0).to(_Point(8.0, 2.0)))
    first = route._new_runtime_for_testing()
    assert first._segments[0].constraints.max_velocity_mps == pytest.approx(3.0)
    first.close()
    speed[0] = 2.0
    assert _live_config.poll_now()
    second = route._new_runtime_for_testing()
    try:
        legs = second._segments
        assert legs[0].constraints.max_velocity_mps == pytest.approx(2.0)
        assert legs[1].constraints == Speed.CAREFUL.constraints()
        assert legs[2].constraints.max_velocity_mps == pytest.approx(1.0)
    finally:
        second.close()


class _FakeMotor:
    """duck-typed DCMotor: wheel-side torque = stall torque * reduction."""

    def __init__(self, stall_torque_nm: float = 7.09, reduction: float = 1.0):
        self._stall = stall_torque_nm
        self._reduction = reduction

    def withReduction(self, ratio: float) -> "_FakeMotor":
        return _FakeMotor(self._stall, self._reduction * ratio)

    def torque(self, _current_a: float) -> float:
        return self._stall * self._reduction


def _tank_run(retuned):
    """a tank route started off its path, retuned at tick 40 when ``retuned`` is given."""
    side = (TankSideConfigs().motor(_FakeMotor()).ratio(8.0).motor_count(2)
            .wheel_radius(0.0762).stator_current_limit(60.0))
    _install((TempoConfig()
              .with_tank(TankConfigs().left(side).right(side).top_speed(4.3).track_width(0.6))
              .with_mass(54.0)
              .with_footprint(RobotFootprint.circle(0.3))
              .with_limits(LimitsConfigs.of(TrajectoryConstraints(5.0, 6.0, 7.0)))
              .with_pid(8.0, 6.0))._resolved())
    route = (Composer.start_at(_Pose(2.0, 2.0, 0.0)).origin_alliance(Alliance.BLUE)
             .to(_Point(7.0, 2.0)))
    auto = route._new_runtime_for_testing()
    import math
    try:
        x, y, heading = 2.0, 2.15, 0.1
        out = []
        t = 0.0
        for i in range(90):
            if i == 40 and retuned is not None:
                auto.apply_gains(retuned)
            cmd = auto.tick(_Pose(x, y, heading), t)
            out.append((cmd.vx, cmd.omega))
            # a plant that answers 80% of the command, so feedback has error to correct.
            v, w = 0.8 * cmd.vx, 0.8 * cmd.omega
            x += v * math.cos(heading) * 0.02
            y += v * math.sin(heading) * 0.02
            heading += w * 0.02
            t += 0.02
        return out
    finally:
        auto.close()


@requires_native
def test_live_gains_retune_a_running_tank_route(minimal_pack):
    untouched = _tank_run(None)
    retuned = _tank_run(FollowerGains(2.0, 0.0, 0.0, 1.5, 0.0, 0.0))
    assert untouched[:40] == retuned[:40]
    assert any(abs(a[0] - b[0]) > 1e-6 or abs(a[1] - b[1]) > 1e-6
               for a, b in zip(untouched[40:], retuned[40:]))


def test_a_swerve_turn_limit_is_live_in_the_robot_wide_cap():
    reads = [0]
    rate = [3.0]

    def live():
        reads[0] += 1
        return rate[0]

    module = (ModuleConfigs().wheel_radius(0.0508).top_speed(4.5).cof(1.1).motor(_FakeMotor())
              .ratio(6.75).stator_current_limit(60.0))
    _install((TempoConfig().with_module(module).with_mass(55.0)
              .with_module_offsets((0.3, 0.3), (0.3, -0.3), (-0.3, 0.3), (-0.3, -0.3))
              .with_footprint(RobotFootprint.circle(0.46))
              .with_limits(LimitsConfigs.of(TrajectoryConstraints(5.0, 6.0, 7.0))
                           .max_angular_velocity(live)))._resolved())
    before = reads[0]
    assert not _live_config.poll_now()
    assert reads[0] - before == 1, "the callable is sampled"
    rate[0] = 1.5
    assert _live_config.poll_now()
    assert Tempo._active_config.max_angular_velocity_radps == 1.5
    assert Tempo._active_config.constraints.max_angular_velocity_rad_s == 0.0


def test_a_mecanum_turn_limit_is_live_in_the_constraint_set():
    rate = [2.0]
    _install(_mecanum(LimitsConfigs.of(TrajectoryConstraints(5.0, 6.0, 7.0))
                      .max_angular_velocity(lambda: rate[0])))
    assert not _live_config.poll_now()
    rate[0] = 1.0
    assert _live_config.poll_now()
    assert Tempo._active_config.constraints.max_angular_velocity_rad_s == 1.0
    assert Tempo._active_config.max_angular_velocity_radps == 0.0


def test_a_raising_callable_prints_once_until_a_sample_succeeds(capsys):
    raising = [False]

    def kp():
        if raising[0]:
            raise RuntimeError("dashboard offline")
        return 5.0

    _install(_mecanum(LimitsConfigs.of(TrajectoryConstraints(5.0, 6.0, 7.0)), (kp, 3.0)))
    raising[0] = True
    for _ in range(5):
        assert not _live_config.poll_now()
    assert capsys.readouterr().err.count("dashboard offline") == 1
    raising[0] = False
    _live_config.poll_now()
    raising[0] = True
    _live_config.poll_now()
    _live_config.poll_now()
    assert capsys.readouterr().err.count("dashboard offline") == 1


def test_a_refused_answer_keeps_its_last_good_value_and_builds_nothing(capsys):
    kp = [5.0]
    _install(_written(LimitsConfigs.of(TrajectoryConstraints(5.0, 6.0, 7.0)))
             .with_tunable_pid(lambda: PIDConstants(kp[0]), lambda: PIDConstants(3.0))._resolved())
    recipe = _live_config.recipe_of(Tempo._active_config)
    rebuilds = []
    rebuild = recipe._rebuild
    recipe._rebuild = lambda answers: rebuilds.append(1) or rebuild(answers)
    capsys.readouterr()
    kp[0] = float("nan")
    for _ in range(4):
        assert not _live_config.poll_now(), "a NaN gain is refused"
    assert not rebuilds, "the other settings have not changed"
    assert capsys.readouterr().err.count("live config value ignored") == 1
    kp[0] = 5.0
    assert not _live_config.poll_now(), "the active config already holds this answer"
    config = Tempo._active_config
    assert _live_config.same_planning(
        replace(config, max_angular_velocity_radps=float("nan")),
        replace(config, max_angular_velocity_radps=float("nan")))


def test_a_group_or_config_changed_after_resolving_leaves_the_live_config_as_resolved():
    speed = [3.0]
    limits = LimitsConfigs().max_velocity(lambda: speed[0]).max_acceleration(4.0)
    written = _written(limits)
    _install(written._resolved())
    written.with_tolerance(0.3, 0.3)
    limits.max_acceleration(1.0)
    speed[0] = 2.0
    assert _live_config.poll_now()
    rebuilt = Tempo._active_config
    assert rebuilt.constraints.max_velocity_mps == 2.0
    assert rebuilt.constraints.max_acceleration_mps2 == 4.0
    assert rebuilt.default_translation_tolerance_m == 0.05


def test_signed_zero_is_a_change_as_in_java_and_cpp():
    assert not _live_config.same_value(0.0, -0.0)
    assert _live_config.same_value(-0.0, -0.0)
    assert _live_config.same_value(float("nan"), float("nan"))
    margin = [0.0]
    before = _install(_written(LimitsConfigs.of(TrajectoryConstraints(5.0, 6.0, 7.0)))
                      .with_obstacle_margin(lambda: margin[0])._resolved())
    margin[0] = -0.0
    assert _live_config.poll_now(), "-0.0 is a new answer"
    assert not _live_config.same_planning(before, Tempo._active_config)


def test_a_further_call_on_a_live_config_keeps_it_live():
    kp, margin = [5.0], [0.1]
    written = _written(LimitsConfigs.of(TrajectoryConstraints(5.0, 6.0, 7.0)),
                       (lambda: kp[0], 3.0))
    first = written._resolved()
    config = _install(written.with_obstacle_margin(lambda: margin[0])
                      .with_tolerance(0.08, 0.1)._resolved())
    assert _live_config.is_live(config)
    assert first.obstacle_margin_m == 0.10, "values resolved earlier stay as they were"
    kp[0], margin[0] = 7.0, 0.3
    assert _live_config.poll_now()
    rebuilt = Tempo._active_config
    assert rebuilt.gains.kp_xy == 7.0
    assert rebuilt.obstacle_margin_m == 0.3
    assert rebuilt.default_translation_tolerance_m == 0.08
    assert _live_config.is_live(rebuilt), "a rebuilt config resolves from the same live settings"
