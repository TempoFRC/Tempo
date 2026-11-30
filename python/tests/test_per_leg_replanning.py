"""a replanning config scoped to a leg means the same thing there as it does on
the robot: Sensitivity scales the robot's derived drift threshold, and
unspecified settings are inherited from the robot rather than the record
defaults. The Python mirror of Java's PerLegReplanningTest.
``Composer.replanning(config)`` carries the config's scale alongside its
``config.settings()`` seed and resolves that scale against the robot's derived
threshold, so per-leg HIGH and LOW land on distinct values."""

from __future__ import annotations

import contextlib

import pytest

from tempo import Alliance, Tempo
from tempo._geometry import _Point, _Pose
from tempo.config import (
    ModuleConfigs, RobotFootprint, Sensitivity, TempoConfig, ReplanningConfigs,
)

_PACK = (
    '[meta]\nname="P"\nyear=2026\nversion=1\n\n'
    '[field]\nlengthM=20.0\nwidthM=20.0\norigin="alwaysBlue"\nsymmetry="none"\n'
)

# a big robot, so the derived threshold (0.4 * circumradius) is comfortably clear
# of the flat 0.25 m the record defaults carry.
_ROBOT_RADIUS_M = 0.9
_DERIVED_M = 0.4 * _ROBOT_RADIUS_M


class _FakeMotor:
    def __init__(self, stall_torque_nm: float = 7.09, reduction: float = 1.0):
        self._stall = stall_torque_nm
        self._reduction = reduction

    def withReduction(self, ratio: float) -> "_FakeMotor":
        return _FakeMotor(self._stall, self._reduction * ratio)

    def torque(self, _current_a: float) -> float:
        return self._stall * self._reduction


def _config(background: bool) -> TempoConfig:
    module = (ModuleConfigs().wheel_radius(0.0508).top_speed(4.5).cof(1.1).motor(_FakeMotor())
              .ratio(6.75).stator_current_limit(60.0))
    replanning = (ReplanningConfigs().opening_first(True) if background
                  else ReplanningConfigs())
    return (TempoConfig().with_module(module).with_mass(55.0)
            .with_module_offsets((0.3, 0.3), (0.3, -0.3), (-0.3, 0.3), (-0.3, -0.3))
            .with_footprint(RobotFootprint.circle(_ROBOT_RADIUS_M))
            .with_replanning(replanning))._resolved()


@contextlib.contextmanager
def _facade(background: bool = False):
    import tempo.tempo_facade as facade
    from tempo.game_pack import GamePack

    prev_cfg = facade.Tempo._active_config
    prev_pack = facade.Tempo._active_pack
    pack = GamePack.from_toml(_PACK)
    facade.Tempo._active_config = _config(background)
    facade.Tempo._active_pack = pack
    try:
        yield
    finally:
        facade.Tempo._active_config = prev_cfg
        facade.Tempo._active_pack = prev_pack
        pack.close()


def _leg_two_settings(leg_config):
    route = (Tempo.composer(_Pose(2.0, 10.0, 0.0))
             .origin_alliance(Alliance.NEUTRAL)
             .to(_Point(8.0, 10.0))
             .to(_Point(16.0, 10.0)).replanning(leg_config))
    return route._freeze()["segments"][1].replan_settings


def test_sensitivity_scales_the_robots_derived_threshold_on_the_leg():
    with _facade():
        assert Tempo.config().replan_settings.tracking_error_threshold_m == pytest.approx(
            _DERIVED_M), "precondition: the robot's own threshold is derived"

        high = _leg_two_settings(
            ReplanningConfigs().drift(Sensitivity.HIGH))
        low = _leg_two_settings(
            ReplanningConfigs().drift(Sensitivity.LOW))
        plain = _leg_two_settings(ReplanningConfigs())

        assert high.tracking_error_threshold_m == pytest.approx(_DERIVED_M * 0.5)
        assert low.tracking_error_threshold_m == pytest.approx(_DERIVED_M * 2.0)
        assert plain == Tempo.config().replan_settings


def test_an_unnamed_knob_keeps_the_robots_setting():
    with _facade(background=True):
        assert Tempo.config().replan_settings.async_replan, "precondition: robot is async"
        inherited = _leg_two_settings(ReplanningConfigs())
        explicit = _leg_two_settings(
            ReplanningConfigs().opening_first(False))
        assert inherited.async_replan, (
            "a leg that never mentions background planning must not un-background the robot")
        assert not explicit.async_replan, (
            "a leg that explicitly asks for on-loop planning still gets it")


def test_an_exact_drift_in_metres_still_wins():
    with _facade():
        exact = _leg_two_settings(ReplanningConfigs().drift(1.5))
        assert exact.tracking_error_threshold_m == pytest.approx(1.5)


def test_a_drift_equal_to_the_record_default_is_exact_on_a_leg():
    with _facade():
        assert Tempo.config().replan_settings.tracking_error_threshold_m != pytest.approx(0.25), (
            "precondition: the robot's derived threshold is not the record default")
        exact = _leg_two_settings(ReplanningConfigs().drift(0.25))
        assert exact.tracking_error_threshold_m == 0.25
