"""
tests for the physics-derived tank drive (TankConfigs and TankSideConfigs) and
the config-driven drivetrain on TempoConfig (parity with Java/C++).

the config only duck-types a WPILib ``DCMotor`` (``.torque`` / ``.withReduction``),
so these use a tiny fake motor and run without robotpy installed.
"""

from __future__ import annotations

import pytest

from tempo.config import (
    RobotFootprint, TankConfigs, TankSideConfigs, TempoConfig, TrajectoryConstraints,
    _ConfigSettings,
)

from .conftest import config_refusal

_G = 9.81


class _FakeMotor:
    """Duck-typed DCMotor: wheel-side torque = stall_torque * reduction (current-independent
    here: enough to exercise the config arithmetic deterministically)."""

    def __init__(self, stall_torque_nm: float = 7.09, reduction: float = 1.0):
        self._stall = stall_torque_nm
        self._reduction = reduction

    def withReduction(self, ratio: float) -> "_FakeMotor":
        return _FakeMotor(self._stall, self._reduction * ratio)

    def torque(self, _current_a: float) -> float:
        return self._stall * self._reduction


def _side(count: int = 2, gear: float = 8.0) -> TankSideConfigs:
    return (TankSideConfigs().motor(_FakeMotor()).ratio(gear).motor_count(count)
            .wheel_radius(0.0762).stator_current_limit(60.0))


def _tank(left=None, right=None, speed=4.3, track=0.6) -> TankConfigs:
    return (TankConfigs().left(left or _side()).right(right or _side()).top_speed(speed)
            .track_width(track))


def test_velocity_and_centripetal_are_golden():
    c = _tank()._spec().derive_constraints(robot_mass_kg=54.0)
    assert c.max_velocity_mps == pytest.approx(4.3)
    assert c.max_centripetal_mps2 == pytest.approx(1.1 * _G)


def test_acceleration_sums_both_sides_capped_by_friction():
    tank = _tank()._spec()
    c = tank.derive_constraints(robot_mass_kg=54.0)
    force = tank.left.tractive_force_n() + tank.right.tractive_force_n()
    expected = min(force / 54.0, 1.1 * _G)
    assert c.max_acceleration_mps2 == pytest.approx(expected)


def test_tractive_force_uses_count_reduction_and_wheel_radius():
    # force = count * (stall * reduction) / wheel_radius
    s = _side(count=2, gear=8.0)._side()
    assert s.tractive_force_n() == pytest.approx(2 * (7.09 * 8.0) / 0.0762)


def test_two_sides_beat_one_on_torque():
    big = _tank(_side(2, 8.0), _side(2, 8.0))._spec()
    small = _tank(_side(2, 8.0), _side(1, 8.0))._spec()
    assert (big.left.tractive_force_n() + big.right.tractive_force_n()) > (
        small.left.tractive_force_n() + small.right.tractive_force_n())


def test_rejects_more_than_four_propulsion_motors():
    with pytest.raises(ValueError, match="R502|at most 4"):
        _tank(_side(3), _side(2))._spec()  # 5 motors


def test_rejects_nonfinite_differential_scalars():
    with pytest.raises(ValueError, match="wheel_radius_m"):
        TankSideConfigs().wheel_radius(float("nan"))
    with pytest.raises(ValueError, match="drive_current_limit_a"):
        TankSideConfigs().stator_current_limit(float("inf"))
    with pytest.raises(ValueError, match="max_drive_speed_mps"):
        TankConfigs().top_speed(float("nan"))
    with pytest.raises(ValueError, match="track_width_m"):
        TankConfigs().track_width(float("inf"))
    with pytest.raises(ValueError, match="robot_mass_kg"):
        _tank()._spec().derive_constraints(0.0)


@pytest.mark.parametrize("build, missing", [
    (lambda: TankSideConfigs(), "motor, ratio, wheel_radius, stator_current_limit"),
    (lambda: _side().__class__().motor(_FakeMotor()).ratio(8.0).wheel_radius(0.07),
     "stator_current_limit"),
])
def test_a_side_reports_what_it_is_missing_when_resolved(build, missing):
    tank = TankConfigs().left(build()).right(_side()).top_speed(4.3).track_width(0.6)
    with pytest.raises(ValueError) as refused:
        tank._spec()
    assert str(refused.value) == config_refusal("tankSideIncomplete", side="the left side",
                                                missing=missing)
    tank = TankConfigs().left(_side()).right(build()).top_speed(4.3).track_width(0.6)
    with pytest.raises(ValueError) as refused:
        tank._spec()
    assert str(refused.value) == config_refusal("tankSideIncomplete", side="the right side",
                                                missing=missing)


def test_a_tank_reports_what_it_is_missing_when_resolved():
    with pytest.raises(ValueError) as refused:
        TankConfigs()._spec()
    assert str(refused.value) == config_refusal(
        "tankIncomplete", missing="left, right, top_speed, track_width")
    with pytest.raises(ValueError) as refused:
        TankConfigs().left(_side()).right(_side()).top_speed(4.3)._spec()
    assert str(refused.value) == config_refusal("tankIncomplete", missing="track_width")


def test_a_tank_needs_its_mass():
    config = TempoConfig().with_tank(_tank()).with_footprint(RobotFootprint.circle(0.4))
    with pytest.raises(ValueError) as refused:
        config._resolved()
    assert str(refused.value) == config_refusal("tankNoMass")


def test_a_side_defaults_to_one_motor_and_a_tank_to_colson_grip():
    side = (TankSideConfigs().motor(_FakeMotor()).ratio(8.0).wheel_radius(0.0762)
            .stator_current_limit(60.0))
    assert side._side().motor_count == 1
    assert _tank()._spec().wheel_cof == 1.1
    assert _tank().cof(1.3)._spec().wheel_cof == 1.3


def test_a_tank_copies_its_sides():
    side = _side(2)
    tank = TankConfigs().left(side).right(side).top_speed(4.3).track_width(0.6)
    side.motor_count(1)
    assert tank._spec().left.motor_count == 2


def test_builder_differential_sets_type_and_track():
    config = (TempoConfig().with_tank(_tank(track=0.62)).with_mass(54.0)
              .with_footprint(RobotFootprint.square(0.78)))
    assert config.is_differential()
    assert config.track_width_m == pytest.approx(0.62)
    assert config.constraints.max_velocity_mps == pytest.approx(4.3)


def test_default_config_is_swerve():
    config = (_ConfigSettings()._drivetrain("swerve")
              ._set_constraints(TrajectoryConstraints(4.0, 3.0, 6.0, 0.0, 0.0))
              ._set_footprint(RobotFootprint.square(0.78))
              ._build())
    assert not config.is_differential()
    assert config.drivetrain_type == "swerve"
