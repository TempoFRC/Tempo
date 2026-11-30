"""
tests for the physics-derived swerve module (parity with Java).

requires robotpy (wpimath DCMotor); skipped if not installed. The friction- and
velocity-limited values are motor-independent golden numbers; the torque path is
checked for self-consistency against the documented formula.
"""

from __future__ import annotations

import math
import pytest

pytest.importorskip("wpimath")
from ._robotpy import DCMotor, call, kraken_x60, kraken_x60_foc  # noqa: E402

from tempo.config import (  # noqa: E402
    ModuleConfigs, RobotFootprint, TankConfigs, TankSideConfigs, TempoConfig, _ModuleSpec,
)

_OFFSETS = ((0.3, 0.3), (0.3, -0.3), (-0.3, 0.3), (-0.3, -0.3))


def _geared(radius, speed, cof, motor, ratio, current, count=1) -> ModuleConfigs:
    return (ModuleConfigs().wheel_radius(radius).top_speed(speed).cof(cof).motor(motor)
            .ratio(ratio).stator_current_limit(current).motor_count(count))


def _tank_side(motor, ratio, count, radius, current) -> TankSideConfigs:
    return (TankSideConfigs().motor(motor).ratio(ratio).motor_count(count)
            .wheel_radius(radius).stator_current_limit(current))


def _robot(module, mass, side=0.8) -> TempoConfig:
    return (TempoConfig().with_module(module).with_mass(mass).with_module_offsets(*_OFFSETS)
            .with_footprint(RobotFootprint.square(side)))


def _tank_robot(drive, mass) -> TempoConfig:
    return (TempoConfig().with_tank(drive).with_mass(mass)
            .with_footprint(RobotFootprint.square(0.8)))


def _kraken_robot() -> TempoConfig:
    return _robot(_kraken_module(), 55.0)

_G = 9.81


def test_measured_drive_speed_calibrates_available_acceleration():
    module = _geared(0.048, 5.45, 1.2, kraken_x60(1), 5.143, 120)
    # 2.76 N m of loss at 5.45 m/s, of which a launch from rest pays the static 15%
    limits = module.derive_constraints(100, 4)
    assert limits.max_acceleration_mps2 == pytest.approx(
        (11.955367213114753 - 0.15 * 2.760371914875326) / 0.048 * 4 / 100)
    assert limits.max_centripetal_mps2 == pytest.approx(11.772)


def test_calibrated_loss_stays_fixed_across_presets_and_policy_caps():
    from tempo import Speed, TrajectoryConstraints

    module = _geared(0.048, 5.45, 1.2, kraken_x60(1), 5.143, 120)
    config = _robot(module, 100)._resolved()
    assert Speed.FULL.of(config) == config.constraints
    # FULL and CAREFUL budget current; HALF and CRAWL take shares of FULL.
    for speed, fraction, share in zip(Speed, (1, 0.85, 1, 1), (1, 1, 0.50, 0.25)):
        torque = (7.09 / 366 * 120 * fraction * 5.143) - 0.15 * 2.760371914875326
        assert speed.of(config).max_acceleration_mps2 == pytest.approx(torque / 0.048 * 4 / 100 * share)
    capped = config.with_constraints(TrajectoryConstraints(2, 20, 20, 0, 0))
    assert Speed.FULL.of(capped).max_velocity_mps == 2
    # a stated acceleration above the estimate rises to the simple-physics
    # ceiling, the current limit's force with no loss, and no further
    assert Speed.FULL.of(capped).max_acceleration_mps2 == pytest.approx(
        module.drive_wheel_torque_nm() / 0.048 * 4 / 100)
    assert module.drive_wheel_torque_nm() == pytest.approx(7.09 / 366 * 120 * 5.143)


def test_tank_and_motor_count_apply_the_same_calibrated_loss():
    from tempo import Speed

    side = _tank_side(kraken_x60(1), 5.143, 2, 0.048, 120)
    drive = TankConfigs().left(side).right(side).top_speed(5.45).track_width(0.6).cof(1.2)
    tank = _tank_robot(drive, 100)
    assert drive._spec().derive_constraints(100).max_acceleration_mps2 == pytest.approx(
        (11.955367213114753 - 0.15 * 2.760371914875326) / 0.048 * 4 / 100)
    for speed, fraction, share in zip(Speed, (1, 0.85, 1, 1), (1, 1, 0.50, 0.25)):
        torque = (7.09 / 366 * 120 * fraction * 5.143) - 0.15 * 2.760371914875326
        assert speed.of(tank).max_acceleration_mps2 == pytest.approx(torque / 0.048 * 4 / 100 * share)
    pair = _geared(0.048, 5.45, 1.2, kraken_x60(1), 5.143, 120, 2)
    assert pair.derive_constraints(100, 2) == drive._spec().derive_constraints(100)


def test_equal_peaks_are_grip_limited():
    module = _geared(0.0508, 5.86, 1.2, kraken_x60_foc(1), 5.27, 120)
    limits = module.derive_constraints(61.23496995, 4)
    assert limits.max_acceleration_mps2 == pytest.approx(11.772)
    assert limits.max_centripetal_mps2 == pytest.approx(11.772)
    low = _geared(0.0508, 5.86, 1.2, kraken_x60_foc(1), 5.27, 20)
    low_limits = low.derive_constraints(61.23496995, 4)
    loss_current = low.drive_motor.current(5.86 / 0.0508, 12)
    assert low_limits.max_acceleration_mps2 == pytest.approx(
        4 * (9.37 / 483) * (20 - 0.15 * loss_current) * 5.27 / 0.0508 / 61.23496995)
    assert low_limits.max_centripetal_mps2 == limits.max_centripetal_mps2


def test_available_wheel_torque_cannot_exceed_nominal_stall_torque():
    module = _geared(0.05, 4, 1.2, call(DCMotor, "NEO", 1), 6, 200, 2)
    side = _tank_side(call(DCMotor, "NEO", 1), 6, 2, 0.05, 200)._side()
    assert module.drive_wheel_torque_nm() == pytest.approx(2 * 2.6 * 6)
    assert side.tractive_force_n() == pytest.approx(2 * 2.6 * 6 / 0.05)


@pytest.mark.parametrize("current", [10, 30, 80, 105, 120, 200, 400])
def test_every_preset_budgets_current_before_stall_cap(current):
    from tempo import Speed

    module = _geared(0.05, 4, 1.2, call(DCMotor, "NEO", 1), 6, current)
    side = _tank_side(call(DCMotor, "NEO", 1), 6, 2, 0.05, current)
    drive = TankConfigs().left(side).right(side).top_speed(4).track_width(0.6).cof(1.2)
    loss_current = max(0, min(module.drive_motor.current(4 / 0.05, 12), current, 105))
    if min(current, 105) <= loss_current:
        with pytest.raises(ValueError, match="cannot overcome calibrated drivetrain losses"):
            module.derive_constraints(200)
        with pytest.raises(ValueError, match="cannot overcome calibrated drivetrain losses"):
            drive._spec().derive_constraints(200)
        return
    swerve = _robot(module, 200)
    tank = _tank_robot(drive, 200)
    # FULL and CAREFUL budget current and grip; HALF and CRAWL take shares of FULL.
    budgets = [(1, 1, 1), (0.85, 0.90, 1), (1, 1, 0.50), (1, 1, 0.25)]
    for speed, (motor_budget, grip_budget, share) in zip(Speed, budgets):
        effort = min(current * motor_budget, 105)
        force = (4 * (2.6 / 105) * (effort - 0.15 * loss_current) * 6 / 0.05 * share
                 if effort > loss_current else 0)
        lateral = 1.2 * 9.81 * grip_budget * share
        for config in (swerve, tank):
            if force <= 0:
                with pytest.raises(ValueError, match="cannot overcome calibrated drivetrain losses"):
                    speed.of(config)
                continue
            limits = speed.of(config)
            assert limits.max_acceleration_mps2 == pytest.approx(min(force / 200, lateral))
            assert limits.max_centripetal_mps2 == pytest.approx(lateral)


@pytest.mark.parametrize("invalid", [0, -1, math.nan, math.inf])
def test_rejects_invalid_hardware_and_derivation_inputs(invalid):
    motor = kraken_x60_foc(1)
    for values in [(invalid, 4, 1.2, motor, 40), (0.05, invalid, 1.2, motor, 40),
                   (0.05, 4, invalid, motor, 40), (0.05, 4, 1.2, motor, invalid)]:
        with pytest.raises(ValueError):
            _ModuleSpec(*values)
    module = _ModuleSpec(0.05, 4, 1.2, motor, 40)
    with pytest.raises(ValueError):
        module.derive_constraints(invalid)
    with pytest.raises(ValueError):
        module.derive_constraints(55, invalid)


@pytest.mark.parametrize("stall_name", ["stallCurrent", "stall_current", None])
def test_duck_typed_current_limit_uses_available_motor_rating(stall_name):
    from tempo._wpi_compat import motor_wheel_torque

    class Motor:
        def torque(self, current):
            return current * 0.2

    motor = Motor()
    if stall_name is not None:
        setattr(motor, stall_name, 100)
    assert motor_wheel_torque(motor, 200, 2) == pytest.approx(80 if stall_name is None else 40)


@pytest.mark.parametrize("current,mass", [(80.0, 55.0), (10.0, 55.0), (10.0, 110.0)])
def test_hardware_speed_budgets(current, mass):
    from tempo import Speed, TrajectoryConstraints
    module = _kraken_module(current)
    config = _robot(module, mass, 0.78)._resolved()
    full = Speed.FULL.of(config)
    assert full == config.constraints
    careful = Speed.CAREFUL.of(config)
    assert careful.max_velocity_mps == pytest.approx(5.225)
    expected = min(module.drive_wheel_torque_nm() / 0.0508 * 4 / mass * 0.85, 1.1 * 9.81 * 0.90)
    assert careful.max_acceleration_mps2 == pytest.approx(expected)
    assert careful.max_centripetal_mps2 == pytest.approx(9.7119)
    for level, share in ((Speed.HALF, 0.50), (Speed.CRAWL, 0.25)):
        resolved = level.of(config)
        assert resolved.max_velocity_mps == pytest.approx(full.max_velocity_mps * share, rel=1e-12)
        assert resolved.max_acceleration_mps2 == pytest.approx(full.max_acceleration_mps2 * share, rel=1e-12)
        assert resolved.max_centripetal_mps2 == pytest.approx(full.max_centripetal_mps2 * share, rel=1e-12)
    capped = config.with_constraints(TrajectoryConstraints(1, 0.1, 0.2, 0.4, 0.5, 7))
    assert Speed.CAREFUL.of(capped) == capped.constraints
    assert Speed.HALF.of(capped).max_velocity_mps == pytest.approx(0.5)


def _kraken_module(current_a: float = 60.0) -> ModuleConfigs:
    # SDS MK4i L2: 2" wheel, 6.75:1, Colson COF ~1.1, Kraken X60 FOC.
    return _geared(0.0508, 5.5, 1.1, kraken_x60_foc(1), 6.75, current_a)


def test_velocity_and_centripetal_are_golden():
    c = _kraken_module().derive_constraints(robot_mass_kg=55.0, num_modules=4)
    # velocity is used directly; centripetal is cof * g (motor-independent).
    assert c.max_velocity_mps == pytest.approx(5.5)
    assert c.max_centripetal_mps2 == pytest.approx(1.1 * _G)


def test_acceleration_is_min_of_torque_and_friction():
    module = _kraken_module(current_a=60.0)
    c = module.derive_constraints(robot_mass_kg=55.0, num_modules=4)

    accel_torque = (module.drive_wheel_torque_nm() / 0.0508) * 4 / 55.0
    accel_friction = 1.1 * _G
    expected = min(accel_torque, accel_friction)
    assert c.max_acceleration_mps2 == pytest.approx(expected)


def test_low_current_makes_torque_the_limiting_factor():
    # a tiny current limit starves torque so the torque branch governs.
    module = _kraken_module(current_a=10.0)
    c = module.derive_constraints(robot_mass_kg=55.0, num_modules=4)
    accel_torque = (module.drive_wheel_torque_nm() / 0.0508) * 4 / 55.0
    assert accel_torque < 1.1 * _G  # torque-limited
    assert c.max_acceleration_mps2 == pytest.approx(accel_torque)


def test_from_gearing_applies_reduction():
    base = kraken_x60_foc(1)
    module = _geared(0.0508, 5.5, 1.1, base, 6.75, 60.0)
    # withReduction scales wheel torque by the gear ratio.
    assert module.drive_wheel_torque_nm() == pytest.approx(base.torque(60.0) * 6.75)


def test_builder_module_path_sets_constraints():
    module = _kraken_module()
    config = _robot(module, 55.0, 0.78)
    assert config.constraints.max_velocity_mps == pytest.approx(5.5)


def test_rejects_invalid_params():
    with pytest.raises(ValueError, match="wheel_radius_m"):
        _ModuleSpec(-1.0, 5.5, 1.1, kraken_x60_foc(1), 60.0)


def test_derive_feedforward_latency_is_conservative_and_positive():
    # the physics-seeded lead for a Kraken swerve is positive and stays under the 50 ms cap.
    lead = _kraken_module().derive_feedforward_latency(55.0, 4)
    assert 0.0 < lead <= 0.05


def test_module_builder_derives_follower_latency_explicit_overrides():
    derived = _kraken_robot()._resolved()
    assert derived.follower_latency_s == pytest.approx(
        _kraken_module().derive_feedforward_latency(55.0, 4))

    explicit = _kraken_robot().with_lag(0.012)._resolved()
    assert explicit.follower_latency_s == pytest.approx(0.012)

    # only the derived latency is an estimate a route replaces with the lag it measures:
    # a stated one and a calibrated lag are kept
    from tempo import MeasuredConfigs
    from tempo._route_serializer import route_settings_block

    calibrated = _kraken_robot().with_measured(MeasuredConfigs().lag(0.045))._resolved()
    no_lag = _kraken_robot().with_measured(MeasuredConfigs().max_velocity(4.0))._resolved()
    assert calibrated.follower_latency_s == 0.045
    assert derived.follower_latency_estimated and no_lag.follower_latency_estimated
    assert not explicit.follower_latency_estimated
    assert not calibrated.follower_latency_estimated
    assert route_settings_block(derived)["followerLatencyEstimated"] is True
    assert "followerLatencyEstimated" not in route_settings_block(explicit)
    assert "followerLatencyEstimated" not in route_settings_block(calibrated)

    # only a latency taken from the measured lag is calibrated, which is what leads a swerve's
    # direction by the measured steering lag. A stated latency is not, even one equal to the
    # calibrated lag
    from tempo import _live_config
    assert calibrated.follower_latency_calibrated
    assert not derived.follower_latency_calibrated
    assert not explicit.follower_latency_calibrated
    assert not no_lag.follower_latency_calibrated
    two_lags = MeasuredConfigs().lag(0.045).steering_lag(0.030)
    stated_alike = _kraken_robot().with_lag(0.045).with_measured(two_lags)._resolved()
    calibrated_two = _kraken_robot().with_measured(two_lags)._resolved()
    assert stated_alike.follower_latency_s == calibrated_two.follower_latency_s == 0.045
    assert not stated_alike.follower_latency_calibrated
    assert calibrated_two.follower_latency_calibrated
    assert not _live_config.same_route_inputs(calibrated_two, stated_alike)
    assert route_settings_block(calibrated_two)["followerLatencyCalibrated"] is True
    assert "followerLatencyCalibrated" not in route_settings_block(stated_alike)
    assert "followerLatencyCalibrated" not in route_settings_block(derived)


def test_share_levels_scale_the_inherited_robot_angular_caps():
    from tempo import LimitsConfigs, Speed, TrajectoryConstraints

    module = _geared(0.0508, 4.5, 1.1, kraken_x60_foc(1), 6.75, 80)
    config = (_robot(module, 55)
              .with_limits(LimitsConfigs().max_angular_velocity(6).max_angular_acceleration(20))
              )._resolved()
    assert Speed.FULL.of(config).max_angular_velocity_rad_s == 0.0
    assert Speed.HALF.of(config).max_angular_velocity_rad_s == pytest.approx(3.0)
    assert Speed.HALF.of(config).max_angular_acceleration_rad_s2 == pytest.approx(10.0)
    assert Speed.CRAWL.of(config).max_angular_velocity_rad_s == pytest.approx(1.5)
    assert Speed.CRAWL.of(config).max_angular_acceleration_rad_s2 == pytest.approx(5.0)
    leg = config.with_constraints(TrajectoryConstraints(4, 3, 2, 0, 0, 0, 2.0, 8.0))
    assert Speed.HALF.of(leg).max_angular_velocity_rad_s == pytest.approx(1.0)
    assert Speed.HALF.of(leg).max_angular_acceleration_rad_s2 == pytest.approx(4.0)
