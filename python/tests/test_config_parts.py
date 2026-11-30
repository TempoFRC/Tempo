"""TempoConfig's with_ calls and group objects: any order, one drivetrain
required: the Python mirror of Java's TempoConfigPartsTest. Uses a duck-typed
fake motor so it runs without robotpy."""

from __future__ import annotations

from dataclasses import replace

import pytest

from tempo import GamePack, GamePacks
from tempo.types import FollowerGains, ReplanSettings
from tempo.config import (
    LimitsConfigs, MecanumConfigs, ModuleConfigs, PlanningConfigs, ReplanningConfigs, RobotFootprint, Sensitivity, TankConfigs, TankSideConfigs, TempoConfig, TrajectoryConstraints, BumperConfigs, _DifferentialSide, _DifferentialSpec, _ModuleSpec, _ResolvedConfig,
)

from .conftest import _MINIMAL_PACK_TOML, config_refusal as _refusal, requires_native


class _FakeMotor:
    def __init__(self, stall_torque_nm: float = 7.09, reduction: float = 1.0):
        self._stall = stall_torque_nm
        self._reduction = reduction

    def withReduction(self, ratio: float) -> "_FakeMotor":
        return _FakeMotor(self._stall, self._reduction * ratio)

    def torque(self, _current_a: float) -> float:
        return self._stall * self._reduction


def _module() -> ModuleConfigs:
    return (ModuleConfigs().wheel_radius(0.0508).top_speed(4.5).cof(1.1).motor(_FakeMotor())
            .ratio(6.75).stator_current_limit(60.0))


def _swerve() -> TempoConfig:
    return (TempoConfig().with_module(_module()).with_mass(55.0)
            .with_module_offsets((0.3, 0.3), (0.3, -0.3), (-0.3, 0.3), (-0.3, -0.3)))


def _tank_side() -> TankSideConfigs:
    return (TankSideConfigs().motor(_FakeMotor()).ratio(8.0).motor_count(2)
            .wheel_radius(0.0762).stator_current_limit(60.0))


def _tank_configs() -> TankConfigs:
    return TankConfigs().left(_tank_side()).right(_tank_side()).top_speed(4.3).track_width(0.6)


def _tank() -> TempoConfig:
    return TempoConfig().with_tank(_tank_configs()).with_mass(54.0)


def _mecanum() -> TempoConfig:
    return TempoConfig().with_mecanum(MecanumConfigs())


def test_separate_groups_assemble_in_any_order():
    config = (TempoConfig()
              .with_replanning(ReplanningConfigs().drift(0.4).rate(8.0).blend(0.3)
                               .opening_first(True))
              .with_pid(3.0, 4.0)
              .with_module_offsets((0.3, 0.3), (0.3, -0.3), (-0.3, 0.3), (-0.3, -0.3))
              .with_limits(LimitsConfigs.of(TrajectoryConstraints(4.0, 3.0, 5.0, 0, 0)))
              .with_bumpers(BumperConfigs().thickness(0.09))
              .with_mass(55.0)
              .with_frame(0.7, 0.7)
              .with_module(_module()))
    assert config.constraints.max_velocity_mps == pytest.approx(4.0)
    assert config.replan_settings.tracking_error_threshold_m == pytest.approx(0.4)
    assert config.replan_settings.min_interval_s == pytest.approx(0.125)
    assert config.replan_settings.blend_duration_s == pytest.approx(0.3)
    assert config.replan_settings.async_replan
    assert config.gains.kp_xy == pytest.approx(3.0)
    assert config.has_module_physics()


def test_sensitivity_scales_the_derived_threshold():
    def threshold(replanning):
        return (_swerve().with_footprint(RobotFootprint.circle(0.9))
                .with_replanning(replanning).replan_settings.tracking_error_threshold_m)

    standard = threshold(ReplanningConfigs())
    high = threshold(ReplanningConfigs().drift(Sensitivity.HIGH))
    low = threshold(ReplanningConfigs().drift(Sensitivity.LOW))
    assert high == pytest.approx(standard * 0.5)
    assert low == pytest.approx(standard * 2.0)


def _raised(config: TempoConfig) -> str:
    with pytest.raises(ValueError) as refused:
        config._resolved()
    return str(refused.value)


def test_more_than_one_drivetrain_is_refused_in_the_order_module_tank_mecanum():
    circle = RobotFootprint.circle(0.4)
    assert _raised(_tank().with_module(_module()).with_footprint(circle)) == _refusal(
        "twoDrivetrains", first="with_module", second="with_tank")
    assert _raised(_mecanum().with_module(_module()).with_footprint(circle)) == _refusal(
        "twoDrivetrains", first="with_module", second="with_mecanum")
    assert _raised(_mecanum().with_tank(_tank_configs()).with_footprint(circle)) == _refusal(
        "twoDrivetrains", first="with_tank", second="with_mecanum")
    assert _raised(TempoConfig().with_footprint(circle)) == _refusal("noDrivetrain")


def test_a_config_with_no_outline_or_no_limits_is_refused():
    limits = LimitsConfigs().max_velocity(4.5).max_acceleration(3.0)
    assert _raised(_mecanum().with_limits(limits)) == _refusal("noOutline")
    assert _raised(_tank()) == _refusal("noOutline")
    assert _raised(_mecanum().with_footprint(RobotFootprint.circle(0.4))) == _refusal("noLimits")
    assert _raised(_mecanum().with_footprint(RobotFootprint.circle(0.4))
                   .with_limits(LimitsConfigs())) == _refusal("noLimits")


def test_replanning_off_and_mecanum_and_tolerances_knobs():
    config = (_mecanum()
              .with_limits(LimitsConfigs().max_velocity(4.5).max_acceleration(3.0))
              .with_footprint(RobotFootprint.circle(0.45))
              .with_replanning(ReplanningConfigs.off())
              .with_planning(PlanningConfigs().preplan_ahead(3))
              .with_tolerance(0.03, 0.02))
    assert config.drivetrain_type == "mecanum"
    assert config.is_holonomic
    assert not config.replan_settings.enabled
    assert config.preplan_ahead == 3
    assert config.constraints.max_velocity_mps == pytest.approx(4.5)
    # centripetal defaults to the acceleration cap
    assert config.constraints.max_centripetal_mps2 == pytest.approx(3.0)


def test_limits_need_acceleration_without_a_drivetrain_and_tank_needs_mass():
    with pytest.raises(ValueError, match="max_acceleration"):
        (_mecanum().with_limits(LimitsConfigs().max_velocity(4.5))
         .with_footprint(RobotFootprint.circle(0.45)))._resolved()
    with pytest.raises(ValueError, match="with_mass"):
        TempoConfig().with_tank(_tank_configs())._resolved()


def test_a_velocity_ceiling_inherits_the_drivetrain_limits():
    hardware = _module().derive_constraints(55.0, 4)
    circle = RobotFootprint.circle(0.4)

    # a speed ceiling alone: acceleration and cornering stay the drivetrain's.
    capped = _swerve().with_footprint(circle).with_limits(LimitsConfigs().max_velocity(2.0))
    assert capped.constraints.max_velocity_mps == pytest.approx(2.0)
    assert capped.constraints.max_acceleration_mps2 == pytest.approx(
        hardware.max_acceleration_mps2)
    assert capped.constraints.max_centripetal_mps2 == pytest.approx(
        hardware.max_centripetal_mps2)
    assert capped.constraints.max_acceleration_mps2 > 0.0

    # a named acceleration still wins over the drivetrain's, and centripetal falls
    # back to it rather than to the hardware figure.
    explicit = (_swerve().with_footprint(circle)
                .with_limits(LimitsConfigs().max_velocity(4.5).max_acceleration(3.0)))
    assert explicit.constraints.max_velocity_mps == pytest.approx(4.5)
    assert explicit.constraints.max_acceleration_mps2 == pytest.approx(3.0)
    assert explicit.constraints.max_centripetal_mps2 == pytest.approx(3.0)


def test_an_unstated_velocity_comes_from_the_drivetrain():
    hardware = _module().derive_constraints(55.0, 4)
    config = (_swerve().with_footprint(RobotFootprint.circle(0.4))
              .with_limits(LimitsConfigs().max_acceleration(3.0)))
    assert config.constraints.max_velocity_mps == pytest.approx(hardware.max_velocity_mps)
    assert config.constraints.max_acceleration_mps2 == pytest.approx(3.0)
    with pytest.raises(ValueError, match="max_velocity"):
        (_mecanum().with_footprint(RobotFootprint.circle(0.4))
         .with_limits(LimitsConfigs().max_acceleration(3.0)))._resolved()


def test_a_velocity_ceiling_inherits_tank_limits_and_boundary_velocities():
    hardware = _tank_configs()._spec().derive_constraints(54.0)
    tank = (_tank().with_footprint(RobotFootprint.circle(0.4))
            .with_limits(LimitsConfigs().max_velocity(1.5)))
    assert tank.constraints.max_velocity_mps == pytest.approx(1.5)
    assert tank.constraints.max_acceleration_mps2 == pytest.approx(
        hardware.max_acceleration_mps2)
    assert tank.constraints.max_centripetal_mps2 == pytest.approx(
        hardware.max_centripetal_mps2)

    # boundary velocities and the steer-rate cap describe the same hardware, so a
    # speed ceiling keeps them. No drivetrain model derives them, so they are given here.
    rolling = TrajectoryConstraints(4.0, 3.0, 5.0, 1.0, 0.5, 6.0, 1.2, 2.4)
    inherited = LimitsConfigs().max_velocity(2.0)._resolve_against(rolling)
    assert inherited == TrajectoryConstraints(2.0, 3.0, 5.0, 1.0, 0.5, 6.0, 1.2, 2.4)

    # the angular setters still override what the drivetrain carries.
    overridden = (LimitsConfigs().max_velocity(2.0)
                  .max_angular_velocity(0.0)._resolve_against(rolling))
    assert overridden.max_angular_velocity_rad_s == pytest.approx(0.0)
    assert overridden.max_angular_acceleration_rad_s2 == pytest.approx(2.4)


def test_a_velocity_ceiling_without_a_drivetrain_still_raises():
    with pytest.raises(ValueError) as raised:
        (_mecanum().with_footprint(RobotFootprint.circle(0.45))
         .with_limits(LimitsConfigs().max_velocity(4.5)))._resolved()
    assert str(raised.value) == (
        "LimitsConfigs needs .max_acceleration(...) beside "
        ".max_velocity(...), or a drivetrain to take the acceleration from")


def test_limits_of_keeps_the_full_constraint_set():
    authored = TrajectoryConstraints(4.0, 3.0, 5.0, 1.0, 0.5, 6.0)
    config = (_swerve().with_footprint(RobotFootprint.circle(0.4))
              .with_limits(LimitsConfigs.of(authored)))
    assert config.constraints == authored


def test_a_setter_on_limits_of_changes_only_that_value():
    authored = TrajectoryConstraints(4.0, 3.0, 5.0, 1.0, 0.5, 6.0, 2.0, 7.0)
    resolved = LimitsConfigs.of(authored).max_velocity(2.5)._resolve_against(None)
    assert resolved == replace(authored, max_velocity_mps=2.5)
    assert (LimitsConfigs.of(authored).max_acceleration(1.5)._resolve_against(None)
            == replace(authored, max_acceleration_mps2=1.5))
    assert (LimitsConfigs.of(authored).max_centripetal(2.5)._resolve_against(None)
            == replace(authored, max_centripetal_mps2=2.5))


def test_turn_limits_are_robot_wide_on_swerve_and_in_the_set_on_tank_and_mecanum():
    circle = RobotFootprint.circle(0.45)
    turn = LimitsConfigs().max_angular_velocity(8.0).max_angular_acceleration(3.25)
    swerve = _swerve().with_footprint(circle).with_limits(turn)
    assert (swerve.max_angular_velocity_radps,
            swerve.max_angular_acceleration_radps2) == (8.0, 3.25)
    assert (swerve.constraints.max_angular_velocity_rad_s,
            swerve.constraints.max_angular_acceleration_rad_s2) == (0.0, 0.0)
    tank = _tank().with_footprint(circle).with_limits(turn)
    assert (tank.max_angular_velocity_radps, tank.max_angular_acceleration_radps2) == (0.0, 0.0)
    assert (tank.constraints.max_angular_velocity_rad_s,
            tank.constraints.max_angular_acceleration_rad_s2) == (8.0, 3.25)
    mecanum = (_mecanum().with_footprint(circle)
               .with_limits(LimitsConfigs().max_velocity(4.0).max_acceleration(3.0)
                            .max_angular_velocity(8.0).max_angular_acceleration(3.25)))
    assert (mecanum.max_angular_velocity_radps,
            mecanum.max_angular_acceleration_radps2) == (0.0, 0.0)
    assert (mecanum.constraints.max_angular_velocity_rad_s,
            mecanum.constraints.max_angular_acceleration_rad_s2) == (8.0, 3.25)


def test_turn_limits_inside_limits_of_stay_in_the_set_until_a_setter_moves_them():
    circle = RobotFootprint.circle(0.45)
    authored = TrajectoryConstraints(4.0, 3.0, 5.0, 0.0, 0.0, 0.0, 2.0, 7.0)
    kept = _swerve().with_footprint(circle).with_limits(LimitsConfigs.of(authored))
    assert kept.constraints == authored
    assert (kept.max_angular_velocity_radps, kept.max_angular_acceleration_radps2) == (0.0, 0.0)

    moved = (_swerve().with_footprint(circle)
             .with_limits(LimitsConfigs.of(authored).max_angular_velocity(5.0)))
    assert moved.max_angular_velocity_radps == 5.0
    assert moved.constraints == replace(authored, max_angular_velocity_rad_s=0.0)
    assert moved.max_angular_acceleration_radps2 == 0.0

    on_tank = (_tank().with_footprint(circle)
               .with_limits(LimitsConfigs.of(authored).max_angular_velocity(5.0)))
    assert on_tank.max_angular_velocity_radps == 0.0
    assert on_tank.constraints == replace(authored, max_angular_velocity_rad_s=5.0)


@pytest.mark.parametrize("value", [float("inf"), lambda: float("inf")],
                         ids=["number", "callable"])
def test_a_tank_or_mecanum_turn_limit_must_be_finite(value):
    circle = RobotFootprint.circle(0.45)
    limits = LimitsConfigs().max_velocity(4.0).max_acceleration(3.0).max_angular_velocity(value)
    for config in (_tank(), _mecanum()):
        with pytest.raises(ValueError, match="must be finite and non-negative"):
            config.with_footprint(circle).with_limits(limits)._resolved()
    infinite = _swerve().with_footprint(circle).with_limits(limits)
    assert infinite.max_angular_velocity_radps == float("inf")


def test_lag_and_turn_rate_reach_the_config():
    config = (_swerve().with_lag(0.02).with_footprint(RobotFootprint.circle(0.45))
              .with_limits(LimitsConfigs().max_angular_velocity(8.0)))
    assert config.max_angular_velocity_radps == pytest.approx(8.0)
    assert config.follower_latency_s == pytest.approx(0.02)


def test_setters_reject_values_that_cannot_be_a_tolerance_rate_or_latency():
    nan = float("nan")
    inf = float("inf")

    for translation, rotation in ((nan, 0.05), (-0.05, 0.05), (0.0, 0.05),
                                  (0.05, nan), (0.05, -0.05), (0.05, 0.0),
                                  (inf, 0.05), (0.05, inf)):
        with pytest.raises(ValueError, match="must be finite and positive"):
            TempoConfig().with_tolerance(translation, rotation)

    for rate in (nan, -1.0):
        with pytest.raises(ValueError, match="must not be negative or NaN"):
            LimitsConfigs().max_angular_velocity(rate)
    # 0 leaves the cap unset and an infinite rate is the core's no-cap sentinel.
    circle = RobotFootprint.circle(0.45)
    assert (_swerve().with_footprint(circle)
            .with_limits(LimitsConfigs().max_angular_velocity(0.0))
            .max_angular_velocity_radps) == 0.0
    assert (_swerve().with_footprint(circle)
            .with_limits(LimitsConfigs().max_angular_velocity(inf))
            .max_angular_velocity_radps) == inf

    for acceleration in (nan, -1.0, -inf):
        with pytest.raises(ValueError, match="must not be negative or NaN"):
            LimitsConfigs().max_angular_acceleration(acceleration)
    assert (_swerve().with_footprint(circle)
            .with_limits(LimitsConfigs().max_angular_acceleration(0.0))
            .max_angular_acceleration_radps2) == 0.0
    assert (_swerve().with_footprint(circle)
            .with_limits(LimitsConfigs().max_angular_acceleration(inf))
            .max_angular_acceleration_radps2) == inf

    for latency in (nan, inf, -0.01):
        with pytest.raises(ValueError, match="must be finite and non-negative"):
            TempoConfig().with_lag(latency)
    assert _swerve().with_lag(0.0).with_footprint(circle).follower_latency_s == 0.0


def test_angular_acceleration_survives_config_copies():
    circle = RobotFootprint.circle(0.4)
    assert _swerve().with_footprint(circle).max_angular_acceleration_radps2 == 0.0
    configured = (_swerve().with_footprint(circle)
                  .with_limits(LimitsConfigs().max_angular_acceleration(3.25)))._resolved()
    for copy in (configured,
                 configured.with_constraints(TrajectoryConstraints(5.0, 6.0, 8.1)),
                 configured.with_gains(FollowerGains.defaults()),
                 configured.with_replan_settings(ReplanSettings.defaults())):
        assert copy.max_angular_acceleration_radps2 == 3.25


def test_a_cornering_cap_beside_the_ceiling_is_still_the_authors_choice():
    hardware = TrajectoryConstraints(5.0, 4.0, 6.0, 0.0, 0.0)
    resolved = LimitsConfigs().max_velocity(2.0).max_centripetal(3.0)._resolve_against(
        hardware)
    assert resolved.max_velocity_mps == 2.0
    assert resolved.max_centripetal_mps2 == 3.0
    assert resolved.max_acceleration_mps2 == 4.0


def test_tolerance_moves_the_derived_threshold_and_margin_leaves_it():
    base = _swerve().with_footprint(RobotFootprint.circle(0.2))
    assert base.default_translation_tolerance_m == pytest.approx(0.05)
    assert base.replan_settings.tracking_error_threshold_m == pytest.approx(0.15)
    loose = _swerve().with_footprint(RobotFootprint.circle(0.2)).with_tolerance(0.2, 0.1)
    assert loose.default_translation_tolerance_m == pytest.approx(0.2)
    assert loose.default_rotation_tolerance_rad == pytest.approx(0.1)
    # the derived replan threshold is 3x the translation tolerance at this size.
    assert loose.replan_settings.tracking_error_threshold_m == pytest.approx(0.6)

    assert base.obstacle_margin_m == pytest.approx(0.10)
    spaced = _swerve().with_footprint(RobotFootprint.circle(0.2)).with_obstacle_margin(0.25)
    assert spaced.obstacle_margin_m == pytest.approx(0.25)
    assert spaced.default_translation_tolerance_m == pytest.approx(0.05)
    for margin in (-0.1, float("nan"), float("inf")):
        with pytest.raises(ValueError, match="obstacle margin"):
            TempoConfig().with_obstacle_margin(margin)


@pytest.fixture
def loaded_pack():
    """makes loaded packs and closes them after the test."""
    made = []

    def load():
        made.append(GamePack.from_toml(_MINIMAL_PACK_TOML))
        return made[-1]

    yield load
    for pack in made:
        pack.close()


def _pack_of_kind(kind, loaded_pack):
    return GamePacks.REBUILT_2026 if kind == "shipped" else loaded_pack()


@requires_native
@pytest.mark.parametrize("kind", ["shipped", "loaded"])
def test_a_game_pack_means_the_same_first_middle_and_last(kind, loaded_pack):
    pack = _pack_of_kind(kind, loaded_pack)
    module = _module()
    offsets = ((0.3, 0.3), (0.3, -0.3), (-0.3, 0.3), (-0.3, -0.3))
    circle = RobotFootprint.circle(0.4)
    first = (TempoConfig().with_game_pack(pack).with_module(module).with_mass(55.0)
             .with_module_offsets(*offsets).with_footprint(circle))
    middle = (TempoConfig().with_module(module).with_mass(55.0).with_game_pack(pack)
              .with_module_offsets(*offsets).with_footprint(circle))
    last = (TempoConfig().with_module(module).with_mass(55.0)
            .with_module_offsets(*offsets).with_footprint(circle).with_game_pack(pack))
    for config in (first, middle, last):
        assert config.selected_game_pack is pack
    without = (TempoConfig().with_module(module).with_mass(55.0)
               .with_module_offsets(*offsets).with_footprint(circle))
    assert without.selected_game_pack is None


def test_a_shipped_pack_does_not_load_while_the_config_is_written(monkeypatch):
    def refuse(_pack):
        raise AssertionError("a shipped pack loads when the config is installed")

    monkeypatch.setattr(GamePack, "bundled", refuse)
    config = (_swerve().with_footprint(RobotFootprint.circle(0.4))
              .with_game_pack(GamePacks.REBUILT_2026))
    assert config.selected_game_pack is GamePacks.REBUILT_2026


@requires_native
@pytest.mark.parametrize("mix", [
    "same shipped", "two shipped", "same loaded", "two loaded", "shipped then loaded",
    "loaded then shipped",
])
def test_the_last_game_pack_wins_in_every_mix(mix, loaded_pack):
    loaded = loaded_pack()
    one, other = {
        "same shipped": (GamePacks.REBUILT_2026, GamePacks.REBUILT_2026),
        "two shipped": (GamePacks.REBUILT_2026, GamePacks.REEFSCAPE_2025),
        "same loaded": (loaded, loaded),
        "two loaded": (loaded, loaded_pack()),
        "shipped then loaded": (GamePacks.REBUILT_2026, loaded),
        "loaded then shipped": (loaded, GamePacks.REBUILT_2026),
    }[mix]
    config = (_swerve().with_footprint(RobotFootprint.circle(0.4))
              .with_game_pack(one).with_game_pack(other))
    assert config.selected_game_pack is other
    assert loaded.field_length_m() == 20.0, "the pack replaced in the config stays open"


def test_a_null_pack_is_refused():
    with pytest.raises(ValueError, match="game pack"):
        TempoConfig().with_game_pack(None)


@requires_native
@pytest.mark.parametrize("kind", ["shipped", "loaded"])
def test_a_pack_alone_still_needs_a_drivetrain(kind, loaded_pack):
    with pytest.raises(ValueError) as refused:
        TempoConfig().with_game_pack(_pack_of_kind(kind, loaded_pack))._resolved()
    assert str(refused.value) == _refusal("noDrivetrain")


def test_anything_else_is_not_a_game_pack():
    base = _swerve().with_footprint(RobotFootprint.circle(0.4))._resolved()
    with pytest.raises(ValueError, match="game pack"):
        TempoConfig().with_game_pack("rebuilt")
    with pytest.raises(ValueError, match="game pack"):
        TempoConfig().with_game_pack(GamePacks)
    with pytest.raises(ValueError, match="game pack"):
        replace(base, selected_game_pack="rebuilt")


@requires_native
@pytest.mark.parametrize("kind", ["shipped", "loaded"])
def test_a_derived_config_keeps_the_pack(kind, loaded_pack):
    pack = _pack_of_kind(kind, loaded_pack)
    def written():
        return _swerve().with_footprint(RobotFootprint.circle(0.4)).with_game_pack(pack)

    resolved = written()._resolved()
    for derived in (
            written().with_tolerance(0.04, 0.05),
            written().with_tolerance(lambda: 0.04, 0.05),
            written().with_obstacle_margin(0.2),
            written().with_obstacle_margin(lambda: 0.2),
            written().with_tolerance(0.04, 0.05).with_obstacle_margin(0.2),
            resolved.with_constraints(TrajectoryConstraints(1.0, 1.0, 1.0)),
            resolved.with_gains(FollowerGains.defaults()),
            resolved.with_replan_settings(ReplanSettings.defaults())):
        assert derived.selected_game_pack is pack


def test_the_resolved_form_keeps_its_fields_through_its_copies():
    plain = _ResolvedConfig(ReplanSettings.defaults(), TrajectoryConstraints(5.0, 6.0, 7.0),
                            FollowerGains.defaults(), 0.4)
    narrowed = plain.with_constraints(TrajectoryConstraints(1.0, 1.0, 1.0))
    assert narrowed.constraints.max_velocity_mps == pytest.approx(1.0)
    assert narrowed.replan_settings == plain.replan_settings
    assert narrowed.robot_radius_m == plain.robot_radius_m


def test_internal_drive_models_are_not_public():
    import tempo
    for name in ("_ModuleSpec", "_DifferentialSide", "_DifferentialSpec", "_ResolvedConfig"):
        assert name not in tempo.__all__
    assert _ModuleSpec is not ModuleConfigs
    assert _DifferentialSide is not TankSideConfigs
    assert _DifferentialSpec is not TankConfigs
