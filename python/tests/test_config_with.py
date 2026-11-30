"""the with_ chain as a whole: calls change the object and return it, order
never matters, a group is copied when it is handed over, the config is copied
when it is configured, and each setting takes the forms it documents."""

from __future__ import annotations

import random

import pytest

from tempo import GamePack, GamePacks, ReplanMode, Tempo, TempoException, WheelTread
from tempo import _live_config, _route_config
from tempo.composer import Composer
from tempo.config import (
    BumperConfigs, Corner, LimitsConfigs, MeasuredConfigs, MecanumConfigs, ModuleConfigs,
    PlanningConfigs, ReplanningConfigs, RobotFootprint, Sensitivity, TankConfigs,
    TankSideConfigs, TempoConfig, TerrainConfigs,
)
from tempo.swerve_modules import SwerveModules
from tempo.types import FollowerGains, PIDConstants, ReplanSettings

from .conftest import _MINIMAL_PACK_TOML, config_refusal, requires_native

_OFFSETS = ((0.3, 0.3), (0.3, -0.3), (-0.3, 0.3), (-0.3, -0.3))
_CLOSED_PACK = "[Tempo] this game pack was closed when another pack replaced it; load it again"
_OTHER_PACK_TOML = _MINIMAL_PACK_TOML.replace("widthM = 20.0", "widthM = 21.0", 1)


class _Motor:
    def __init__(self, stall_torque_nm: float = 7.09, reduction: float = 1.0):
        self._stall = stall_torque_nm
        self._reduction = reduction

    def withReduction(self, ratio: float) -> "_Motor":
        return _Motor(self._stall, self._reduction * ratio)

    def torque(self, _current_a: float) -> float:
        return self._stall * self._reduction


def _module() -> ModuleConfigs:
    return (ModuleConfigs().wheel_radius(0.0508).top_speed(4.5).cof(1.1).motor(_Motor())
            .ratio(6.75).stator_current_limit(60.0))


def _side() -> TankSideConfigs:
    return (TankSideConfigs().motor(_Motor()).ratio(8.0).motor_count(2).wheel_radius(0.0762)
            .stator_current_limit(60.0))


def _tank() -> TankConfigs:
    return TankConfigs().left(_side()).right(_side()).top_speed(4.3).track_width(0.6)


def _swerve() -> TempoConfig:
    return (TempoConfig().with_module(_module()).with_mass(55.0)
            .with_module_offsets(*_OFFSETS).with_footprint(RobotFootprint.circle(0.4)))


def _blob(config: TempoConfig) -> str:
    return _route_config.config_blob(config._resolved())[0]


@pytest.fixture
def clean_tempo():
    Tempo.reset_for_testing()
    yield
    Tempo.reset_for_testing()


def _every_call():
    """one of each with_ call, as (config -> config) steps."""
    return [
        lambda c: c.with_module(_module()),
        lambda c: c.with_module_offsets(*_OFFSETS),
        lambda c: c.with_mass(56.7),
        lambda c: c.with_frame(0.711, 0.711),
        lambda c: c.with_bumpers(BumperConfigs().thickness(0.083).front_thickness(0.089)
                                 .round_corners(0.025)
                                 .chamfer_corner(Corner.BACK_LEFT, 0.03)),
        lambda c: c.with_pid(PIDConstants(9.0, 0.0, 0.1), PIDConstants(7.0, 0.0, 0.05)),
        lambda c: c.with_tolerance(0.03, 0.04),
        lambda c: c.with_lag(0.035),
        lambda c: c.with_limits(LimitsConfigs().max_velocity(3.5).max_acceleration(4.5)
                                .max_centripetal(5.0).max_angular_velocity(6.0)
                                .max_angular_acceleration(20.0)),
        lambda c: c.with_measured(MeasuredConfigs().max_velocity(4.0).max_deceleration(8.0)
                                  .acceleration_at(1.0, 6.0).acceleration_at(2.0, 4.0)
                                  .turning_at(1.0, 6.0, 20.0).lag(0.04).steering_lag(0.03)),
        lambda c: c.with_obstacle_margin(0.06),
        lambda c: c.with_planning(PlanningConfigs().preplan_ahead(3).in_background(True)
                                  .warm_while_disabled(False)),
        lambda c: c.with_replanning(ReplanningConfigs().drift(0.3).rate(20.0).blend(0.2)
                                    .opening_first(True).mode(ReplanMode.NEW_PATH)),
        lambda c: c.with_terrain(TerrainConfigs().default_cap(2.5).cap("bump", 2.0)),
        lambda c: c.with_game_pack(GamePacks.REBUILT_2026),
    ]


@requires_native
def test_the_order_of_the_calls_never_changes_what_reaches_the_core():
    steps = _every_call()
    written = TempoConfig()
    for step in steps:
        step(written)
    expected = _blob(written)
    shuffle = random.Random(2556)
    for _ in range(40):
        order = list(steps)
        shuffle.shuffle(order)
        config = TempoConfig()
        for step in order:
            step(config)
        assert _blob(config) == expected


@pytest.mark.parametrize("index", range(15))
def test_every_with_call_returns_the_same_config(index):
    config = TempoConfig()
    assert _every_call()[index](config) is config


@pytest.mark.parametrize("group, calls", [
    (ModuleConfigs, ((lambda g: g.wheel_radius(0.05)), (lambda g: g.cof(1.2)),
                     (lambda g: g.tread(WheelTread.COLSON)), (lambda g: g.top_speed(4.0)),
                     (lambda g: g.motor(_Motor())), (lambda g: g.motor_count(1)),
                     (lambda g: g.ratio(6.0)), (lambda g: g.stator_current_limit(60)),
                     (lambda g: g.supply_current_limit(40)))),
    (TankSideConfigs, ((lambda g: g.motor(_Motor())), (lambda g: g.motor_count(2)),
                       (lambda g: g.ratio(8.0)), (lambda g: g.wheel_radius(0.07)),
                       (lambda g: g.stator_current_limit(60)))),
    (TankConfigs, ((lambda g: g.left(_side())), (lambda g: g.right(_side())),
                   (lambda g: g.top_speed(4.0)), (lambda g: g.track_width(0.6)),
                   (lambda g: g.cof(1.1)))),
    (MecanumConfigs, ((lambda g: g.strafe_efficiency(0.8)), (lambda g: g.margin(0.1)),
                      (lambda g: g.wheel_offsets(*_OFFSETS)))),
    (LimitsConfigs, ((lambda g: g.max_velocity(4.0)), (lambda g: g.max_acceleration(4.0)),
                     (lambda g: g.max_centripetal(4.0)), (lambda g: g.max_angular_velocity(4.0)),
                     (lambda g: g.max_angular_acceleration(4.0)))),
    (MeasuredConfigs, ((lambda g: g.max_velocity(4.0)), (lambda g: g.max_acceleration(4.0)),
                       (lambda g: g.max_deceleration(4.0)),
                       (lambda g: g.max_angular_velocity(4.0)),
                       (lambda g: g.max_angular_acceleration(4.0)),
                       (lambda g: g.acceleration_at(1.0, 4.0)),
                       (lambda g: g.turning_at(1.0, 4.0, 4.0)), (lambda g: g.lag(0.04)),
                       (lambda g: g.steering_lag(0.03)))),
    (PlanningConfigs, ((lambda g: g.preplan_ahead(1)), (lambda g: g.in_background(True)),
                       (lambda g: g.warm_while_disabled(True)))),
    (ReplanningConfigs, ((lambda g: g.drift(0.3)), (lambda g: g.drift(Sensitivity.LOW)),
                         (lambda g: g.rate(5.0)), (lambda g: g.blend(0.1)),
                         (lambda g: g.opening_first(True)),
                         (lambda g: g.mode(ReplanMode.NEW_PATH)))),
    (TerrainConfigs, ((lambda g: g.default_cap(2.0)), (lambda g: g.cap("bump", 1.0)))),
])
def test_every_group_call_changes_the_group_and_returns_it(group, calls):
    made = group()
    for call in calls:
        assert call(made) is made


def test_with_module_copies_the_group():
    module = _module()
    config = (TempoConfig().with_module(module).with_mass(55.0).with_module_offsets(*_OFFSETS)
              .with_footprint(RobotFootprint.circle(0.4)))
    expected = config.constraints
    module.top_speed(3.0).cof(0.5)
    assert config.constraints == expected
    assert config.with_mass(55.0).constraints == expected


def test_with_tank_copies_the_group_and_its_sides():
    side = _side()
    tank = TankConfigs().left(side).right(side).top_speed(4.3).track_width(0.6)
    config = (TempoConfig().with_tank(tank).with_mass(54.0)
              .with_footprint(RobotFootprint.circle(0.4)))
    tank.track_width(0.9).top_speed(2.0)
    side.motor_count(1)
    assert config.with_mass(54.0).track_width_m == 0.6
    assert config.constraints.max_velocity_mps == 4.3
    assert config.differential_config.left.motor_count == 2


def test_with_mecanum_copies_the_group():
    mecanum = MecanumConfigs().strafe_efficiency(0.7)
    config = (TempoConfig().with_mecanum(mecanum).with_footprint(RobotFootprint.circle(0.4))
              .with_limits(LimitsConfigs().max_velocity(4.0).max_acceleration(3.0)))
    mecanum.strafe_efficiency(0.9)
    assert config.with_mass(50.0).mecanum.strafe_efficiency == 0.7


def test_with_limits_copies_the_group():
    limits = LimitsConfigs().max_velocity(3.0)
    config = _swerve().with_limits(limits)
    limits.max_velocity(1.0)
    assert config.with_mass(55.0).constraints.max_velocity_mps == 3.0


def test_with_measured_copies_the_group():
    measured = MeasuredConfigs().max_velocity(4.0).acceleration_at(1.0, 5.0)
    config = _swerve().with_measured(measured)
    measured.max_velocity(1.0).acceleration_at(2.0, 3.0)
    held = config.with_mass(55.0).measured_limits
    assert held.max_velocity_mps == 4.0
    assert held.acceleration_points == [(1.0, 5.0)]


def test_with_planning_copies_the_group():
    planning = PlanningConfigs().preplan_ahead(3)
    config = _swerve().with_planning(planning)
    planning.preplan_ahead(1)
    assert config.with_mass(55.0).preplan_ahead == 3


def test_with_replanning_copies_the_group():
    replanning = ReplanningConfigs().rate(5.0)
    config = _swerve().with_replanning(replanning)
    replanning.rate(50.0)
    assert config.with_mass(55.0).replan_settings.min_interval_s == pytest.approx(0.2)


def test_with_terrain_copies_the_group():
    terrain = TerrainConfigs().default_cap(2.0).cap("bump", 1.0)
    config = _swerve().with_terrain(terrain)
    terrain.default_cap(9.0).cap("bump", 8.0).cap("other", 7.0)
    held = config.with_mass(55.0).terrain
    assert (held.default_cap_mps, held.per_id_caps) == (2.0, {"bump": 1.0})


@requires_native
def test_composer_replanning_copies_the_group(minimal_pack):
    replanning = ReplanningConfigs().rate(5.0)
    route = Composer.start_at(1.0, 1.0, 0.0).replanning(replanning)
    replanning.rate(50.0)
    assert route._defaults.replan_config.settings().min_interval_s == pytest.approx(0.2)
    assert route._defaults.replan.min_interval_s == pytest.approx(0.2)


def test_a_change_after_a_read_is_seen_by_the_next_read():
    config = _swerve().with_obstacle_margin(0.2)
    assert config.obstacle_margin_m == 0.2
    config.with_obstacle_margin(0.3)
    assert config.obstacle_margin_m == 0.3


def test_nothing_is_resolved_until_the_config_is_read():
    config = TempoConfig().with_module(ModuleConfigs()).with_tank(TankConfigs())
    config.with_bumpers(BumperConfigs()).with_footprint(RobotFootprint.circle(0.4))
    with pytest.raises(ValueError, match="takes one drivetrain"):
        _ = config.constraints


def test_a_name_that_is_not_a_setting_raises_attribute_error():
    with pytest.raises(AttributeError, match="no attribute 'nonsense'"):
        _ = TempoConfig().nonsense


@requires_native
def test_configure_copies_the_config(clean_tempo):
    config = _swerve().with_game_pack(GamePacks.REBUILT_2026).with_obstacle_margin(0.2)
    Tempo.configure(config)
    config.with_obstacle_margin(0.3)
    assert Tempo.config().obstacle_margin_m == 0.2
    Tempo.configure(config)
    assert Tempo.config().obstacle_margin_m == 0.3


@requires_native
def test_a_reused_constant_configures_twice_with_a_loaded_pack(clean_tempo):
    loaded = GamePack.from_toml(_MINIMAL_PACK_TOML)
    constant = _swerve().with_game_pack(loaded)
    Tempo.configure(constant)
    Tempo.configure(constant)
    assert Tempo.pack() is loaded
    assert loaded.field_length_m() == 20.0


@requires_native
def test_a_reused_constant_refuses_a_pack_that_was_closed(clean_tempo):
    loaded = GamePack.from_toml(_MINIMAL_PACK_TOML)
    constant = _swerve().with_game_pack(loaded)
    Tempo.configure(constant)
    other = GamePack.from_toml(_OTHER_PACK_TOML)
    Tempo.configure(_swerve().with_game_pack(other))
    with pytest.raises(TempoException) as refusal:
        Tempo.configure(constant)
    assert str(refusal.value) == _CLOSED_PACK
    assert Tempo.pack() is other, "a refused configure leaves the installed pack"


@requires_native
def test_a_refused_config_leaves_the_installed_one(clean_tempo):
    good = _swerve().with_game_pack(GamePacks.REBUILT_2026)
    Tempo.configure(good)
    before = Tempo.config()
    with pytest.raises(ValueError, match="needs one drivetrain"):
        Tempo.configure(TempoConfig())
    assert Tempo.config() is before


@requires_native
def test_a_default_group_sends_what_no_group_sends():
    plain = _blob(_swerve())
    assert _blob(_swerve().with_replanning(ReplanningConfigs())) == plain
    assert _blob(_swerve().with_planning(PlanningConfigs())) == plain
    assert _blob(_swerve().with_terrain(TerrainConfigs())) == plain
    assert _blob(_swerve().with_measured(MeasuredConfigs())) == plain
    assert _blob(_swerve().with_limits(LimitsConfigs())) == plain


def test_the_default_groups_read_their_standard_values():
    assert ReplanningConfigs().settings() == ReplanSettings.defaults()
    assert ReplanningConfigs().mode() is ReplanMode.REJOIN_PATH
    assert ReplanningConfigs().opening_first() is False
    assert not ReplanningConfigs.off().settings().enabled
    resolved = _swerve()._resolved()
    assert resolved.preplan_ahead == 2
    assert resolved.background_planning is None
    assert resolved.warm_while_disabled is True
    assert TerrainConfigs().cap_for("anything") == float("inf")
    assert MecanumConfigs()._resolve().strafe_efficiency == 0.8
    assert MecanumConfigs()._resolve().mecanum_margin == 0.0
    assert _tank()._spec().wheel_cof == 1.1


def test_replanning_reads_back_its_mode_and_opening_first():
    replanning = ReplanningConfigs().mode(ReplanMode.NEW_PATH).opening_first(True)
    assert replanning.mode() is ReplanMode.NEW_PATH
    assert replanning.opening_first() is True
    assert replanning.opening_first(False) is replanning
    assert replanning.opening_first() is False
    with pytest.raises(TypeError):
        ReplanningConfigs().mode(None)


def test_the_last_drift_wins_whichever_kind_it_is():
    robot = _swerve().with_footprint(RobotFootprint.circle(0.9))._resolved()
    derived = robot.replan_settings.tracking_error_threshold_m

    scale_last = ReplanningConfigs().drift(2.0).drift(Sensitivity.HIGH)
    assert scale_last.resolve_against(robot).tracking_error_threshold_m == pytest.approx(
        derived * 0.5)
    assert (_swerve().with_footprint(RobotFootprint.circle(0.9)).with_replanning(scale_last)
            .replan_settings.tracking_error_threshold_m) == pytest.approx(derived * 0.5)

    exact_last = ReplanningConfigs().drift(Sensitivity.HIGH).drift(2.0)
    assert exact_last.resolve_against(robot).tracking_error_threshold_m == 2.0
    assert (_swerve().with_footprint(RobotFootprint.circle(0.9)).with_replanning(exact_last)
            .replan_settings.tracking_error_threshold_m) == 2.0


def test_a_drift_equal_to_the_record_default_is_exact_on_the_robot():
    def threshold(replanning=None):
        config = _swerve().with_footprint(RobotFootprint.circle(0.9))
        if replanning is not None:
            config.with_replanning(replanning)
        return config.replan_settings.tracking_error_threshold_m

    derived = threshold()
    assert derived == pytest.approx(0.36), "precondition: derived is not the record default"
    assert threshold(ReplanningConfigs()) == derived
    assert threshold(ReplanningConfigs().drift(0.25)) == 0.25
    assert threshold(ReplanningConfigs().drift(0.25).mode(ReplanMode.NEW_PATH)) == 0.25
    assert threshold(ReplanningConfigs().mode(ReplanMode.NEW_PATH)) == derived
    assert threshold(ReplanningConfigs().drift(Sensitivity.HIGH)) == pytest.approx(derived * 0.5)
    assert threshold(ReplanningConfigs().drift(0.25).drift(Sensitivity.LOW)) == pytest.approx(
        derived * 2.0)
    assert threshold(ReplanningConfigs().drift(Sensitivity.LOW).drift(0.25)) == 0.25


@pytest.mark.parametrize("translation, rotation, expected", [
    (5.0, 4.0, FollowerGains(5.0, 0.0, 0.0, 4.0, 0.0, 0.0)),
    (PIDConstants(5.0, 0.1, 0.2), PIDConstants(4.0, 0.3, 0.4),
     FollowerGains(5.0, 0.1, 0.2, 4.0, 0.3, 0.4)),
    (lambda: 5.0, lambda: 4.0, FollowerGains(5.0, 0.0, 0.0, 4.0, 0.0, 0.0)),
    (lambda: 5.0, 4.0, FollowerGains(5.0, 0.0, 0.0, 4.0, 0.0, 0.0)),
    (PIDConstants(5.0, 0.1, 0.2), lambda: 4.0, FollowerGains(5.0, 0.1, 0.2, 4.0, 0.0, 0.0)),
], ids=["numbers", "constants", "number suppliers", "mixed number", "mixed constants"])
def test_with_pid_takes_every_documented_form(translation, rotation, expected):
    config = _swerve().with_pid(translation, rotation)._resolved()
    assert config.gains == expected
    assert _live_config.is_live(config) == (callable(translation) or callable(rotation))


def test_with_pid_refuses_a_bad_value_on_its_own_call():
    with pytest.raises(ValueError, match="gains must not be None"):
        TempoConfig().with_pid(None, 4.0)
    with pytest.raises(ValueError, match="follower gains must be finite"):
        TempoConfig().with_pid(float("nan"), 4.0)
    with pytest.raises(ValueError, match="follower gains must be finite"):
        TempoConfig().with_pid(PIDConstants(1.0, float("inf")), 4.0)


def test_a_plain_pid_after_a_supplier_is_not_live():
    config = _swerve().with_pid(lambda: 5.0, 4.0).with_pid(6.0, 4.0)._resolved()
    assert not _live_config.is_live(config)
    assert config.gains.kp_xy == 6.0


class _Translation:
    def __init__(self, x: float, y: float):
        self.x_m, self.y_m = x, y


@pytest.mark.parametrize("offsets", [
    _OFFSETS,
    (list(_OFFSETS),),
    (_OFFSETS,),
    tuple(_Translation(x, y) for x, y in _OFFSETS),
    ([_Translation(x, y) for x, y in _OFFSETS],),
], ids=["four pairs", "one list", "one tuple", "four translations", "list of translations"])
def test_with_module_offsets_takes_four_positions_or_one_list(offsets):
    config = (TempoConfig().with_module(_module()).with_mass(55.0)
              .with_module_offsets(*offsets).with_footprint(RobotFootprint.circle(0.4)))
    assert config.has_module_physics()
    assert len(config.module_offsets_m) == 4


def test_with_module_offsets_needs_one():
    with pytest.raises(ValueError, match="with_module_offsets needs at least one offset"):
        TempoConfig().with_module_offsets()


@pytest.mark.parametrize("call, kind", [
    (lambda: TempoConfig().with_module("mk4i"), TypeError),
    (lambda: TempoConfig().with_module(None), ValueError),
    (lambda: TempoConfig().with_tank("tank"), TypeError),
    (lambda: TempoConfig().with_tank(None), ValueError),
    (lambda: TempoConfig().with_mecanum("mecanum"), TypeError),
    (lambda: TempoConfig().with_mecanum(None), ValueError),
    (lambda: TempoConfig().with_limits(None), TypeError),
    (lambda: TempoConfig().with_measured(None), TypeError),
    (lambda: TempoConfig().with_planning(None), TypeError),
    (lambda: TempoConfig().with_replanning(None), TypeError),
    (lambda: TempoConfig().with_terrain(None), TypeError),
    (lambda: TempoConfig().with_mass(-1.0), ValueError),
    (lambda: TempoConfig().with_mass(float("nan")), ValueError),
    (lambda: TempoConfig().with_obstacle_margin(None), ValueError),
])
def test_a_bad_value_raises_on_its_own_call(call, kind):
    with pytest.raises(kind):
        call()


def test_the_same_setter_twice_keeps_the_last_value():
    config = (_swerve().with_mass(40.0).with_mass(55.0)
              .with_obstacle_margin(0.3).with_obstacle_margin(0.2)
              .with_tolerance(0.1, 0.1).with_tolerance(0.04, 0.05)
              .with_lag(0.1).with_lag(0.02))
    assert config.robot_mass_kg == 55.0
    assert config.obstacle_margin_m == 0.2
    assert config.default_translation_tolerance_m == 0.04
    assert config.follower_latency_s == 0.02
    limits = LimitsConfigs().max_velocity(1.0).max_velocity(2.0)
    assert _swerve().with_limits(limits).constraints.max_velocity_mps == 2.0


def test_acceleration_and_turning_points_add_up():
    measured = (MeasuredConfigs().acceleration_at(1.0, 5.0).acceleration_at(2.0, 4.0)
                .turning_at(1.0, 6.0, 20.0).turning_at(2.0, 5.0, 15.0))
    assert measured.acceleration_points == [(1.0, 5.0), (2.0, 4.0)]
    assert measured.turning_points == [(1.0, 6.0, 20.0), (2.0, 5.0, 15.0)]
    terrain = TerrainConfigs().cap("a", 1.0).cap("b", 2.0).cap("a", 3.0)
    assert terrain.per_id_caps == {"a": 3.0, "b": 2.0}


def test_a_live_config_reads_its_callables_at_each_read():
    speed = [3.0]
    config = _swerve().with_limits(LimitsConfigs().max_velocity(lambda: speed[0]))
    assert config.constraints.max_velocity_mps == 3.0
    speed[0] = 2.0
    assert config.constraints.max_velocity_mps == 2.0


def test_the_new_groups_are_public_and_the_old_names_are_gone():
    import tempo
    for name in ("TempoConfig", "ModuleConfigs", "TankConfigs", "TankSideConfigs",
                 "MecanumConfigs", "BumperConfigs", "LimitsConfigs", "MeasuredConfigs",
                 "PlanningConfigs", "ReplanningConfigs", "TerrainConfigs", "Corner"):
        assert name in tempo.__all__ and hasattr(tempo, name)
    for name in ("TempoSwerveConfig", "TempoTankConfig", "TempoMecanumConfig",
                 "TempoDifferentialConfig", "DifferentialSide", "TempoModuleConfig",
                 "TempoFootprintConfig", "Bumpers", "CornerStyle", "Frame",
                 "TempoTrajectoryConfig", "TempoMeasuredLimits", "TempoGainsConfig",
                 "TempoPlanningConfig", "TempoReplanningConfig", "TempoTerrainConfig"):
        assert name not in tempo.__all__ and not hasattr(tempo, name)
    assert not hasattr(TempoConfig, "of")


def test_a_preset_is_a_module_config():
    module = SwerveModules.SDS.MK4i(SwerveModules.SdsMk4iGear.L3, _SpeedMotor(), 60)
    assert isinstance(module, ModuleConfigs)
    assert module.wheel_radius(0.05) is module


class _SpeedMotor(_Motor):
    freeSpeed = 600.0

    def withReduction(self, ratio: float) -> "_SpeedMotor":
        return self


def test_with_pid_takes_callables_of_a_kp_and_with_tunable_pid_callables_of_pid_constants():
    numbers = _swerve().with_pid(lambda: 5.0, lambda: 4.0)._resolved()
    assert (numbers.gains.kp_xy, numbers.gains.kp_theta) == (5.0, 4.0)
    assert _live_config.is_live(numbers)

    live = (_swerve().with_tunable_pid(lambda: PIDConstants(5.0, 0.1, 0.2),
                                       lambda: PIDConstants(4.0, 0.0, 0.3))._resolved())
    assert (live.gains.kp_xy, live.gains.ki_xy, live.gains.kd_xy) == (5.0, 0.1, 0.2)
    assert (live.gains.kp_theta, live.gains.kd_theta) == (4.0, 0.3)
    assert _live_config.is_live(live)


def test_each_pid_form_refuses_the_other_forms_supplier():
    with pytest.raises(ValueError, match="with_tunable_pid takes one that returns"):
        _swerve().with_pid(lambda: PIDConstants(5.0), lambda: 4.0)._resolved()
    with pytest.raises(ValueError, match="with_tunable_pid takes two callables"):
        _swerve().with_tunable_pid(lambda: 5.0, lambda: PIDConstants(4.0))._resolved()
    with pytest.raises(ValueError, match="with_tunable_pid takes two callables"):
        TempoConfig().with_tunable_pid(PIDConstants(5.0), lambda: PIDConstants(4.0))


_NEEDS_ACCELERATION = ("LimitsConfigs needs .max_acceleration(...) beside .max_velocity(...),"
                       " or a drivetrain to take the acceleration from")
_NEEDS_VELOCITY = ("LimitsConfigs needs .max_velocity(...) beside .max_acceleration(...),"
                   " or a drivetrain to take the velocity from")
_PARTIAL_LIMITS = {
    "max_velocity": (lambda v: LimitsConfigs().max_velocity(v(3.0)), _NEEDS_ACCELERATION),
    "max_velocity and max_centripetal": (
        lambda v: LimitsConfigs().max_velocity(v(3.0)).max_centripetal(v(4.0)),
        _NEEDS_ACCELERATION),
    "max_acceleration": (lambda v: LimitsConfigs().max_acceleration(v(4.0)), _NEEDS_VELOCITY),
    "max_centripetal": (lambda v: LimitsConfigs().max_centripetal(v(4.0)), _NEEDS_VELOCITY),
    "max_acceleration and max_centripetal": (
        lambda v: LimitsConfigs().max_acceleration(v(4.0)).max_centripetal(v(4.0)),
        _NEEDS_VELOCITY),
    "max_angular_velocity": (lambda v: LimitsConfigs().max_angular_velocity(v(4.0)), None),
    "max_angular_acceleration": (
        lambda v: LimitsConfigs().max_angular_acceleration(v(9.0)), None),
    "both angular limits": (
        lambda v: LimitsConfigs().max_angular_velocity(v(4.0)).max_angular_acceleration(v(9.0)),
        None),
}
_NO_DRIVE_MODEL = {
    "mecanum": lambda: TempoConfig().with_mecanum(MecanumConfigs()),
    "swerve without a mass": lambda: TempoConfig().with_module(
        ModuleConfigs().wheel_radius(0.05).motor(_SpeedMotor()).ratio(6.75)
        .stator_current_limit(60.0)),
}


@pytest.mark.parametrize("given", ("numbers", "callables"))
@pytest.mark.parametrize("drive", _NO_DRIVE_MODEL)
@pytest.mark.parametrize("partial", _PARTIAL_LIMITS)
def test_partial_limits_with_no_drive_model_are_refused_as_every_binding_words_it(
        partial, drive, given):
    limits, message = _PARTIAL_LIMITS[partial]
    value = (lambda number: number) if given == "numbers" else (lambda number: lambda: number)
    config = (_NO_DRIVE_MODEL[drive]().with_footprint(RobotFootprint.circle(0.4))
              .with_limits(limits(value)))
    with pytest.raises(ValueError) as refused:
        config._resolved()
    assert str(refused.value) == (message or config_refusal("noLimits"))


def test_turn_limits_alone_sit_on_a_drive_model():
    limits = LimitsConfigs().max_angular_velocity(4.0).max_angular_acceleration(9.0)
    assert _swerve().with_limits(limits)._resolved().max_angular_velocity_radps == 4.0
