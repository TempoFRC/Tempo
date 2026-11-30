"""Pure-Python tests for the config parity: PIDConstants, FollowerGains,
the footprint model (BumperConfigs / RobotFootprint), and the internal
settings a TempoConfig resolves through.
the public surface is covered by test_config_parts.py."""

import math

import pytest

from tempo import (
    PIDConstants,
    FollowerGains,
    TrajectoryConstraints,
    ReplanMode,
    ReplanSettings,
    TerrainConfigs,
    BumperConfigs,
    RobotFootprint,
)
from tempo.config import _ConfigSettings, _ModuleSpec, _ResolvedConfig


def _swerve_settings() -> _ConfigSettings:
    return _ConfigSettings()._drivetrain("swerve")


def test_pid_constants_defaults():
    assert PIDConstants(5.0) == PIDConstants(5.0, 0.0, 0.0)
    assert PIDConstants(5.0, kd=0.1) == PIDConstants(5.0, 0.0, 0.1)


def test_follower_gains_six_float_and_pidconstants_equivalent():
    terse = FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.2)
    explicit = FollowerGains(PIDConstants(3.0, 0.0, 0.1), PIDConstants(4.0, 0.0, 0.2))
    assert terse == explicit


def test_follower_gains_flat_accessors():
    g = FollowerGains(PIDConstants(1.0, 2.0, 3.0), PIDConstants(4.0, 5.0, 6.0))
    assert (g.kp_xy, g.ki_xy, g.kd_xy) == (1.0, 2.0, 3.0)
    assert (g.kp_theta, g.ki_theta, g.kd_theta) == (4.0, 5.0, 6.0)


def test_follower_gains_bad_arity():
    with pytest.raises(TypeError):
        FollowerGains(1.0, 2.0, 3.0)


def test_defaults_gains():
    g = FollowerGains.defaults()
    assert g.kp_xy == 8.0 and g.kd_xy == 0.0
    assert g.kp_theta == 6.0 and g.kd_theta == 0.0


# Footprint shapes

def test_footprint_whole_robot_shapes():
    assert RobotFootprint.rectangle(0.8, 0.6).circumradius_m == pytest.approx(math.hypot(0.4, 0.3))
    assert RobotFootprint.square(0.78).circumradius_m == pytest.approx(math.hypot(0.39, 0.39))
    assert RobotFootprint.circle(0.55).circumradius_m == pytest.approx(0.55)
    assert RobotFootprint.hexagon(0.35).circumradius_m == pytest.approx(0.35 / math.cos(math.pi / 6))


def test_footprint_of_uniform_bumpers():
    # 0.6 wide x 0.7 long frame + 0.075 bumpers all around -> 0.75 x 0.85 outer.
    fp = RobotFootprint._framed(0.6, 0.7, BumperConfigs().thickness(0.075))
    assert fp.circumradius_m == pytest.approx(math.hypot(0.425, 0.375))
    assert len(fp.vertices) == 4


def test_footprint_per_side_thickness():
    fp = RobotFootprint._framed(
        0.6, 0.7,
        BumperConfigs().front_thickness(0.20).back_thickness(0.05)
        .left_thickness(0.05).right_thickness(0.05))
    xs = [p.x for p in fp.vertices]
    assert max(xs) == pytest.approx(0.35 + 0.20)
    assert min(xs) == pytest.approx(-(0.35 + 0.05))


def test_footprint_chamfer_reduces_circumradius():
    square = RobotFootprint._framed(0.6, 0.7, BumperConfigs().thickness(0.075))
    chamfered = RobotFootprint._framed(
        0.6, 0.7, BumperConfigs().thickness(0.075).chamfer_corners(0.10))
    assert chamfered.circumradius_m < square.circumradius_m
    assert len(chamfered.vertices) == 8  # each corner -> two vertices


# Internal assembly

def test_builder_explicit_constraints_and_footprint():
    config = (
        _swerve_settings()
        ._set_constraints(TrajectoryConstraints(5, 6, 7, 0, 0))
        ._set_footprint(RobotFootprint.circle(0.46))
        ._build()
    )
    assert config.constraints.max_velocity_mps == 5
    assert config.robot_radius_m == pytest.approx(0.46)
    assert config.gains == FollowerGains.defaults()
    # only the threshold is derived; the non-tunable values keep their defaults.
    assert config.replan_settings.enabled
    assert config.replan_settings.min_interval_s == ReplanSettings.defaults().min_interval_s
    assert config.replan_settings.blend_duration_s == ReplanSettings.defaults().blend_duration_s
    assert not config.replan_settings.async_replan


def _built(builder):
    return (builder
            ._set_constraints(TrajectoryConstraints(5, 6, 7, 0, 0))
            ._set_footprint(RobotFootprint.circle(0.90))
            ._build())


def test_replan_threshold_is_derived_from_tolerance_and_footprint():
    # mirrors the Java assertion: how far off is "far enough" depends on how precisely this robot
    # must arrive and how big it is, not on a constant.
    small = (_swerve_settings()
             ._set_constraints(TrajectoryConstraints(5, 6, 7, 0, 0))
             ._set_footprint(RobotFootprint.circle(0.30))
             ._build())
    big = _built(_swerve_settings())

    assert (big.replan_settings.tracking_error_threshold_m
            > small.replan_settings.tracking_error_threshold_m)
    assert big.replan_settings.tracking_error_threshold_m == pytest.approx(max(3 * 0.05, 0.4 * 0.90))


def test_replan_verbs_scale_the_derived_threshold():
    normal = _built(_swerve_settings()).replan_settings.tracking_error_threshold_m
    eager = _built(_swerve_settings()._replan_eagerly()).replan_settings.tracking_error_threshold_m
    patient = _built(_swerve_settings()._replan_patiently()).replan_settings.tracking_error_threshold_m

    assert eager == pytest.approx(normal * 0.5)
    assert patient == pytest.approx(normal * 2.0)
    assert _built(_swerve_settings()._replan_at(0.254)) \
        .replan_settings.tracking_error_threshold_m == pytest.approx(0.254)
    assert _built(_swerve_settings()._replan_opening_first()).replan_settings.async_replan
    assert not _built(_swerve_settings()._no_replanning()).replan_settings.enabled


def test_drivetrain_entry_points_and_mecanum_is_holonomic():
    assert _built(_swerve_settings()).drivetrain_type == "swerve"
    mec = _built(_ConfigSettings()._drivetrain("mecanum"))
    assert mec.drivetrain_type == "mecanum"
    assert mec.is_holonomic
    assert mec.track_width_m == 0.0
    assert mec.mecanum == _ResolvedConfig.Mecanum(0.8, None)
    assert _built(_swerve_settings()).mecanum is None


def test_builder_bumpers_section():
    config = (
        _swerve_settings()
        ._set_constraints(TrajectoryConstraints(5, 6, 7, 0, 0))
        ._set_footprint(RobotFootprint._framed(0.6, 0.6, BumperConfigs().thickness(0.09)))
        ._build()
    )
    assert config.robot_radius_m == pytest.approx(math.hypot(0.39, 0.39))


def test_builder_pidconstants_gains_overload():
    config = (
        _swerve_settings()
        ._set_constraints(TrajectoryConstraints(5, 6, 7, 0, 0))
        ._set_robot_radius_m(0.5)
        ._set_gains(PIDConstants(3, 0, 0.1), PIDConstants(4, 0, 0.1))
        ._build()
    )
    assert config.gains.kp_xy == 3 and config.gains.kp_theta == 4


def test_builder_radius_from_module_offsets():
    config = (
        _swerve_settings()
        ._set_constraints(TrajectoryConstraints(5, 6, 7, 0, 0))
        ._set_module_offsets([(0.3, 0.3), (-0.3, 0.3), (0.3, -0.3), (-0.3, -0.3)])
        ._build()
    )
    assert config.robot_radius_m == pytest.approx(math.hypot(0.3, 0.3) + 0.08)


def test_builder_requires_constraints():
    with pytest.raises(ValueError, match="needs limits to plan with"):
        _swerve_settings()._set_footprint(RobotFootprint.circle(0.46))._build()


def test_builder_requires_footprint():
    with pytest.raises(ValueError, match="needs the robot.s outline"):
        _swerve_settings()._set_constraints(TrajectoryConstraints(5, 6, 7, 0, 0))._build()


# the settings' own setters, which a resolved config reads through

def test_builder_pid_float_and_pidconstants_overloads_agree():
    # Java: pid(double, double) delegates to gains(new PIDConstants(t),
    # new PIDConstants(r)), and pid(PIDConstants, PIDConstants) to gains(t, r).
    # 5/6 rather than the 3/4 Java writes: 3/4 is also FollowerGains.defaults(),
    # so a no-op _pid would pass on the default.
    terse = _built(_swerve_settings()._pid(5.0, 6.0))
    explicit = _built(_swerve_settings()._pid(PIDConstants(5.0), PIDConstants(6.0)))
    assert terse.gains == explicit.gains

    # ordering is translation first, rotation second; the two are not interchangeable,
    # so a swapped pair has to fail here rather than pass on symmetry.
    assert terse.gains.kp_xy == pytest.approx(5.0)
    assert terse.gains.kp_theta == pytest.approx(6.0)

    # the PIDConstants overload exists to carry ki/kd, which the float form cannot express.
    rich = _built(_swerve_settings()._pid(PIDConstants(3.0, 0.0, 0.1),
                                             PIDConstants(4.0, 0.0, 0.2)))
    assert rich.gains == FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.2)


def test_builder_replanning_section_installs_explicit_settings_verbatim():
    # _resolve_replanning preserves every explicit ReplanSettings field without derivation.
    custom = ReplanSettings(
        enabled=True,
        tracking_error_threshold_m=0.75,
        min_interval_s=0.35,
        blend_duration_s=0.15,
        async_replan=True,
        mode=ReplanMode.REJOIN_PATH,
    )
    settings = _built(_swerve_settings()._replanning(custom)).replan_settings

    assert settings.tracking_error_threshold_m == pytest.approx(0.75)
    assert settings.min_interval_s == pytest.approx(0.35)
    assert settings.blend_duration_s == pytest.approx(0.15)
    assert settings.async_replan
    assert settings.enabled

    # 0.75 differs from the value the derivation produces for this robot, so the
    # assertions above cannot pass by coincidence.
    assert (_built(_swerve_settings()).replan_settings.tracking_error_threshold_m
            != pytest.approx(0.75))


def test_builder_replanning_section_can_disable_replanning():
    off = ReplanSettings.defaults().disabled()
    assert not _built(_swerve_settings()._replanning(off)).replan_settings.enabled


def test_builder_trajectories_section_sets_explicit_constraints():
    # every field of explicit constraints passes through unchanged.
    authored = TrajectoryConstraints(4.0, 3.0, 5.0, 1.0, 0.5, 6.0)
    config = (
        _swerve_settings()
        ._trajectories(authored)
        ._set_footprint(RobotFootprint.circle(0.4))
        ._build()
    )
    # explicit trajectory constraints preserve every field without hardware derivation.
    assert config.constraints == authored


def test_builder_max_angular_velocity_caps_the_chassis_and_is_off_by_default():
    # omitted means unset, and 0.0 is the "no cap" sentinel the planner reads.
    assert _built(_swerve_settings()).max_angular_velocity_radps == pytest.approx(0.0)

    # 8.0 rad/s is the value test_config_parts.py states through LimitsConfigs, so the
    # two ways into the field are pinned to one number.
    capped = _built(_swerve_settings()._max_angular_velocity(8.0))
    assert capped.max_angular_velocity_radps == pytest.approx(8.0)


def test_builder_terrain_section_installs_caps_and_defaults_to_uncapped():
    # mirrors TempoConfigWithTerrainTest: an unconfigured robot reads +inf, the
    # sentinel for "cross at full speed".
    assert _built(_swerve_settings()).terrain.cap_for("bumpLeft") == float("inf")

    terrain = TerrainConfigs().default_cap(2.5).cap("bumpLeft", 1.0)
    config = _built(_swerve_settings()._set_terrain(terrain))

    assert config.terrain.cap_for("bumpLeft") == pytest.approx(1.0)
    assert config.terrain.cap_for("bumpRight") == pytest.approx(2.5)  # falls back to the default
    assert config.terrain.default_cap_mps == pytest.approx(2.5)


def test_builder_terrain_section_refuses_none():
    # Java uses Objects.requireNonNull here; the Python sections raise ValueError.
    with pytest.raises(ValueError, match="terrain"):
        _swerve_settings()._set_terrain(None)


class _FakeMotor:
    """Duck-typed DCMotor exposing only the stall torque the feedforward-lead
    derivation reads, so this test runs without robotpy installed."""

    stallTorque = 40.0


def _kraken_ish_module() -> _ModuleSpec:
    return _ModuleSpec(
        wheel_radius_m=0.0508,
        max_drive_speed_mps=5.5,
        wheel_cof=1.1,
        drive_motor=_FakeMotor(),
        drive_current_limit_a=60.0,
    )


def test_builder_follower_latency_overrides_the_physics_derived_lead():
    # a stated latency replaces the physics-derived lead.
    module = _kraken_ish_module()
    offsets = [(0.3, 0.3), (0.3, -0.3), (-0.3, 0.3), (-0.3, -0.3)]

    def _hardware_builder():
        return (_swerve_settings()
                ._modules(module)
                ._mass(55.0)
                ._set_module_offsets(offsets)
                ._set_constraints(TrajectoryConstraints(5, 6, 7, 0, 0))
                ._set_footprint(RobotFootprint.square(0.8)))

    derived = _hardware_builder()._build()
    expected = module.derive_feedforward_latency(55.0, 4)
    assert expected > 0.0  # a zero here would let "explicit wins" pass without testing anything
    assert derived.follower_latency_s == pytest.approx(expected)

    explicit = _hardware_builder()._follower_latency(0.012)._build()
    assert explicit.follower_latency_s == pytest.approx(0.012)
    # the explicit value replaces the hardware-derived one; it is not averaged with it.
    assert explicit.follower_latency_s != pytest.approx(expected)


def test_builder_follower_latency_applies_without_a_hardware_model():
    # no module physics to derive from, so the explicit value is the only source.
    built = _built(_swerve_settings()._follower_latency(0.02))
    assert built.follower_latency_s == pytest.approx(0.02)
    assert _built(_swerve_settings()).follower_latency_s == pytest.approx(0.0)


def test_obstacle_margin_defaults_overrides_and_copies():
    builder = _swerve_settings()
    assert _built(builder).obstacle_margin_m == 0.10
    for margin in (0.0, 0.12):
        config = _built(builder._obstacle_margin(margin))
        assert config.obstacle_margin_m == margin
        assert config.with_constraints(TrajectoryConstraints(4, 3, 5, 0, 0)).obstacle_margin_m == margin
    for margin in (-0.1, math.nan, math.inf):
        with pytest.raises(ValueError):
            builder._obstacle_margin(margin)
