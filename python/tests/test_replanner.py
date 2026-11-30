"""tests for Replanner lifecycle, ticking, and rotation profiles."""

from __future__ import annotations
import math
import pytest
from .conftest import requires_native


@requires_native
def test_build_and_tick(minimal_pack):
    from tempo.replanner import Replanner
    from tempo._geometry import _Pose, _Point
    from tempo._heading_spec import HeadingSpec
    from tempo.alliance import Alliance

    with Replanner.build(
        minimal_pack,
        _config(),
        Alliance.NEUTRAL,
        HeadingSpec.hold(0.0),
        _Pose(2.0, 5.0, 0.0),
        _Point(10.0, 5.0),
        0.0,
    ) as r:
        speeds = r.tick(_Pose(2.0, 5.0, 0.0), 0.0)
        assert math.isfinite(speeds.vx)
        assert math.isfinite(speeds.vy)
        assert math.isfinite(speeds.omega)


def _assert_plan_within(replanner, omega_limit, alpha_limit):
    """the planned heading, sampled every 5 ms over the first ten seconds, turns no
    faster than omega_limit and changes its rate no faster than alpha_limit"""
    dt = 0.005
    previous_heading = replanner.target_pose(0.0).rotation().radians()
    previous_rate = None
    for i in range(1, 2001):
        heading = replanner.target_pose(i * dt).rotation().radians()
        rate = math.remainder(heading - previous_heading, 2 * math.pi) / dt
        assert abs(rate) <= omega_limit + 1e-6, (i * dt, rate)
        if previous_rate is not None:
            assert abs(rate - previous_rate) <= alpha_limit * dt + 1e-6, (i * dt, rate)
        previous_heading = heading
        previous_rate = rate


@requires_native
def test_angular_acceleration_limits_the_plan_and_feedback_exceeds_it(minimal_pack):
    from dataclasses import replace
    from tempo.replanner import Replanner
    from tempo._geometry import _Pose, _Point
    from tempo._heading_spec import HeadingSpec
    from tempo.alliance import Alliance

    config = _config()
    config = replace(config, replan_settings=replace(config.replan_settings, enabled=False),
                     max_angular_velocity_radps=2.0, max_angular_acceleration_radps2=0.5)
    start = _Pose(2.0, 5.0, 0.0)
    with Replanner.build(minimal_pack, config, Alliance.NEUTRAL,
                         HeadingSpec.to_angle(0.0, math.pi / 2), start,
                         _Point(2.1, 5.0), 0.0) as replanner:
        assert 0 < replanner.target_pose(1.0).rotation().radians() <= 0.25 + 1e-6
        assert replanner.target_pose(1000).rotation().radians() == pytest.approx(math.pi / 2)
        _assert_plan_within(replanner, 2.0, 0.5)
        # a robot held at its start falls behind the plan, and the heading feedback
        # asks for more than the plan's limits, as PathPlanner's and Choreo's
        # followers do
        previous = replanner.tick(start, 0.0).omega
        largest_step = 0.0
        for i in range(1, 151):
            omega = replanner.tick(start, i * 0.02).omega
            largest_step = max(largest_step, abs(omega - previous))
            previous = omega
        assert largest_step > 0.5 * 0.02


@requires_native
@pytest.mark.parametrize("robot_omega,robot_alpha,path_omega,path_alpha", [
    (0.0, 0.0, 0.1, 0.2),
    (2.0, 0.5, 0.1, 0.2),
    (0.05, 0.1, 1.0, 2.0),
    (0.1, 0.2, 0.0, 0.0),
])
def test_path_angular_limits_intersect_robot_caps(
        minimal_pack, robot_omega, robot_alpha, path_omega, path_alpha):
    from dataclasses import replace
    from tempo.replanner import Replanner
    from tempo._geometry import _Pose, _Point
    from tempo._heading_spec import HeadingSpec
    from tempo.alliance import Alliance

    config = _config()
    config = replace(config,
        constraints=replace(config.constraints, max_angular_velocity_rad_s=path_omega,
                            max_angular_acceleration_rad_s2=path_alpha),
        replan_settings=replace(config.replan_settings, enabled=False),
        max_angular_velocity_radps=robot_omega, max_angular_acceleration_radps2=robot_alpha)
    omega_limit = min(value for value in (robot_omega, path_omega) if value > 0)
    alpha_limit = min(value for value in (robot_alpha, path_alpha) if value > 0)
    start = _Pose(2.0, 5.0, 0.0)
    with Replanner.build(minimal_pack, config, Alliance.NEUTRAL,
                         HeadingSpec.to_angle(0.0, math.pi / 2), start,
                         _Point(2.1, 5.0), 0.0) as replanner:
        assert 0 < replanner.target_pose(1.0).rotation().radians() <= alpha_limit / 2 + 1e-6
        assert replanner.target_pose(1000).rotation().radians() == pytest.approx(math.pi / 2)
        _assert_plan_within(replanner, omega_limit, alpha_limit)


@requires_native
def test_is_complete_false_at_start(minimal_pack):
    from tempo.replanner import Replanner
    from tempo._geometry import _Pose, _Point
    from tempo._heading_spec import HeadingSpec
    from tempo.alliance import Alliance

    with Replanner.build(
        minimal_pack, _config(), Alliance.NEUTRAL,
        HeadingSpec.hold(0.0),
        _Pose(2.0, 5.0, 0.0), _Point(10.0, 5.0), 0.0,
    ) as r:
        assert not r.is_complete(0.0)
        assert r.is_complete(1000.0)


@requires_native
def test_tracking_error_zero_at_start(minimal_pack):
    from tempo.replanner import Replanner
    from tempo._geometry import _Pose, _Point
    from tempo._heading_spec import HeadingSpec
    from tempo.alliance import Alliance

    start = _Pose(2.0, 5.0, 0.0)
    with Replanner.build(
        minimal_pack, _config(), Alliance.NEUTRAL,
        HeadingSpec.hold(0.0), start, _Point(10.0, 5.0), 0.0,
    ) as r:
        err = r.tracking_error_m(start, 0.0)
        assert err < 0.01


@requires_native
def test_tracking_error_is_cross_track_when_offset(minimal_pack):
    from tempo.replanner import Replanner
    from tempo._geometry import _Pose, _Point
    from tempo._heading_spec import HeadingSpec
    from tempo.alliance import Alliance

    start = _Pose(2.0, 5.0, 0.0)
    with Replanner.build(
        minimal_pack, _config(), Alliance.NEUTRAL,
        HeadingSpec.hold(0.0), start, _Point(10.0, 5.0), 0.0,
    ) as r:
        # Offset 0.3 m along the +X path and 0.4 m across it. The replan trigger is
        # the CROSS-track distance, so the along-track 0.3 m is ignored and only the
        # 0.4 m perpendicular offset is reported.
        offset = _Pose(start.x + 0.3, start.y + 0.4, 0.0)
        err = r.tracking_error_m(offset, 0.0)
        assert abs(err - 0.4) < 0.02


@requires_native
def test_planned_poses_returns_reasonable_count(minimal_pack):
    from tempo.replanner import Replanner
    from tempo._geometry import _Pose, _Point
    from tempo._heading_spec import HeadingSpec
    from tempo.alliance import Alliance

    with Replanner.build(
        minimal_pack, _config(), Alliance.NEUTRAL,
        HeadingSpec.hold(0.0), _Pose(2.0, 5.0, 0.0), _Point(10.0, 5.0), 0.0,
    ) as r:
        poses = r.planned_poses(50)
        assert 2 <= len(poses) <= 50


@requires_native
def test_fixed_rotation(minimal_pack):
    """a baked end keyframe ramps the heading to a fixed angle."""
    from tempo.replanner import Replanner
    from tempo._geometry import _Pose, _Point
    from tempo._heading_spec import HeadingSpec
    from tempo.alliance import Alliance

    with Replanner.build(
        minimal_pack, _config(), Alliance.NEUTRAL,
        HeadingSpec.to_angle(0.0, math.pi / 2),
        _Pose(2.0, 5.0, 0.0), _Point(10.0, 5.0), 0.0,
    ) as r:
        speeds = r.tick(_Pose(2.0, 5.0, 0.0), 0.0)
        assert math.isfinite(speeds.omega)
        # the baked heading profile ramps 0 -> π/2 across the trajectory.
        headings = r.sampled_rotation_headings(10)
        assert abs(headings[0]) < 1e-3
        assert abs(headings[-1] - math.pi / 2) < 1e-3


@requires_native
def test_reactive_aim_rotation(minimal_pack):
    """a reactive aim at a point produces a per-tick heading override."""
    from tempo.replanner import Replanner
    from tempo._geometry import _Pose, _Point
    from tempo._heading_spec import HeadingSpec
    from tempo._aim import Aim
    from tempo.alliance import Alliance

    target = _Point(10.0, 5.0)
    reactive = [Aim.toward(target).from_(0.0)]
    with Replanner.build(
        minimal_pack, _config(), Alliance.NEUTRAL,
        HeadingSpec.hold(0.0),
        _Pose(2.0, 5.0, 0.0), target, 0.0,
        aims=reactive,
    ) as r:
        assert r.has_reactive_rotation()
        speeds = r.tick(_Pose(2.0, 5.0, 0.0), 0.0)
        assert math.isfinite(speeds.vx)


@requires_native
def test_build_takes_an_end_heading_or_none_to_hold(minimal_pack):
    """the rotation argument is the heading to arrive at, in radians or as a
    Rotation2d, or None to hold the start heading."""
    from tempo.replanner import Replanner
    from tempo._geometry import _Pose, _Point
    from tempo.alliance import Alliance

    class Rotation:
        def radians(self):
            return 1.2

    start = _Pose(2.0, 5.0, 0.3)
    for end_heading, expected in ((None, [0.3]), (1.2, [0.3, 1.2]), (Rotation(), [0.3, 1.2])):
        with Replanner.build(minimal_pack, _config(), Alliance.NEUTRAL, end_heading,
                             start, _Point(8.0, 5.0), 0.0) as r:
            rotation = r.rotation
            assert rotation.start_heading_rad == pytest.approx(0.3)
            assert ([rotation.start_heading_rad]
                    + [k.angle_rad for k in rotation.keyframes]) == pytest.approx(expected)
            assert [k.at_fraction for k in rotation.keyframes] == [1.0] * (len(expected) - 1)
    with pytest.raises(TypeError, match="end heading"):
        Replanner.build(minimal_pack, _config(), Alliance.NEUTRAL, "north",
                        start, _Point(8.0, 5.0), 0.0)


@requires_native
def test_close_frees_handle(minimal_pack):
    from tempo.replanner import Replanner
    from tempo.types import TempoException
    from tempo._geometry import _Pose, _Point
    from tempo._heading_spec import HeadingSpec
    from tempo.alliance import Alliance

    r = Replanner.build(
        minimal_pack, _config(), Alliance.NEUTRAL,
        HeadingSpec.hold(0.0), _Pose(2.0, 5.0, 0.0), _Point(10.0, 5.0), 0.0,
    )
    r.close()
    with pytest.raises(TempoException):
        r.tick(_Pose(2.0, 5.0, 0.0), 0.0)


def _config():
    from tempo.config import _ResolvedConfig
    from tempo.types import ReplanSettings, TrajectoryConstraints, FollowerGains
    return _ResolvedConfig(
        replan_settings=ReplanSettings.defaults(),
        constraints=TrajectoryConstraints(5.0, 6.0, 7.0, 0.0, 0.0),
        gains=FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1),
        robot_radius_m=0.4,
    )


@requires_native
@pytest.mark.parametrize("shape", ["circle", "rectangle"])
@pytest.mark.parametrize("front_m", [0.0, 0.2])
def test_explicit_footprint_builds_with_and_without_extension(minimal_pack, shape, front_m):
    from dataclasses import replace
    from tempo.config import RobotFootprint
    from tempo.replanner import Replanner
    from tempo.robot_extension import RobotExtension
    from tempo._heading_spec import HeadingSpec
    from tempo.alliance import Alliance
    from tempo._geometry import _Pose, _Point

    footprint = (RobotFootprint.circle(0.4) if shape == "circle"
                 else RobotFootprint.rectangle(0.4, 0.8))
    with Replanner.build(
        minimal_pack, replace(_config(), footprint=footprint), Alliance.NEUTRAL,
        HeadingSpec.hold(0.0), _Pose(2.0, 5.0, 0.0), _Point(10.0, 5.0), 0.0,
        extension=RobotExtension.front(front_m),
    ) as replanner:
        assert len(replanner.planned_poses(20)) >= 2
        assert math.isfinite(replanner.tick(_Pose(2.0, 5.0, 0.0), 0.02).vx)


@requires_native
def test_radius_only_extension_sends_resolved_outline_to_native(minimal_pack, monkeypatch):
    import ctypes
    from tempo import replanner as module
    from tempo.robot_extension import RobotExtension
    from tempo._heading_spec import HeadingSpec
    from tempo.alliance import Alliance
    from tempo._geometry import _Pose, _Point

    native_new = module._lib.tempo_replanner_new_with_margin_v1
    seen = []

    def inspect_and_build(config_ptr, *args):
        config = ctypes.cast(config_ptr, ctypes.POINTER(module.CReplannerConfig)).contents
        assert config.footprint_vertex_count == 32
        assert config.footprint_vertices_ptr
        assert config.extension.front_m == pytest.approx(0.5)
        assert args[-1] == pytest.approx(0.10)
        seen.append(True)
        return native_new(config_ptr, *args)

    monkeypatch.setattr(module._lib, "tempo_replanner_new_with_margin_v1", inspect_and_build)
    with module.Replanner.build(
        minimal_pack, _config(), Alliance.NEUTRAL, HeadingSpec.hold(0.0),
        _Pose(2.0, 5.0, 0.0), _Point(10.0, 5.0), 0.0,
        extension=RobotExtension.front(0.5),
    ) as replanner:
        assert len(replanner.planned_poses(20)) >= 2
    assert seen == [True]


@requires_native
@pytest.mark.parametrize("kind", ["supplied", "toward", "zone"])
@pytest.mark.parametrize("front_m", [0.0, 0.25])
def test_reactive_outline_detours_and_arrives_without_overlap(kind, front_m):
    from dataclasses import replace
    from tempo.config import RobotFootprint
    from tempo.game_pack import GamePack
    from tempo.replanner import Replanner
    from tempo.robot_extension import RobotExtension
    from tempo._heading_spec import HeadingSpec
    from tempo._aim import Aim
    from tempo.condition import Condition
    from tempo.alliance import Alliance
    from tempo.types import TrajectoryConstraints
    from tempo._geometry import _Pose, _Point

    toml = '''[meta]
name="reactive-clearance"
year=2026
version=1
[field]
lengthM=20.0
widthM=20.0
origin="alwaysBlue"
symmetry="none"
[[obstacles]]
id="wall"
shape="rectangle"
minM=[4.0,5.25]
maxM=[8.0,6.25]
[[regions]]
id="arm"
shape="rectangle"
minM=[3.1,0.0]
maxM=[20.0,20.0]
'''
    footprint = RobotFootprint.rectangle(0.2, 0.9 - 2 * front_m)
    cfg = replace(_config(), footprint=footprint, robot_radius_m=footprint.circumradius_m,
                  constraints=TrajectoryConstraints(3, 3, 3, 0, 0),
                  replan_settings=_config().replan_settings.disabled())
    aim = (Aim.heading(lambda: math.pi / 2) if kind == "supplied" else
           Aim.toward(_Point(6, 100)) if kind == "toward" else
           Aim.heading(math.pi / 2).when(Condition.entered("arm")))
    with GamePack.from_toml(toml) as pack:
        pose = _Pose(2, 5, 0)
        with Replanner.build(pack, cfg, Alliance.NEUTRAL, HeadingSpec.hold(0), pose,
                             _Point(10, 5), 0, aims=[aim],
                             extension=RobotExtension.front(front_m)) as replanner:
            interior = 0
            for tick in range(400):
                speeds = replanner.tick(pose, tick * 0.02)
                s, c = math.sin(pose.rotation().radians()), math.cos(pose.rotation().radians())
                pose = _Pose(pose.x + 0.02 * (c * speeds.vx - s * speeds.vy),
                              pose.y + 0.02 * (s * speeds.vx + c * speeds.vy),
                              pose.rotation().radians() + 0.02 * speeds.omega)
                if 4.5 < pose.x < 7.5:
                    interior += 1
                    top = pose.y + 0.45 * abs(math.sin(pose.rotation().radians())) + 0.1 * abs(math.cos(pose.rotation().radians()))
                    assert top <= 5.25 + 1e-6, f"actual footprint overlap at {pose}"
            assert interior > 10
            assert pose.x == pytest.approx(10, abs=0.05)
            assert abs(pose.rotation().radians()) > 1.0
            assert replanner.is_complete(8.0)


def _plan_duration(pack, config, end, aims=None):
    """the earliest time, to 1 ms, at which a standalone plan from (4, 4) facing
    +x to ``end`` reports itself complete."""
    from tempo.replanner import Replanner
    from tempo._heading_spec import HeadingSpec
    from tempo.alliance import Alliance
    from tempo._geometry import _Pose

    with Replanner.build(pack, config, Alliance.NEUTRAL, HeadingSpec.hold(0.0),
                         _Pose(4.0, 4.0, 0.0), end, 0.0, aims=aims) as replanner:
        assert replanner.target_pose(0.0) is not None
        low, high = 0.0, 1.0
        while not replanner.is_complete(high):
            high *= 2.0
            assert high < 1000.0, "the plan never completes"
        while high - low > 1e-3:
            mid = 0.5 * (low + high)
            if replanner.is_complete(mid):
                high = mid
            else:
                low = mid
        return high


def _mecanum_config(**settings):
    from dataclasses import replace
    from tempo.config import _ResolvedConfig
    return replace(_config(), drivetrain_type="mecanum",
                   mecanum=_ResolvedConfig.Mecanum(**settings))


@requires_native
def test_mecanum_strafe_takes_longer_than_the_same_swerve_move(minimal_pack):
    from tempo._geometry import _Point

    sideways = _Point(4.0, 7.0)
    swerve = _plan_duration(minimal_pack, _config(), sideways)
    mecanum = _plan_duration(minimal_pack, _mecanum_config(strafe_efficiency=0.6), sideways)
    assert mecanum > swerve * 1.05, (mecanum, swerve)
    with_offsets = _plan_duration(minimal_pack, _mecanum_config(
        strafe_efficiency=0.6,
        wheel_offsets=((0.25, 0.25), (0.25, -0.25), (-0.25, 0.25), (-0.25, -0.25))), sideways)
    assert with_offsets > swerve * 1.05, (with_offsets, swerve)


@requires_native
def test_swerve_plan_is_the_same_in_every_direction(minimal_pack, monkeypatch):
    from tempo import replanner as module
    from tempo._aim import Aim
    from tempo._geometry import _Point

    def refuse(*_args):
        raise AssertionError("a swerve plan took the mecanum constructor")

    monkeypatch.setattr(module._lib, "tempo_replanner_new_mecanum_v2", refuse)
    forward = _plan_duration(minimal_pack, _config(), _Point(7.0, 4.0))
    assert _plan_duration(minimal_pack, _config(), _Point(4.0, 7.0)) == pytest.approx(
        forward, abs=2e-3)
    assert _plan_duration(minimal_pack, _config(), _Point(7.0, 4.0),
                          aims=[Aim.heading(math.pi / 2)]) == pytest.approx(forward, abs=2e-3)


@requires_native
def test_planned_aims_share_mecanum_wheel_capacity_with_translation(minimal_pack, monkeypatch):
    from tempo import replanner as module
    from tempo._aim import Aim
    from tempo._geometry import _Point

    native_new = module._lib.tempo_replanner_new_mecanum_v2
    flags = []

    def record(*args):
        flags.append((args[8], args[9], args[10]))
        return native_new(*args)

    monkeypatch.setattr(module._lib, "tempo_replanner_new_mecanum_v2", record)
    config = _mecanum_config(strafe_efficiency=0.6)
    fixed = _plan_duration(minimal_pack, config, _Point(7.0, 4.0))
    aimed = _plan_duration(minimal_pack, config, _Point(7.0, 4.0),
                           aims=[Aim.heading(math.pi / 2)])
    assert aimed > fixed * 1.05, (aimed, fixed)
    assert flags[0][0] == pytest.approx(0.6) and math.isnan(flags[0][1]) and flags[0][2] == 0
    assert flags[1][2] == 1
