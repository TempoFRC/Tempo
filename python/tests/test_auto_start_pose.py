"""cached auto endpoints in the current alliance frame, without freezing or latching."""

import math
from dataclasses import replace
from types import SimpleNamespace

import pytest

pytest.importorskip("commands2")

from ._robotpy import Pose2d, Rotation2d, cmd
from tempo import (Alliance, Composer, GamePack, LimitsConfigs, MecanumConfigs,
                   RobotFootprint, Setlist, Tempo, TempoCalibration, TempoConfig,
                   TrajectoryConstraints)
from tempo._geometry import out_pose
from ._setlist_harness import SetlistHarness, _field_config

PACK = '''
[meta]
name = "AutoStartPose"
year = 2026
version = 1
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "rotational"
fieldCenterM = [10.0, 10.0]
'''


@pytest.fixture
def setup():
    Tempo.reset_for_testing()
    harness = SetlistHarness()
    red = [False]

    def configure(toml=PACK, mecanum=False):
        pack = GamePack.from_toml(toml)
        config = ((TempoConfig().with_mecanum(MecanumConfigs())
                   .with_footprint(RobotFootprint.circle(0.2))
                   .with_limits(LimitsConfigs.of(TrajectoryConstraints(4, 3, 5, 0, 0)))
                   .with_game_pack(pack)) if mecanum else
                  replace(_field_config(), selected_game_pack=pack))
        Tempo.configure(lambda: out_pose(harness.pose()), harness._reset, lambda: None,
                        harness._command, config, is_red_alliance=lambda: red[0])

    configure()
    yield harness, red, configure
    Tempo.stop()
    harness.close()
    Tempo.reset_for_testing()


def route(x=1):
    return (Composer.start_at(Pose2d(x, 2, Rotation2d(0.25)))
            .reset_odometry(True).to(Pose2d(3, 2, Rotation2d(0.75))))


def pose(actual, x=1, y=2, heading=0.25):
    assert isinstance(actual, Pose2d)
    assert (actual.x, actual.y, actual.rotation().radians()) == pytest.approx(
        (x, y, heading), abs=1e-12)


def starts_red(harness, auto):
    auto.start()
    for _ in range(10):
        if harness.resets:
            break
        Tempo.update()
        harness.advance()
    assert len(harness.resets) == 1
    pose(out_pose(harness.resets[0]), 19, 18, 0.25 - math.pi)


def test_composer_reads_fresh_alliance_without_freezing_or_latching(setup):
    harness, red, _ = setup
    auto = route()
    pose(auto.get_start_pose())
    assert not auto.is_frozen()
    red[0] = True
    pose(auto.get_start_pose(), 19, 18, 0.25 - math.pi)
    assert not auto.is_frozen()
    auto.to(4, 2)
    starts_red(harness, auto)


def test_setlist_skips_wait_and_command_and_does_not_latch(setup):
    harness, red, _ = setup
    first = route()
    auto = Setlist().wait(0).then(lambda: None).drive(first)
    pose(auto.get_start_pose())
    assert auto._definition is None
    assert not first.is_frozen()
    red[0] = True
    pose(auto.get_start_pose(), 19, 18, 0.25 - math.pi)
    auto.wait(0)
    starts_red(harness, auto)


def test_nested_and_empty_and_live_starts(setup):
    pose(Setlist().then(Setlist().wait(0.1).drive(route())).get_start_pose())
    assert Composer.named("Live").to(3, 2).get_start_pose() is None
    assert Setlist().drive(Tempo.to(3, 2)).drive(route()).get_start_pose() is None
    assert Setlist().wait(0.1).get_start_pose() is None
    assert Setlist().get_start_pose() is None
    assert TempoCalibration.top_speed().get_start_pose() is None


def test_branches_require_every_path_and_identical_first_starts(setup):
    def check():
        pytest.fail("predicate was evaluated")

    assert Setlist().when(check, route()).otherwise(route(2)).get_start_pose() is None
    pose(Setlist().when(check, route()).otherwise(route()).get_start_pose())
    assert Setlist().when(check, route()).get_start_pose() is None
    pose(Setlist().when(check, route()).drive(route()).get_start_pose())
    assert Setlist().when(check, route()).otherwise(Tempo.to(3, 2)).get_start_pose() is None


def test_groups_use_the_existing_first_route_rules(setup):
    pose(Setlist().parallel(route(), Setlist().wait(0.1)).get_start_pose())
    assert Setlist().race(route(), Setlist().wait(0.1)).get_start_pose() is None
    pose(Setlist().deadline(route(), Setlist().wait(0.1)).get_start_pose())
    assert Setlist().deadline(Setlist().wait(0.1), route()).get_start_pose() is None


def test_branch_starts_are_compared_in_the_runtime_frame(setup):
    _, red, _ = setup
    red_route = (Composer.start_at(Pose2d(19, 18, Rotation2d(0.25 - math.pi)))
                 .origin_alliance(Alliance.RED).to(Pose2d(17, 18, Rotation2d(0.75 - math.pi))))
    auto = Setlist().when(lambda: True, route()).otherwise(red_route)
    pose(auto.get_start_pose())
    red[0] = True
    pose(auto.get_start_pose(), 19, 18, 0.25 - math.pi)
    Tempo._alliance_source_for_testing(lambda: Alliance.NEUTRAL)
    pose(auto.get_start_pose())

    pose(auto.get_end_pose(), 3, 2, 0.75)
    pose(Setlist().drive(route()).drive(red_route).get_end_pose(), 3, 2, 0.75)


def test_origin_and_pack_symmetry_match_the_runtime_frame(setup):
    _, red, configure = setup
    red[0] = True
    pose(route().origin_alliance(Alliance.RED).get_start_pose())
    pose(route().origin_alliance(Alliance.NEUTRAL).get_start_pose())
    configure(PACK.replace("rotational", "mirror"))
    pose(route().get_start_pose(), 19, 2, math.pi - 0.25)


def test_every_kind_requires_configuration_even_without_a_start(setup):
    autos = [route(), Tempo.to(3, 2), Setlist(), Setlist().drive(route()),
             Setlist().wait(0.1)]
    calibration = TempoCalibration.top_speed()
    Tempo.reset_for_testing()
    for auto in autos:
        with pytest.raises(RuntimeError) as error:
            auto.get_start_pose()
        assert str(error.value) == (
            "[Tempo] no config is applied yet; call Tempo.configure(...) first")

        with pytest.raises(RuntimeError):
            auto.get_end_pose()
    assert calibration.get_start_pose() is None
    assert calibration.get_end_pose() is None


def test_fixed_ends_are_fresh_and_cached_in_both_frames(setup):
    _, red, _ = setup
    for auto in (route(), Setlist().drive(route())):
        blue_start, blue_end = auto.get_start_pose(), auto.get_end_pose()
        assert blue_start is auto.get_start_pose()
        assert blue_end is auto.get_end_pose()
        pose(blue_end, 3, 2, 0.75)
        red[0] = True
        pose(auto.get_end_pose(), 17, 18, 0.75 - math.pi)
        assert auto.get_start_pose() is not blue_start
        assert auto.get_end_pose() is not blue_end
        assert auto.get_end_pose() is auto.get_end_pose()
        red[0] = False
        pose(auto.get_start_pose())
        pose(auto.get_end_pose(), 3, 2, 0.75)


def test_ends_require_fixed_targets_and_headings(setup):
    _, _, configure = setup

    def live():
        pytest.fail("target supplier was evaluated")

    assert Composer.start_at(Pose2d(1, 2, Rotation2d(0.25))).to(live).get_end_pose() is None
    assert route().aim_target(live).get_end_pose() is None
    assert Composer.start_at(Pose2d(1, 2, Rotation2d(0.25))).to(3, 2).get_end_pose() is None
    fixed_start = Composer.start_at(Pose2d(1, 2, Rotation2d(0.25))).reset_odometry(True).to(3, 2)
    pose(fixed_start.get_end_pose(), 3, 2, 0.25)
    pose(route().to(4, 2).get_end_pose(), 4, 2, 0.75)
    pose(Tempo.to(3, 2).rotation_target(0.5, 0.75).get_end_pose(), 3, 2, 0.75)
    pose(route().rotation_lock(0).to(4, 2).get_end_pose(), 4, 2, 0.25)
    assert Tempo.to(3, 2).get_end_pose() is None
    pose(Tempo.to(Pose2d(3, 2, Rotation2d(0.75))).get_end_pose(), 3, 2, 0.75)
    assert route().arrive_with(cmd("runOnce")(lambda: None)).get_end_pose() is None
    configure(mecanum=True)
    assert fixed_start.get_end_pose() is None


def test_setlist_ends_ignore_trailing_steps_and_recurse(setup):
    pose(Setlist().drive(route()).wait(0.1).then(lambda: None).get_end_pose(), 3, 2, 0.75)
    pose(Setlist().then(Setlist().drive(route())).get_end_pose(), 3, 2, 0.75)
    assert Setlist().wait(0.1).get_end_pose() is None
    assert Setlist().get_end_pose() is None
    pose(Setlist().drive(Tempo.to(Pose2d(3, 2, Rotation2d(0.75)))).get_end_pose(), 3, 2, 0.75)


def test_branch_ends_and_interrupted_groups_must_agree(setup):
    def check():
        pytest.fail("predicate was evaluated")

    assert (Setlist().when(check, route()).otherwise(route().to(Pose2d(4, 2, Rotation2d(0.75))))
            .get_end_pose() is None)
    pose(Setlist().when(check, route()).otherwise(route()).get_end_pose(), 3, 2, 0.75)
    assert Setlist().when(check, route()).get_end_pose() is None
    pose(Setlist().drive(route()).when(check, route()).get_end_pose(), 3, 2, 0.75)
    assert Setlist().race(route(), Setlist().wait(0.1)).get_end_pose() is None
    assert Setlist().deadline(Setlist().wait(0.1), route()).get_end_pose() is None
    pose(Setlist().deadline(route(), Setlist().wait(0.1)).get_end_pose(), 3, 2, 0.75)
    pose(Setlist().race(route(), Setlist().wait(0.1)).drive(route()).get_end_pose(), 3, 2, 0.75)


def test_nested_edits_and_pack_changes_invalidate_answers(setup):
    _, red, configure = setup
    path = route()
    inner = Setlist().drive(path)
    outer = Setlist().then(inner)
    before = outer.get_end_pose()
    path.to(Pose2d(4, 2, Rotation2d(0.75)))
    pose(outer.get_end_pose(), 4, 2, 0.75)
    assert outer.get_end_pose() is not before
    inner.drive(Tempo.to(Pose2d(3, 2, Rotation2d(0.75))))
    pose(outer.get_end_pose(), 3, 2, 0.75)
    path.origin_alliance(Alliance.RED)
    pose(outer.get_start_pose(), 19, 18, 0.25 - math.pi)
    red[0] = True
    pose(outer.get_end_pose(), 17, 18, 0.75 - math.pi)
    configure(PACK.replace("rotational", "mirror"))
    pose(outer.get_end_pose(), 17, 2, math.pi - 0.75)


def test_missing_alliance_uses_blue_until_red_is_reported(setup, monkeypatch):
    from tempo import _wpi_compat

    reported = [None]
    monkeypatch.setattr(_wpi_compat, "alliance", lambda: reported[0])
    Tempo.configure(Tempo.config())
    auto = Setlist().drive(route())
    assert Alliance.from_driver_station() is Alliance.BLUE
    pose(auto.get_start_pose())
    pose(auto.get_end_pose(), 3, 2, 0.75)
    reported[0] = SimpleNamespace(name="RED")
    pose(auto.get_start_pose(), 19, 18, 0.25 - math.pi)
    pose(auto.get_end_pose(), 17, 18, 0.75 - math.pi)


def test_getters_preserve_the_runtime_and_plan_adopted_after_warmup(setup):
    from tempo.wpi.setlist import _root_routes_for_testing

    for auto in (route(), Setlist().drive(route())):
        owner = auto._direct_auto() if isinstance(auto, Composer) else auto
        auto.warmup()
        root = owner._root_for_testing(True)
        command = _root_routes_for_testing(root)[0]
        command._settle_warmup_for_testing()
        warmed = command._warmed_auto
        assert warmed is not None
        plan = warmed._planned_poses(16)
        assert plan
        start, end = auto.get_start_pose(), auto.get_end_pose()
        pose(start)
        pose(end, 3, 2, 0.75)
        for _ in range(5):
            assert start is auto.get_start_pose()
            assert end is auto.get_end_pose()
            auto.warmup()
            command._settle_warmup_for_testing()
            assert start is auto.get_start_pose()
            assert end is auto.get_end_pose()
            assert root is owner._root_for_testing(True)
            assert command is _root_routes_for_testing(root)[0]
            assert warmed is command._warmed_auto
            assert warmed._planned_poses(16) == plan
        auto.start()
        Tempo.update()
        assert command._auto is warmed
        Tempo.stop()


def test_free_ends_respect_whether_their_route_can_reset(setup):
    path = Composer.start_at(Pose2d(1, 2, Rotation2d(0.25))).reset_odometry(True).to(3, 2)
    pose(Setlist().drive(path).get_end_pose(), 3, 2, 0.25)
    assert Setlist().drive(route()).drive(path).get_end_pose() is None
    other = Composer.start_at(Pose2d(1, 2, Rotation2d(0.25))).reset_odometry(True).to(3, 2)
    pose(Setlist().when(lambda: True, path).otherwise(other).get_end_pose(), 3, 2, 0.25)


def test_runtime_headings_carry_until_a_static_target_overrides_them(setup):
    path = (Composer.start_at(Pose2d(1, 2, Rotation2d(0.25))).reset_odometry(True)
            .to(2, 2).facing_travel().to(3, 2))
    assert path.get_end_pose() is None
    path.to(Pose2d(3, 2, Rotation2d(0.75)))
    pose(path.get_end_pose(), 3, 2, 0.75)
