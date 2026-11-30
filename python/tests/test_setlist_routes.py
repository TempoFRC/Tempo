"""connecting drives decided on the robot: a route after the auto's first
compares the live pose with its start as it begins, whatever ran before it,
and drives there first when the robot misses it. Only the auto's first route
localizes. Mirrors the Java ``SetlistRouteTest``."""

import pytest

# the robotpy stack is optional; CI installs pytest only. These tests import it at
# module scope, so collection must skip rather than error when it is absent.
pytest.importorskip("commands2")

import math

import commands2

from tempo import Alliance, Composer, Setlist, Speed, Tempo, TrajectoryConstraints
from tempo._geometry import _Point, _Pose
from tempo.wpi.setlist import (
    _connected_for_testing,
    _last_connector_for_testing,
    _root_routes_for_testing,
    _route_for_testing,
)
from tempo.wpi.tempo_command import TempoCommand

from ._robotpy import ChassisSpeeds
from ._setlist_harness import distance, harness  # noqa: F401  (fixture)
from ._robotpy import UserCommand  # noqa: E402

_MIRROR_PACK_TOML = """
[meta]
name = "Mirror routes"
year = 2026
version = 1

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "mirror"
fieldCenterM = [8.0, 6.0]
"""


class _Counting(UserCommand):
    def __init__(self, *requirements):
        super().__init__()
        self.initializes = 0
        self.addRequirements(*requirements)

    def initialize(self):
        self.initializes += 1

    def isFinished(self):
        return True


def _route(start, end):
    return Composer.start_at(start).to(end)


def _aimed():
    route = (Composer.start_at(_Pose(2, 2, 0)).reset_odometry(True)
             .to(_Point(4, 2)).aim_target(_Point(10, 10)))
    return route


def _configure_as_tank(monkeypatch):
    from tempo.config import _ResolvedConfig
    from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints

    config = _ResolvedConfig(
        replan_settings=ReplanSettings.defaults(),
        constraints=TrajectoryConstraints(4.5, 5.0, 6.0, 0.0, 0.0),
        gains=FollowerGains.defaults(),
        robot_radius_m=0.2,
        drivetrain_type="differential",
        track_width_m=0.6,
    )
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: config))
    monkeypatch.setattr(Tempo, "_active_config", config)


def _assert_never_strafes(harness):
    for tick in harness.ticks:
        assert tick.speeds.vy == pytest.approx(0.0, abs=1e-12), (
            f"a tank never strafes; step {tick.step} at {tick.pose}")


def _policies(setlist):
    return [command._reset_policy for command in setlist._compiled_routes_for_testing()]


def _assert_reached(harness, x, y):
    assert (distance(harness.pose(), x, y)
            <= Tempo.config().default_translation_tolerance_m + 1e-9), (
        f"the robot ended at {harness.pose()}")


def _assert_arrives_at_start_before_first_target(harness, step, start, target,
                                                 check_heading=True):
    """the connecting drive before ``step``'s route leaves the robot on the
    route's start within the arrival tolerance, and the route reaches its first
    target only after that."""
    translation_tol_m = Tempo.config().default_translation_tolerance_m
    rotation_tol_rad = Tempo.config().default_rotation_tolerance_rad
    ticks = harness.ticks
    route_start = harness.route_start(step)
    assert route_start > 0, f"route step {step} never ran"
    connector_start = next(i for i, tick in enumerate(ticks) if tick.step == step)
    handoff = ticks[route_start].pose
    # a drive that flows into its route hands over moving, within the moving
    # handover distance of the start, as a leg flowing into the next one does
    speeds = ticks[route_start].speeds
    within = (max(translation_tol_m, Tempo.config().replan_settings.tracking_error_threshold_m)
              if math.hypot(speeds.vx, speeds.vy) > 1e-9 else translation_tol_m)
    assert distance(handoff, start.x, start.y) <= within + 1e-9, (
        f"route started {distance(handoff, start.x, start.y)} m from its authored start")
    error = handoff.rotation().radians() - start.rotation().radians()
    assert (not check_heading
            or abs(math.atan2(math.sin(error), math.cos(error))) <= rotation_tol_rad + 1e-9), (
        f"route started at heading {handoff.rotation().radians()}")
    for tick in ticks[connector_start:route_start]:
        assert distance(tick.pose, target.x, target.y) > translation_tol_m, (
            "robot reached the first target before the connecting drive finished")
    assert (any(distance(tick.pose, target.x, target.y) <= translation_tol_m
                for tick in ticks[route_start:])
            or distance(harness.pose(), target.x, target.y) <= translation_tol_m), (
        "route never reached its first target")


def test_the_frozen_tree_holds_no_connecting_drives(harness):
    first = _route(_Pose(0, 0, 0), _Pose(1, 0, math.pi))
    far = _route(_Pose(3, 0, 0), _Pose(4, 0, 0))
    joined = Setlist.named("far").drive(first).drive(far)
    assert joined._shape_for_testing() == "sequence(route, route)"
    assert _policies(joined) == ["authored", "force_no_reset"]


def test_a_join_that_meets_runs_the_route_directly(harness):
    first = _route(_Pose(2, 2, 0), _Pose(4, 2, 0)).reset_odometry(True)
    second = _route(_Pose(4, 2, 0), _Pose(6, 2, 0))
    compiled = Setlist.named("meets").drive(first).drive(second)._compiled_steps_for_testing()
    compiled[0].mark_start(harness.t)
    assert harness.run_step(compiled, 0)
    # the robot stands inside the join tolerance of the second route's start.
    harness.place(_Pose(4.006, 2.004, math.radians(0.9)))
    assert harness.run_step(compiled, 1)
    assert not _connected_for_testing(compiled[1][1])
    assert len(harness.resets) == 1, "only the first route localizes"
    _assert_reached(harness, 6, 2)


def test_routes_that_end_inside_their_arrival_tolerance_chain_without_connecting_drives(harness):
    a = Composer.start_at(_Pose(2, 2, 0)).reset_odometry(True).to(_Pose(5, 3, 0.5))
    b = Composer.start_at(_Pose(5, 3, 0.5)).to(_Pose(8, 2, 0))
    c = Composer.start_at(_Pose(8, 2, 0)).to(_Pose(8, 6, 1.0))
    compiled = Setlist.named("chain").drive(a).drive(b).drive(c)._compiled_steps_for_testing()
    compiled[0].mark_start(harness.t)
    # each route stops inside the default 5 cm / 3 degree tolerance of the next one's
    # start, more than a centimeter and a degree off it, as a robot that settles short does
    settled = [_Pose(5.03, 2.98, 0.5 + math.radians(2)), _Pose(7.97, 2.03, math.radians(-2))]
    assert harness.run_step(compiled, 0)
    for step in (1, 2):
        harness.place(settled[step - 1])
        assert harness.run_step(compiled, step)
        assert not _connected_for_testing(compiled[1][step]), (
            f"route {step} connected from {settled[step - 1]}")
    _assert_reached(harness, 8, 6)


def test_the_ended_routes_own_arrival_tolerance_decides_the_join(harness):
    loose = Composer.start_at(_Pose(2, 2, 0)).reset_odometry(True)
    loose.to(_Pose(4, 2, 0)).arrive_within(0.2, math.radians(10))
    second = _route(_Pose(4, 2, 0), _Pose(6, 2, 0))
    compiled = (Setlist.named("loose").drive(loose).then(_Counting(harness.drive))
                .drive(second)._compiled_steps_for_testing())
    run = compiled[0]
    run.mark_start(harness.t)

    # 15 cm and 8 degrees off is inside the 20 cm / 10 degree tolerance the route
    # ended with, so the next route runs from there.
    assert harness.run_step(compiled, 0)
    assert run.join_translation_tolerance_m == pytest.approx(0.2)
    harness.place(_Pose(4.15, 2, math.radians(8)))
    assert harness.run_step(compiled, 2)
    assert not _connected_for_testing(compiled[1][2])

    # after a drive command no route precedes the join, so the default applies.
    assert harness.run_step(compiled, 1, 1.0)
    assert math.isnan(run.join_translation_tolerance_m)
    harness.place(_Pose(4.15, 2, 0))
    assert harness.run_step(compiled, 2)
    assert _connected_for_testing(compiled[1][2])


def test_a_translation_miss_drives_to_the_start_before_the_route_runs(harness):
    entry = _Pose(6, 5, math.pi / 2)
    first = _route(_Pose(2, 2, 0), _Pose(4, 2, 0)).reset_odometry(True)
    second = _route(entry, _Pose(6, 8, math.pi / 2))
    compiled = harness.run_steps(Setlist.named("translation gap").drive(first).drive(second))
    assert _connected_for_testing(compiled[2][1])
    _assert_arrives_at_start_before_first_target(harness, 1, entry, _Point(6, 8))


def test_a_heading_only_miss_turns_in_place(harness):
    entry = _Pose(4, 2, math.pi / 2)
    first = _route(_Pose(2, 2, 0), _Pose(4, 2, 0)).reset_odometry(True)
    second = _route(entry, _Pose(4, 5, math.pi / 2))
    compiled = harness.run_steps(Setlist.named("heading gap").drive(first).drive(second))
    assert _connected_for_testing(compiled[2][1])
    drift = max(distance(tick.pose, 4, 2) for tick in harness.ticks if tick.connecting)
    assert drift < 0.1, f"the connecting drive translated {drift} m while turning"
    _assert_arrives_at_start_before_first_target(harness, 1, entry, _Point(4, 5))


def test_a_reactive_aim_with_a_baked_keyframe_ends_on_a_static_heading(harness):
    # the keyframe fixes the heading the leg is judged against, so the next
    # join compares it.
    route = (Composer.start_at(_Pose(2, 2, 0)).reset_odometry(True).to(_Point(4, 2))
             .aim_target(_Point(10, 10)).rotation_target(0.5, 0.3))
    second = _route(_Pose(4, 2, 0.3), _Pose(6, 2, 0.3))
    compiled = Setlist.named("keyframed").drive(route).drive(second)._compiled_steps_for_testing()
    run = compiled[0]
    run.mark_start(harness.t)
    assert harness.run_step(compiled, 0)
    assert run.compare_heading


def _route_heading_gap(harness, step: int) -> float:
    """the largest gap between the robot's heading and the heading its route
    commands."""
    return max(abs(math.remainder(tick.reference.rotation().radians() - tick.pose.rotation().radians(), 2 * math.pi))
               for tick in harness.ticks
               if tick.step == step and not tick.connecting and tick.reference is not None)


def test_a_route_that_ends_with_no_heading_required_still_joins_the_next_start_heading(harness):
    free = Composer.start_at(_Pose(2, 2, 0)).reset_odometry(True).to(_Point(4, 2))
    second = _route(_Pose(4, 2, math.pi / 2), _Pose(6, 2, math.pi / 2))
    compiled = Setlist.named("free end").drive(free).drive(second)._compiled_steps_for_testing()
    run = compiled[0]
    run.mark_start(harness.t)
    assert harness.run_step(compiled, 0)
    assert run.compare_heading
    harness.ticks.clear()
    assert harness.run_step(compiled, 1)
    assert _connected_for_testing(compiled[1][1]), (
        "the robot faces 0 and the next route starts facing +y")
    gap = _route_heading_gap(harness, 1)
    assert gap < 0.1, f"the route commanded a heading {gap} rad from the robot's"


def test_a_route_that_starts_with_no_heading_required_drives_from_the_robots_heading(harness):
    first = _route(_Pose(2, 2, 0), _Pose(4, 2, 0)).reset_odometry(True)
    free = Composer.start_at(_Pose(4, 2, math.pi / 2)).to(_Point(6, 2))
    compiled = Setlist.named("free start").drive(first).drive(free)._compiled_steps_for_testing()
    run = compiled[0]
    run.mark_start(harness.t)
    assert harness.run_step(compiled, 0)
    harness.place(_Pose(4, 2, 0.7))
    harness.ticks.clear()
    assert harness.run_step(compiled, 1)
    assert not _connected_for_testing(compiled[1][1]), (
        "a route that starts with no heading required is joined by position")
    gap = _route_heading_gap(harness, 1)
    assert gap < 1e-6, f"the route commanded a heading {gap} rad from the robot's"


def test_the_drive_to_a_start_that_names_no_heading_arrives_on_its_authored_heading(harness):
    first = _route(_Pose(2, 2, 0), _Pose(4, 2, 0)).reset_odometry(True)
    free = Composer.start_at(_Pose(4, 4, math.pi / 2)).to(_Point(6, 4))
    compiled = Setlist.named("free start far").drive(first).drive(free)._compiled_steps_for_testing()
    run = compiled[0]
    run.mark_start(harness.t)
    assert harness.run_step(compiled, 0)
    harness.place(_Pose(4, 2, 0.7))
    harness.ticks.clear()
    assert harness.run_step(compiled, 1)
    assert _connected_for_testing(compiled[1][1])
    # a holonomic connecting drive ends on the route's authored start pose, heading included
    arrived = [tick.pose.rotation().radians() for tick in harness.ticks if tick.connecting][-1]
    assert arrived == pytest.approx(math.pi / 2, abs=math.radians(3))
    gap = _route_heading_gap(harness, 1)
    assert gap < 1e-6, f"the route commanded a heading {gap} rad from the robot's"


def test_the_heading_is_not_compared_after_a_route_that_ends_on_a_dynamic_heading(harness):
    second = _route(_Pose(4, 2, 0), _Pose(6, 2, 0))
    compiled = Setlist.named("aimed").drive(_aimed()).drive(second)._compiled_steps_for_testing()
    run = compiled[0]
    run.mark_start(harness.t)
    assert harness.run_step(compiled, 0)
    assert not run.compare_heading
    harness.place(_Pose(4, 2, 0.7))
    assert harness.run_step(compiled, 1)
    assert not _connected_for_testing(compiled[1][1]), (
        "a dynamic exit heading is compared by translation only")


def test_the_heading_is_not_compared_after_holding_legs_that_follow_a_reactive_aim(harness):
    """the core starts a holding leg after a leg a reactive aim alone steers at
    the heading the aim left, so the route's exit heading is the match's and
    the next route is joined by translation only."""
    aimed = (Composer.start_at(_Pose(2, 2, 0)).reset_odometry(True)
             .to(_Point(4, 2)).aim_target(_Point(10, 10))
             .to(_Point(4, 3)))
    second = _route(_Pose(4, 3, 0), _Pose(6, 3, 0))
    compiled = Setlist.named("aimed then held").drive(aimed).drive(second)._compiled_steps_for_testing()
    run = compiled[0]
    run.mark_start(harness.t)
    assert harness.run_step(compiled, 0)
    assert not run.compare_heading
    harness.place(_Pose(4, 3, 0.7))
    assert harness.run_step(compiled, 1)
    assert not _connected_for_testing(compiled[1][1]), (
        "the held legs keep the aim's heading, so only translation is compared")


def test_a_drive_command_between_routes_is_judged_by_where_it_left_the_robot(harness):
    first = _route(_Pose(2, 2, 0), _Pose(4, 2, 0)).reset_odometry(True)
    second = _route(_Pose(4, 2, 0), _Pose(6, 2, 0))
    nudge = _Counting(harness.drive)
    compiled = (Setlist.named("drive between").drive(first).then(nudge).drive(second)
                ._compiled_steps_for_testing())
    assert len(compiled[1]) == 3
    compiled[0].mark_start(harness.t)
    assert harness.run_step(compiled, 0)

    # a drive command that leaves the robot on the start needs no connecting drive.
    assert harness.run_step(compiled, 1, 1.0)
    assert nudge.initializes == 1
    harness.place(_Pose(4, 2, 0))
    assert harness.run_step(compiled, 2)
    assert not _connected_for_testing(compiled[1][2])

    # one that leaves it a meter away does.
    harness.ticks.clear()
    assert harness.run_step(compiled, 1, 1.0)
    harness.place(_Pose(4, 3, 0))
    assert harness.run_step(compiled, 2)
    assert _connected_for_testing(compiled[1][2])
    _assert_arrives_at_start_before_first_target(harness, 2, _Pose(4, 2, 0), _Point(6, 2))


def test_a_drive_command_makes_the_heading_count_again(harness):
    second = _route(_Pose(4, 2, 0), _Pose(6, 2, 0))
    compiled = (Setlist.named("aimed then drive").drive(_aimed())
                .then(_Counting(harness.drive)).drive(second)._compiled_steps_for_testing())
    run = compiled[0]
    run.mark_start(harness.t)
    assert harness.run_step(compiled, 0)
    assert not run.compare_heading
    assert harness.run_step(compiled, 1, 1.0)
    assert run.compare_heading
    harness.place(_Pose(4, 2, 0.7))
    assert harness.run_step(compiled, 2)
    assert _connected_for_testing(compiled[1][2])


def test_a_route_that_ended_early_is_followed_by_a_drive_to_the_next_start(harness):
    early = Composer.start_at(_Pose(2, 2, 0)).reset_odometry(True)
    early.to(_Point(8, 2)).end_when(lambda: harness.pose().x > 4.0)
    second = _route(_Pose(8, 2, 0), _Pose(8, 5, 0))
    compiled = harness.run_steps(Setlist.named("ended early").drive(early).drive(second))
    assert harness.last_pose(0).x < 7.0, "the first route ended short of its target"
    assert _connected_for_testing(compiled[2][1])
    _assert_arrives_at_start_before_first_target(harness, 1, _Pose(8, 2, 0), _Point(8, 5))


def test_a_route_interrupted_part_way_is_followed_by_a_drive_to_the_next_start(harness):
    # what a race or a deadline does to a route: end it wherever it is.
    first = _route(_Pose(2, 2, 0), _Pose(8, 2, 0)).reset_odometry(True)
    second = _route(_Pose(8, 2, 0), _Pose(8, 5, 0))
    compiled = Setlist.named("raced").drive(first).drive(second)._compiled_steps_for_testing()
    compiled[0].mark_start(harness.t)
    assert not harness.run_step(compiled, 0, 1.0), "a second of an eight-meter route does not finish it"
    assert harness.pose().x < 7.0
    assert harness.run_step(compiled, 1)
    assert _connected_for_testing(compiled[1][1])
    _assert_arrives_at_start_before_first_target(harness, 1, _Pose(8, 2, 0), _Point(8, 5))


def test_an_interrupted_connecting_drive_ends_without_starting_its_route(harness):
    first = _route(_Pose(2, 2, 0), _Pose(4, 2, 0)).reset_odometry(True)
    second = _route(_Pose(12, 2, 0), _Pose(14, 2, 0))
    compiled = (Setlist.named("interrupted connector").drive(first).drive(second)
                ._compiled_steps_for_testing())
    compiled[0].mark_start(harness.t)
    assert harness.run_step(compiled, 0)
    step = compiled[1][1]
    assert not harness.run_step(compiled, 1, 0.5)
    assert _connected_for_testing(step)
    assert _route_for_testing(step)._auto is None, "the route never started"
    assert compiled[0].compare_heading, "a connecting drive ends on a fixed heading"


def test_nested_setlists_decide_their_joins_on_the_robot(harness):
    first = _route(_Pose(2, 2, 0), _Pose(4, 2, 0)).reset_odometry(True)
    second = _route(_Pose(6, 2, 0), _Pose(8, 2, 0))
    third = _route(_Pose(8, 2, 0), _Pose(8, 4, 0))
    nested = Setlist.named("nested").drive(second).drive(third)
    outer = Setlist.named("outer").drive(first).then(nested)
    assert outer._shape_for_testing() == "sequence(route, sequence(route, route))"

    compiled = harness.run_steps(outer)
    assert len(compiled[2]) == 3
    assert _connected_for_testing(compiled[2][1]), (
        "the nested Setlist's first route is not the auto's first")
    _assert_arrives_at_start_before_first_target(harness, 1, _Pose(6, 2, 0), _Point(8, 2))
    assert len(harness.resets) == 1

    # run on its own, the nested Setlist's first route is the auto's first.
    assert nested._composer_reset_policies_for_testing() == ["authored", "force_no_reset"]


def test_a_tank_translation_gap_connects_without_strafing(harness, monkeypatch):
    _configure_as_tank(monkeypatch)
    entry = _Pose(6, 5, math.pi / 2)
    first = _route(_Pose(2, 2, 0), _Pose(4, 2, 0)).reset_odometry(True)
    second = _route(entry, _Pose(6, 8, math.pi / 2))
    compiled = harness.run_steps(Setlist.named("tank translation gap").drive(first).drive(second))
    assert _connected_for_testing(compiled[2][1])
    _assert_never_strafes(harness)
    # a tank's heading follows its path, so the handoff is checked on translation.
    _assert_arrives_at_start_before_first_target(harness, 1, entry, _Point(6, 8),
                                                 check_heading=False)


def test_a_tank_never_strafes_and_leaves_a_heading_only_gap_to_its_route(harness, monkeypatch):
    _configure_as_tank(monkeypatch)
    first = _route(_Pose(2, 2, 0), _Pose(4, 2, 0)).reset_odometry(True)
    second = _route(_Pose(4, 2, math.pi / 2), _Pose(4, 5, math.pi / 2))
    compiled = harness.run_steps(Setlist.named("tank heading gap").drive(first).drive(second))
    # a tank's connecting drive ends on arriving in position, so it cannot turn
    # the robot in place; the heading is not compared and the route turns onto
    # its own path.
    assert not _connected_for_testing(compiled[2][1])
    _assert_reached(harness, 4, 5)
    _assert_never_strafes(harness)


def test_a_connecting_drive_with_no_plannable_route_is_skipped_and_fails_the_run(
        harness, capsys):
    from tempo import Region

    # the later route's own avoid region covers its start, so the drive there
    # cannot plan and is skipped; the run fails without driving its route.
    first = _route(_Pose(2.0, 2.0, 0.0), _Pose(4.0, 2.0, 0.0)).reset_odometry(True)
    second = (_route(_Pose(8.0, 2.0, 0.0), _Pose(10.0, 2.0, 0.0))
              .avoid(Region.rectangle(7.5, 1.5, 8.5, 2.5)))
    compiled = harness.run_steps(Setlist.named("unplannable gap").drive(first).drive(second))
    connector = _last_connector_for_testing(compiled[2][1])
    assert connector is not None, "the connecting drive never ran"
    assert connector._auto.skipped_segment_indices() == [0], (
        "the connecting drive's one leg was not skipped")
    console = capsys.readouterr().err
    assert ("[Tempo] the drive to the next route's start (target 8.0, 2.0)"
            " has no plannable route; skipped") in console
    assert _route_for_testing(compiled[2][1])._auto is None, "the route drove after the skip"


def test_a_connecting_drive_held_short_of_its_heading_stalls_and_fails_the_run(harness):
    # an obstruction keeps the robot from turning past 30 deg, so the turn in
    # place to the second route's 90 deg start stops 60 deg short
    cap = math.radians(30)
    step = harness.advance

    def blocked():
        speeds = harness._speeds
        if harness._pose.heading_rad >= cap and speeds.omega > 0.0:
            harness._speeds = ChassisSpeeds(speeds.vx, speeds.vy, 0.0)
        step()
        if harness._pose.heading_rad > cap:
            harness.place(_Pose(harness._pose.x_m, harness._pose.y_m, cap))

    harness.advance = blocked
    first = _route(_Pose(2.0, 2.0, 0.0), _Pose(4.0, 2.0, 0.0)).reset_odometry(True)
    second = _route(_Pose(4.0, 2.0, math.pi / 2), _Pose(4.0, 5.0, math.pi / 2))
    compiled = harness.run_steps(Setlist.named("blocked turn").drive(first).drive(second))
    connector = _last_connector_for_testing(compiled[2][1])
    assert connector is not None, "the connecting drive never ran"
    assert connector._auto.missed_segment_indices() == [0]
    connecting = [tick.t for tick in harness.ticks if tick.connecting]
    assert 2.0 <= connecting[-1] - connecting[0] < 4.0, connecting[-1] - connecting[0]
    assert _route_for_testing(compiled[2][1])._auto is None, "the route drove after the stall"


def test_a_route_steps_its_first_command_from_the_measured_speeds_the_drivetrain_reports(harness):
    from ._robotpy import ChassisSpeeds

    harness.report_speeds(lambda: ChassisSpeeds(1.5, 0.0, 0.0))
    moving = (Composer.start_at(_Pose(2, 2, 0)).reset_odometry(True)
              .limits(2.0, 6.0, 8.0).to(_Pose(8, 2, 0)))
    compiled = Setlist.named("measured").drive(moving)._compiled_steps_for_testing()
    compiled[0].mark_start(harness.t)
    assert harness.run_step(compiled, 0)
    first = next(speeds for _, by, speeds in harness.writes if by == "route")
    # the first command steps from 1.5 m/s within the leg's 8 m/s^2, one loop's worth
    assert first.vx == pytest.approx(1.5, abs=0.16), first
    assert first.vy == pytest.approx(0.0, abs=0.16), first


def test_a_connecting_drive_runs_at_the_robots_own_limits(harness):
    first = _route(_Pose(2, 2, 0), _Pose(4, 2, 0)).reset_odometry(True)
    limited = Composer.start_at(_Pose(8, 2, 0)).limits(1.5, 2.0, 3.0).to(_Pose(10, 2, 0))
    half = Composer.start_at(_Pose(12, 2, 0)).speed(Speed.HALF).to(_Pose(14, 2, 0))
    gaps = Setlist.named("limited gaps").drive(first).drive(limited).drive(half)
    compiled = gaps._compiled_steps_for_testing()
    run, steps, _ = compiled
    run.mark_start(harness.t)
    assert harness.run_step(compiled, 0, 20.0)
    full = Speed.FULL.constraints()
    for step in (1, 2):
        route = steps[step]
        assert harness.run(route, step, 30.0, direct=False)
        connector = _last_connector_for_testing(route)
        assert connector is not None, "the connecting drive never ran"
        # the next route's first leg keeps its own limits; the drive to its
        # start is not slowed to them
        limits = connector._auto._segments[0].constraints
        assert (limits.max_velocity_mps, limits.max_acceleration_mps2,
                limits.max_centripetal_mps2) == (
            full.max_velocity_mps, full.max_acceleration_mps2,
            full.max_centripetal_mps2), step


def test_a_connecting_drive_turns_on_a_planned_profile_from_the_robots_heading(harness):
    limit = Tempo.config().max_angular_acceleration_radps2
    assert not (math.isfinite(limit) and limit > 0.0), "the test robot has no angular limit"
    entry = _Pose(4, 2, math.pi / 2)
    first = _route(_Pose(2, 2, 0), _Pose(4, 2, 0)).reset_odometry(True)
    second = _route(entry, _Pose(4, 5, math.pi / 2))
    harness.run_steps(Setlist.named("planned turn").drive(first).drive(second))
    references = [tick.reference for tick in harness.ticks
                  if tick.connecting and tick.reference is not None]
    assert len(references) > 2, "the connecting drive tracked no reference"
    # the reference begins at the robot's heading and sweeps through
    # intermediate headings to the start heading: a planned turn, not a step
    # that feedback alone would have to close.
    assert references[0].rotation().radians() == pytest.approx(0.0, abs=math.radians(2))
    previous = references[0].rotation().radians()
    intermediate = False
    for reference in references:
        assert reference.rotation().radians() >= previous - 1e-9, (
            f"reference heading reversed at {reference.rotation().radians()}")
        intermediate |= math.radians(5) < reference.rotation().radians() < math.radians(85)
        previous = reference.rotation().radians()
    assert intermediate, "reference heading stepped straight to the start heading"
    assert previous == pytest.approx(math.pi / 2, abs=math.radians(3))
    _assert_arrives_at_start_before_first_target(harness, 1, entry, _Point(4, 5))


def test_a_connecting_drive_plans_around_the_next_routes_avoid_region(harness):
    from tempo import Region

    entry = _Pose(8, 2, 0)
    first = _route(_Pose(2, 2, 0), _Pose(4, 2, 0)).reset_odometry(True)
    second = _route(entry, _Pose(10, 2, 0)).avoid(Region.rectangle(5.5, 1.0, 6.5, 3.0))
    compiled = harness.run_steps(Setlist.named("avoid gap").drive(first).drive(second))
    assert _connected_for_testing(compiled[2][1])
    for tick in harness.ticks:
        at = tick.pose
        assert not (tick.connecting and 5.5 < at.x < 6.5 and 1.0 < at.y < 3.0), (
            f"the connecting drive entered the avoid region at {at}")
    _assert_arrives_at_start_before_first_target(harness, 1, entry, _Point(10, 2))


def test_a_connecting_drive_ended_early_closes_the_route_runtime_built_for_it(harness):
    first = _route(_Pose(2, 2, 0), _Pose(4, 2, 0)).reset_odometry(True)
    second = _route(_Pose(12, 2, 0), _Pose(14, 2, 0))
    compiled = (Setlist.named("connector ended").drive(first).drive(second)
                ._compiled_steps_for_testing())
    compiled[0].mark_start(harness.t)
    assert harness.run_step(compiled, 0)
    step = compiled[1][1]
    built = []

    def capture():
        if not built:
            built.append(_route_for_testing(step)._warmed_auto)

    assert not harness.run(step, 1, 0.5, capture, direct=False)
    assert built and built[0] is not None, "no route runtime was built ahead of the route"
    assert built[0]._closed, "the runtime built for the route was left open"
    assert _route_for_testing(step)._warmed_auto is None


def test_a_root_ended_early_closes_the_runtimes_warmed_for_routes_that_never_ran(harness):
    first = _route(_Pose(2, 2, 0), _Pose(4, 2, 0)).reset_odometry(True)
    second = _route(_Pose(12, 2, 0), _Pose(14, 2, 0))
    root = Setlist.named("root ended").drive(first).drive(second).command()
    root.initialize()
    later = _root_routes_for_testing(root)[1]
    later._upcoming_start()
    warmed = later._warmed_auto
    assert warmed is not None
    root.end(True)
    assert warmed._closed, "the runtime warmed for the later route was left open"
    assert later._warmed_auto is None


def test_a_connecting_drive_that_cannot_be_built_is_reported_and_fails_the_run(harness, capsys):
    first = _route(_Pose(2, 2, 0), _Pose(4, 2, 0)).reset_odometry(True)
    second = _route(_Pose(6, 2, 0), _Pose(8, 2, 0))
    compiled = Setlist.named("off the field").drive(first).drive(second)._compiled_steps_for_testing()
    compiled[0].mark_start(harness.t)
    assert harness.run_step(compiled, 0)
    capsys.readouterr()
    # odometry that reads the robot far off the field cannot start a route.
    harness.place(_Pose(-5, 2, 0))
    step = compiled[1][1]
    step.initialize()
    try:
        assert not _connected_for_testing(step)
        assert _route_for_testing(step)._auto is None, "the route drove"
        assert step.isFinished(), "the run ended as its drive to the start failed"
    finally:
        step.end(False)
    console = capsys.readouterr().err
    assert "[Tempo] the drive to the next route's start could not be built" in console
    assert "; the run fails" in console


def test_a_pose_with_no_heading_makes_no_connecting_drive(harness, capsys):
    """odometry with a heading that is not a number, inside the field and away
    from the next start, reads as at the start: no drive to it is made. A
    drive made from such a pose is refused with the core's connector text."""
    first = _route(_Pose(2, 2, 0), _Pose(4, 2, 0)).reset_odometry(True)
    second = _route(_Pose(6, 2, 0), _Pose(8, 2, 0))
    compiled = Setlist.named("no heading").drive(first).drive(second)._compiled_steps_for_testing()
    compiled[0].mark_start(harness.t)
    assert harness.run_step(compiled, 0)
    capsys.readouterr()
    harness.place(_Pose(5, 2, math.nan))
    step = compiled[1][1]
    step.initialize()
    try:
        assert not _connected_for_testing(step)
    finally:
        step.end(True)
    assert "could not be built" not in capsys.readouterr().err
    with pytest.raises(RuntimeError) as refused:
        Composer._connector_occurrence(second._freeze(), _Pose(5, 2, math.nan))
    assert str(refused.value) == "connector poses must contain three finite numbers"


def test_a_route_config_the_core_refuses_names_its_reading_for_a_route_and_a_drive(
        harness, monkeypatch):
    """a replan threshold that is not a number: an authored route reports the
    core refusing the config's JSON, and a drive to a route's start names the
    setting the core could not read."""
    import dataclasses
    from tempo.types import TempoException
    next_route = _route(_Pose(6, 2, 0), _Pose(8, 2, 0))
    definition = next_route._freeze()
    config = Tempo.config()
    broken = dataclasses.replace(config, replan_settings=dataclasses.replace(
        config.replan_settings, tracking_error_threshold_m=math.nan))
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: broken))
    monkeypatch.setattr(Tempo, "_active_config", broken)
    authored = Composer._new_runtime(definition)
    with pytest.raises(TempoException) as route:
        authored._ensure_native()
    assert str(route.value).startswith(
        "the Tempo core rejected this route: route config json: expected value at line 1 column ")
    _, factory = Composer._connector_occurrence(definition, _Pose(4, 2, 0))
    drive = factory()
    with pytest.raises(TempoException) as connector:
        drive._ensure_native()
    assert str(connector.value) == (
        "the Tempo core rejected this route: replan.trackingErrorThresholdM: expected a"
        " number. This is a Tempo bug, please report the route and the log")


def test_a_drive_carrying_whole_run_commands_refuses_a_missing_track_width_as_it_is_made(
        harness, monkeypatch):
    """a differential robot with no track width, under route settings the core
    also refuses: a drive to a route's start that carries the run's commands
    refuses the missing width as it is made, so the Setlist reports it and
    runs the route from where the robot is."""
    import dataclasses
    from tempo._run_merge import RunEffects
    definition = _route(_Pose(6, 2, 0), _Pose(8, 2, 0))._freeze()
    config = Tempo.config()
    broken = dataclasses.replace(
        config, drivetrain_type="differential", track_width_m=0.0,
        replan_settings=dataclasses.replace(config.replan_settings,
                                            tracking_error_threshold_m=math.nan))
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: broken))
    monkeypatch.setattr(Tempo, "_active_config", broken)
    with pytest.raises(ValueError) as refused:
        Composer._connector_occurrence(definition, _Pose(4, 2, 0),
                                       RunEffects(during=(commands2.InstantCommand(),)))
    assert str(refused.value) == (
        "Control.standard() needs a differential drivetrain configured with"
        " TempoConfig.with_tank(...), or an explicit track width")


def test_a_red_route_after_a_blue_one_connects_in_its_own_frame(harness):
    from tempo._mirroring import Mirroring

    # red-authored (15, 16, pi) mirrors to (5, 4, 0) for a blue robot, 2 m past
    # the blue route's exit.
    authored_entry = _Pose(15, 16, math.pi)
    first = _route(_Pose(1, 2, 0), _Pose(3, 2, 0)).reset_odometry(True)
    second = _route(authored_entry, _Pose(13, 16, math.pi)).origin_alliance(Alliance.RED)
    compiled = harness.run_steps(Setlist.named("mixed gap").drive(first).drive(second))
    assert _connected_for_testing(compiled[2][1])
    pack = Tempo.pack()
    mirrored = Mirroring.flip_pose(authored_entry, pack._center(), pack.symmetry_code())
    _assert_arrives_at_start_before_first_target(harness, 1, mirrored, _Point(7, 4))


def test_a_mirror_symmetry_pack_mirrors_the_live_pose_into_the_routes_frame(
        harness, monkeypatch):
    from tempo import GamePack
    from tempo._mirroring import Mirroring

    with GamePack.from_toml(_MIRROR_PACK_TOML) as pack:
        monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: pack))
        monkeypatch.setattr(Tempo, "_active_pack", pack)
        # red-authored (13, 4, pi - 0.4) mirrors across x = 8 to (3, 4, 0.4)
        # for a blue robot.
        authored_entry = _Pose(13, 4, math.pi - 0.4)
        first = _route(_Pose(1, 2, 0), _Pose(3, 2, 0.4)).reset_odometry(True)
        second = (_route(authored_entry, _Pose(12, 5, math.pi - 0.4))
                  .origin_alliance(Alliance.RED))
        compiled = harness.run_steps(Setlist.named("mirror gap").drive(first).drive(second))
        assert _connected_for_testing(compiled[2][1])
        start = Mirroring.flip_pose(authored_entry, pack._center(), pack.symmetry_code())
        assert start.x == pytest.approx(3.0, abs=1e-9)
        assert start.rotation().radians() == pytest.approx(0.4, abs=1e-9)
        _assert_arrives_at_start_before_first_target(harness, 1, start, _Point(4, 5))


def test_a_mixed_alliance_heading_mismatch_turns_before_the_route(harness):
    from tempo._mirroring import Mirroring

    # red-authored (15, 18, pi - 0.3) mirrors to (5, 2, -0.3) for a blue robot:
    # the blue route ends right there, facing 0.
    authored_entry = _Pose(15, 18, math.pi - 0.3)
    first = _route(_Pose(3, 2, 0), _Pose(5, 2, 0)).reset_odometry(True)
    second = (_route(authored_entry, _Pose(15, 15, math.pi - 0.3))
              .origin_alliance(Alliance.RED))
    compiled = harness.run_steps(Setlist.named("mixed heading").drive(first).drive(second))
    assert _connected_for_testing(compiled[2][1])
    pack = Tempo.pack()
    start = Mirroring.flip_pose(authored_entry, pack._center(), pack.symmetry_code())
    drift = max(distance(tick.pose, start.x, start.y)
                for tick in harness.ticks if tick.connecting)
    assert drift < 0.1, f"the connecting drive translated {drift} m while turning"
    _assert_arrives_at_start_before_first_target(harness, 1, start, _Point(5, 5))


def test_mixed_alliances_that_meet_run_without_connecting_drives(harness):
    from tempo._mirroring import Mirroring

    pack = Tempo.pack()
    center, symmetry = pack._center(), pack.symmetry_code()
    entry = _Pose(3, 2, 0.4)
    first = _route(_Pose(1, 1, 0), entry).reset_odometry(True)
    second = (_route(Mirroring.flip_pose(entry, center, symmetry),
                     Mirroring.flip_pose(_Pose(4, 3, -0.2), center, symmetry))
              .origin_alliance(Alliance.RED))
    compiled = Setlist.named("mixed").drive(first).drive(second)._compiled_steps_for_testing()
    compiled[0].mark_start(harness.t)
    assert harness.run_step(compiled, 0)
    harness.place(entry)
    assert harness.run_step(compiled, 1)
    assert not _connected_for_testing(compiled[1][1])
    assert second._freeze()["origin_alliance"] == Alliance.RED


@pytest.mark.parametrize("origin", [Alliance.BLUE, Alliance.RED])
def test_mixed_runtime_factories_use_first_origin_only_when_live_alliance_is_unknown(
        harness, monkeypatch, origin):
    from tempo._mirroring import Mirroring

    opposite = Alliance.RED if origin == Alliance.BLUE else Alliance.BLUE
    source = [Alliance.NEUTRAL]
    monkeypatch.setattr(Tempo, "_alliance_source", lambda: source[0])
    pack = Tempo.pack()
    first = (Composer.start_at(_Pose(1, 2, 0)).origin_alliance(origin).reset_odometry(True)
             .to(_Pose(3, 2, 0)))
    second = (Composer.start_at(_Pose(17, 18, math.pi)).origin_alliance(opposite)
              .reset_odometry(True).to(_Pose(16, 18, math.pi)))
    compiled = Setlist.named("mixed").drive(first).drive(second)._compiled_routes_for_testing()
    assert [item._reset_policy for item in compiled] == ["authored", "force_no_reset"]
    for runtime_alliance in [Alliance.NEUTRAL, Alliance.BLUE, Alliance.RED]:
        source[0] = runtime_alliance
        effective = origin if runtime_alliance == Alliance.NEUTRAL else runtime_alliance
        for index, command in enumerate(compiled):
            runtime = command._runtime_factory()
            try:
                start = runtime._runtime_start_pose()
                expected = _Pose(1 if index == 0 else 3, 2, 0)
                if effective != origin:
                    expected = Mirroring.flip_pose(expected, pack._center(), pack.symmetry_code())
                assert start.x == pytest.approx(expected.x)
                assert start.y == pytest.approx(expected.y)
                assert math.cos(start.rotation().radians()) == pytest.approx(math.cos(expected.rotation().radians()))
            finally:
                runtime.close()

    source[0] = Alliance.NEUTRAL
    standalone = second._new_runtime_for_testing()
    try:
        assert standalone._runtime_start_pose().x == 17
    finally:
        standalone.close()


def test_mirroring_and_non_mirroring_routes_are_incompatible_frames(harness):
    # neutral routes stay fixed while colored routes mirror; which of them meet
    # would differ between runtime alliances.
    shared_first = _route(_Pose(3, 0, 0), _Pose(4, 0, 0))
    shared_second = _route(_Pose(4, 0, 0), _Pose(5, 0, 0))
    Setlist.named("same-frame").drive(shared_first).drive(shared_second)._freeze()

    driver_station = _route(_Pose(6, 0, 0), _Pose(7, 0, 0))
    no_flip = _route(_Pose(7, 0, 0), _Pose(8, 0, 0)).origin_alliance(Alliance.NEUTRAL)
    with pytest.raises(ValueError) as refused:
        Setlist.named("driver-station-vs-none").drive(driver_station).drive(no_flip)._freeze()
    import json
    from pathlib import Path
    shared = json.loads((Path(__file__).resolve().parents[2] / "tests" / "fixtures" / "api"
                         / "setlistMessages.json").read_text())["freeze"]["mixedFrames"]["message"]
    assert str(refused.value) == (shared.replace("{flipping}", "the route from (6.00, 0.00)")
                                  .replace("{fixed}", "the route from (7.00, 0.00)"))
    # the route that never flips is named second wherever it stands in the auto
    with pytest.raises(ValueError) as refused:
        (Setlist.named("none-vs-driver-station")
         .drive(_route(_Pose(7, 0, 0), _Pose(8, 0, 0)).origin_alliance(Alliance.NEUTRAL))
         .drive(_route(_Pose(8, 0, 0), _Pose(9, 0, 0)))._freeze())
    assert str(refused.value) == (shared.replace("{flipping}", "the route from (8.00, 0.00)")
                                  .replace("{fixed}", "the route from (7.00, 0.00)"))


def test_incompatible_frames_are_rejected_across_commands_and_nested_setlists(harness):
    first = _route(_Pose(3, 0, 0), _Pose(4, 0, 0))
    no_flip = _route(_Pose(9, 0, 0), _Pose(10, 0, 0)).origin_alliance(Alliance.NEUTRAL)
    with pytest.raises(ValueError, match="has a neutral origin alliance and never flips"):
        (Setlist.named("opaque then no-flip").drive(first)
         .then(_Counting(harness.drive)).drive(no_flip)._freeze())
    nested_first = _route(_Pose(3, 0, 0), _Pose(4, 0, 0))
    nested_no_flip = _route(_Pose(9, 0, 0), _Pose(10, 0, 0)).origin_alliance(Alliance.NEUTRAL)
    inner = Setlist.named("inner").drive(nested_no_flip)
    with pytest.raises(ValueError, match="has a neutral origin alliance and never flips"):
        Setlist.named("nested no-flip").drive(nested_first).then(inner)._freeze()


def test_late_incompatible_frame_leaves_all_prepared_definitions_authorable(harness):
    first = _route(_Pose(0, 0, 0), _Pose(1, 0, 0))
    second = _route(_Pose(1, 0, 0), _Pose(2, 0, 0))
    mismatch = _route(_Pose(9, 0, 0), _Pose(10, 0, 0)).origin_alliance(Alliance.NEUTRAL)
    nested = Setlist.named("late-route-nested").drive(first).drive(second)
    parent = Setlist.named("late-route-mismatch").then(nested).drive(mismatch)

    with pytest.raises(ValueError, match="has a neutral origin alliance and never flips"):
        parent._freeze()

    assert not first.is_frozen()
    assert not second.is_frozen()
    assert not mismatch.is_frozen()
    first.to(_Point(2, 0))
    second.to(_Point(3, 0))
    mismatch.to(_Point(11, 0))
    nested.wait(0.0)
    parent.wait(0.0)


def test_leading_commands_and_nested_definitions_still_reset_only_the_first_composer(harness):
    first = _route(_Pose(0, 0, 0), _Pose(1, 0, 0))
    second = _route(_Pose(1, 0, 0), _Pose(2, 0, 0))
    nested = Setlist.named("nested").drive(second)
    outer = Setlist.named("outer").then(_Counting()).drive(first).then(nested)
    # the first composer honours the authored reset flag: force_reset here would
    # stomp reset_odometry(False) and overwrite a vision-fused pose. Composers
    # after it do not reset.
    assert _policies(outer) == ["authored", "force_no_reset"]


def test_the_first_route_never_connects_even_after_a_drive_command(harness):
    first = _route(_Pose(5, 5, 0), _Pose(6, 5, 0))
    opaque_first = Setlist.named("opaque first").then(_Counting(harness.drive)).drive(first)
    assert opaque_first._shape_for_testing() == "sequence(command, route)"
    assert _policies(opaque_first) == ["authored"]
    compiled = harness.run_steps(opaque_first)
    assert not _connected_for_testing(compiled[2][0])
    assert _route_for_testing(compiled[2][0])._reset_policy == "authored"


def test_no_composer_never_resets_pose(harness):
    native_only = Setlist.named("native-only").then(_Counting())
    assert _policies(native_only) == []
    assert harness.resets == []
