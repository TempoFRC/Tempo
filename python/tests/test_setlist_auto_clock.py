"""one auto clock: every route in a Setlist counts ``Condition.match_time``
from its start. Mirrors the Java ``SetlistAutoClockTest``."""

import pytest

# the robotpy stack is optional; CI installs pytest only. These tests import it at
# module scope, so collection must skip rather than error when it is absent.
pytest.importorskip("commands2")

import math

import commands2

from tempo import Composer, Condition, Setlist
from tempo._geometry import _Point, _Pose

from ._setlist_harness import DT, harness  # noqa: F401  (fixture)
from ._robotpy import UserCommand  # noqa: E402


class _Moment(UserCommand):
    """records the harness clock the first time it starts."""

    def __init__(self, harness):
        super().__init__()
        self._harness = harness
        self.at = math.nan

    def initialize(self):
        if math.isnan(self.at):
            self.at = self._harness.t

    def isFinished(self):
        return True


def _first():
    return Composer.start_at(_Pose(2, 2, 0)).reset_odometry(True).to(_Point(4, 2))


def _first_route_seconds(harness) -> float:
    """how long the first route takes, measured on its own."""
    compiled = Setlist.named("measure").drive(_first())._compiled_steps_for_testing()
    start = harness.t
    compiled[0].mark_start(start)
    assert harness.run_step(compiled, 0)
    seconds = harness.t - start
    harness.ticks.clear()
    return seconds


def _second(passed, ahead, ahead_s):
    return (Composer.start_at(_Pose(4, 2, 0)).to(_Point(10, 2))
            .run(Condition.match_time(0.5), passed)
            .run(Condition.match_time(ahead_s), ahead))


def _assert_moments_on_the_auto_clock(harness, auto, passed, ahead, first_s):
    auto_start = harness.t
    compiled = harness.run_steps(auto)
    assert compiled[0].start_s == auto_start
    second_start = harness.ticks[harness.route_start(1)].t
    # 0.5 s into the auto had passed before the second route began: it fires on
    # the route's first tick instead of half a second into the route.
    assert not math.isnan(passed.at), "the passed moment never fired"
    assert passed.at - second_start <= DT + 1e-9, (
        f"fired {passed.at - second_start} s into the second route")
    # a second after the first route's length is a second into the auto's second route.
    assert not math.isnan(ahead.at), "the moment ahead never fired"
    elapsed = ahead.at - auto_start
    assert first_s + 1.0 - 1e-9 <= elapsed <= first_s + 1.0 + 3 * DT, (
        f"fired {elapsed} s into the auto; expected {first_s + 1.0}")


def test_match_time_on_a_second_route_counts_from_the_auto_start(harness):
    first_s = _first_route_seconds(harness)
    passed, ahead = _Moment(harness), _Moment(harness)
    auto = Setlist.named("two routes").drive(_first()).drive(_second(passed, ahead, first_s + 1.0))
    _assert_moments_on_the_auto_clock(harness, auto, passed, ahead, first_s)


def test_match_time_inside_a_nested_setlist_counts_from_the_outer_auto_start(harness):
    first_s = _first_route_seconds(harness)
    passed, ahead = _Moment(harness), _Moment(harness)
    nested = Setlist.named("nested").drive(_second(passed, ahead, first_s + 1.0))
    auto = Setlist.named("outer").drive(_first()).then(nested)
    _assert_moments_on_the_auto_clock(harness, auto, passed, ahead, first_s)


def test_a_route_run_on_its_own_counts_from_its_own_start(harness):
    half = _Moment(harness)
    route = (Composer.start_at(_Pose(2, 2, 0)).reset_odometry(True).to(_Point(8, 2))
             .run(Condition.match_time(0.5), half))
    command = Setlist.named("alone").drive(route).command()
    start = harness.t
    assert harness.run(command)
    assert not math.isnan(half.at)
    assert half.at - start == pytest.approx(0.5, abs=DT + 1e-9)


def test_a_scheduled_route_counts_from_its_own_first_loop(harness):
    half = _Moment(harness)
    route = (Composer.start_at(_Pose(2, 2, 0)).reset_odometry(True).to(_Point(8, 2))
             .run(Condition.match_time(0.5), half))
    scheduled = []
    Setlist._set_scheduler_for_testing(scheduled.append)
    route.schedule()
    assert len(scheduled) == 1
    # time passes between scheduling and the scheduler's first run of it.
    harness.t += 3.0
    start = harness.t
    assert harness.run(scheduled[0])
    assert not math.isnan(half.at)
    assert half.at - start == pytest.approx(0.5, abs=DT + 1e-9)


def test_a_moment_that_passed_before_the_route_started_fires_on_its_first_tick(harness):
    late = _Moment(harness)
    route = (Composer.start_at(_Pose(2, 2, 0)).reset_odometry(True).to(_Point(8, 2))
             .run(Condition.match_time(1.0), late))
    compiled = Setlist.named("started early").drive(route)._compiled_steps_for_testing()
    # the auto has already run two seconds of earlier steps.
    compiled[0].mark_start(harness.t - 2.0)
    route_start = harness.t
    assert harness.run_step(compiled, 0)
    assert late.at == pytest.approx(route_start, abs=1e-9), (
        "a moment already passed fires on the first tick")


@pytest.mark.parametrize("lost_from, lost_until", [(0.0, 3.0), (1.0, 5.0)])
def test_a_scheduled_route_counts_match_time_through_a_pose_loss(harness, lost_from, lost_until):
    """the pose getter returns no pose from ``lost_from`` to ``lost_until``
    seconds after the route's first loop: match_time(2) fires 2 s after that
    loop, with the pose missing at the start or lost in the middle."""
    from tempo._geometry import out_pose

    moment = _Moment(harness)
    route = (Composer.start_at(_Pose(2, 2, 0)).reset_odometry(True).to(_Point(8, 2))
             .run(Condition.match_time(2.0), moment))
    start = harness.t
    lost = _Pose(math.nan, math.nan, math.nan)
    Setlist.configure(
        harness.drive,
        lambda: out_pose(
            lost if lost_from <= harness.t - start < lost_until else harness.pose()),
        harness._reset, harness._command)
    scheduled = []
    Setlist._set_scheduler_for_testing(scheduled.append)
    route.schedule()
    assert harness.run(scheduled[0])
    assert not math.isnan(moment.at), "the match_time moment never fired"
    assert moment.at - start == pytest.approx(2.0, abs=DT + 1e-9)
    last_speed = 0.0
    last_turn = 0.0
    for tick in harness.ticks:
        speed = math.hypot(tick.speeds.vx, tick.speeds.vy)
        turn = abs(tick.speeds.omega)
        if lost_from <= tick.t - start < lost_until:
            assert speed <= last_speed + 1e-12 and turn <= last_turn + 1e-12, (
                f"sped up without a pose at {tick.t}")
        last_speed = speed
        last_turn = turn
