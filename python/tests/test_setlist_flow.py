"""a Setlist's routes flow through their joins: a route followed by another
ends moving into it, and the next route starts from that motion on the loop
the first ends, with no loop commanding zero between them. The join stops
where something is authored to happen at rest there. Mirrors the Java
``SetlistFlowTest`` and the C++ ``SetlistFlow`` tests."""

import math

import pytest

# the robotpy stack is optional; CI installs pytest only.
pytest.importorskip("commands2")

from tempo import Arrival, Composer, Setlist
from tempo._geometry import _Pose
from tempo.wpi.setlist import _flow_into  # noqa: F401  (the seam the steps use)

from ._robotpy import UserCommand  # noqa: E402
from ._setlist_harness import harness  # noqa: F401  (fixture)


def _speed(speeds) -> float:
    return math.hypot(speeds.vx, speeds.vy)


def _route(start, end, *, stop=False):
    path = Composer.start_at(start).to(end)
    if stop:
        path = path.arrival(Arrival.STOP)
    return path


def _route_writes(harness):
    """the speeds the routes wrote each loop, in order, as (clock, speed)."""
    return [(t, _speed(speeds)) for t, who, speeds in harness.writes if who == "route"]


def _loops_without_a_route_write(harness):
    """loops between the first and the last route write in which no route
    wrote the drivetrain."""
    times = sorted({round(t, 6) for t, who, _ in harness.writes if who == "route"})
    return [b for a, b in zip(times, times[1:]) if b - a > 0.03]


def _slowest_between(writes, after_s, before_s):
    return min(speed for t, speed in writes if after_s <= t <= before_s)


class _Stand(UserCommand):
    """a step that is no drive: it ends on its second loop."""

    def __init__(self):
        super().__init__()
        self.loops = 0

    def initialize(self):
        self.loops = 0

    def execute(self):
        self.loops += 1

    def isFinished(self):
        return self.loops >= 2


def test_a_route_ending_on_the_next_routes_start_flows_through_the_join(harness):
    first = _route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True)
    second = _route(_Pose(5, 2, 0), _Pose(8, 2.8, 0))
    assert harness.run(Setlist.named("flowing").drive(first).drive(second).command(),
                       max_s=20.0)
    writes = _route_writes(harness)
    assert not _loops_without_a_route_write(harness), "a loop went without a command"
    # the robot passes x = 5 at speed and never stops between the routes
    crossing = [t for (t, _), tick in zip(writes, harness.ticks)
                if abs(tick.pose.x - 5.0) < 0.15]
    assert crossing, "the robot never reached the join"
    around = _slowest_between(writes, crossing[0] - 0.2, crossing[-1] + 0.2)
    assert around > 0.5, f"the robot slowed to {around} m/s at the join"
    assert writes[-1][1] == 0.0, "the auto's last route ends at rest"


def test_one_command_reaches_the_drivetrain_on_each_loop_of_the_join(harness):
    first = _route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True)
    second = _route(_Pose(5, 2, 0), _Pose(8, 2.8, 0))
    assert harness.run(Setlist.named("one writer").drive(first).drive(second).command(),
                       max_s=20.0)
    per_loop = {}
    for t, who, _ in harness.writes:
        if who == "route":
            per_loop[round(t, 6)] = per_loop.get(round(t, 6), 0) + 1
    # the route that ends hands its loop to the next, which sends that loop's
    # command; only the auto's last loop writes twice, its command and then
    # its stop
    last = max(per_loop)
    assert all(count == 1 for t, count in per_loop.items() if t != last), per_loop


def test_a_drive_to_the_next_start_flows_in_and_out(harness, monkeypatch):
    from tempo.wpi.setlist import _RouteStep
    built = []
    build = _RouteStep._build_connector
    monkeypatch.setattr(_RouteStep, "_build_connector",
                        lambda step, origin, start, ahead: built.append(origin)
                        or build(step, origin, start, ahead))
    first = _route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True)
    # the next route starts 0.8 m on: a drive to its start comes between
    second = _route(_Pose(5.8, 2, 0), _Pose(9, 2.8, 0))
    assert harness.run(Setlist.named("connected").drive(first).drive(second).command(),
                       max_s=20.0)
    assert built, "no drive to the start ran"
    # it was built ahead, from where the first route planned to hand over
    assert (built[0].x_m, built[0].y_m) == pytest.approx((5.0, 2.0))
    assert not _loops_without_a_route_write(harness)
    writes = _route_writes(harness)
    moving = [(t, speed) for (t, speed), tick in zip(writes, harness.ticks)
              if 4.7 < tick.pose.x < 6.1]
    assert moving and min(speed for _, speed in moving) > 0.5, moving


def test_a_route_authored_to_stop_at_its_end_still_stops(harness):
    first = _route(_Pose(2, 2, 0), _Pose(5, 2, 0), stop=True).reset_odometry(True)
    second = _route(_Pose(5, 2, 0), _Pose(8, 2.8, 0))
    assert harness.run(Setlist.named("stopped").drive(first).drive(second).command(),
                       max_s=20.0)
    writes = _route_writes(harness)
    near = [(t, speed) for (t, speed), tick in zip(writes, harness.ticks)
            if abs(tick.pose.x - 5.0) < 0.1]
    assert near and min(speed for _, speed in near) < 0.05, near


def test_a_step_between_two_routes_stops_the_robot_for_it(harness):
    first = _route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True)
    second = _route(_Pose(5, 2, 0), _Pose(8, 2.8, 0))
    auto = Setlist.named("stand").drive(first).then(_Stand()).drive(second)
    assert harness.run(auto.command(), max_s=20.0)
    zero = [t for t, speed in _route_writes(harness) if speed == 0.0]
    assert len(zero) >= 2, "the first route stops before the step, and the last at the end"


def test_the_next_route_plans_its_first_leg_before_the_join(harness):
    first = _route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True)
    second = _route(_Pose(5, 2, 0), _Pose(8, 2.8, 0))
    auto = Setlist.named("ahead").drive(first).drive(second)
    run, steps, routes = auto._compiled_top_steps_for_testing()
    asked = []
    original = routes[1]._expect_entry
    routes[1]._expect_entry = lambda state: asked.append(state) or original(state)
    run.mark_start(harness.t)
    assert harness.run(steps[0], 0, 20.0, run.execute, direct=False)
    assert asked, "the next route was never asked to plan ahead"
    # the handoff the first route planned: its end, moving along +x
    x, y, _, vx, vy, _, _, joins = asked[0]
    assert (x, y) == pytest.approx((5.0, 2.0))
    assert vx > 0.5 and abs(vy) < 1e-6
    assert joins == 1.0, "the next route itself follows"


def _connectors_built(monkeypatch):
    from tempo.wpi.setlist import _RouteStep
    built = []
    build = _RouteStep._build_connector
    monkeypatch.setattr(_RouteStep, "_build_connector",
                        lambda step, origin, start, ahead: built.append(origin)
                        or build(step, origin, start, ahead))
    return built


def test_a_heading_the_next_route_starts_off_from_stops_the_join(harness, monkeypatch):
    built = _connectors_built(monkeypatch)
    first = _route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True)
    second = _route(_Pose(5, 2, 1.0), _Pose(8, 2.8, 1.0))
    assert harness.run(Setlist.named("turned").drive(first).drive(second).command(),
                       max_s=20.0)
    assert built, "a drive to the start turns the robot"
    near = [_speed(tick.speeds) for tick in harness.ticks if abs(tick.pose.x - 5.0) < 0.1]
    assert near and min(near) < 0.05, near
    stopped = next(index for index, tick in enumerate(harness.ticks)
                   if abs(tick.pose.x - 5.0) < 0.1 and _speed(tick.speeds) < 0.05)
    furthest = max(tick.pose.x for tick in harness.ticks[:stopped + 1])
    assert furthest <= 5.05, f"the first route ran on to x = {furthest}"


def test_a_handover_beside_the_next_start_at_speed_flows_with_no_drive_to_it(
        harness, monkeypatch):
    built = _connectors_built(monkeypatch)
    first = _route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True)
    # 8 cm across the travel
    second = _route(_Pose(5, 2.08, 0), _Pose(8, 2.8, 0))
    assert harness.run(Setlist.named("beside").drive(first).drive(second).command(),
                       max_s=20.0)
    assert not built, "no drive to the start"
    assert not _loops_without_a_route_write(harness)
    around = [_speed(tick.speeds) for tick in harness.ticks if 4.85 < tick.pose.x < 5.15]
    assert around and min(around) > 0.5, around


def test_a_route_short_of_a_slower_next_start_enters_it_no_faster_than_its_limit(
        harness, monkeypatch):
    built = _connectors_built(monkeypatch)
    first = _route(_Pose(2, 2, 0), _Pose(4.8, 2, 0)).reset_odometry(True)
    second = Composer.start_at(_Pose(5, 2, 0)).limits(1.0, 6.0, 7.0).to(_Pose(8, 2, 0))
    assert harness.run(Setlist.named("short").drive(first).drive(second).command(),
                       max_s=20.0)
    assert not built, "no drive to the start"
    joining = [_speed(tick.speeds) for tick in harness.ticks if 4.7 < tick.pose.x < 4.85]
    assert joining and min(joining) > 0.5, joining
    after = [_speed(tick.speeds) for tick in harness.ticks if tick.pose.x > 4.85]
    assert after and max(after) <= 1.0 + 1e-6, max(after)


def test_a_routes_finally_do_runs_before_the_next_routes_first_command(harness):
    from tempo._geometry import _Speeds
    first = (_route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True)
             .finally_do(lambda: harness._command(_Speeds(0.0, 0.0, 0.0))))
    second = _route(_Pose(5, 2, 0), _Pose(8, 2.8, 0))
    assert harness.run(Setlist.named("finally").drive(first).drive(second).command(),
                       max_s=20.0)
    at = max(index for index, (_, who, _) in enumerate(harness.writes) if who == "command")
    t, who, speeds = harness.writes[at + 1]
    assert who == "route", "the next route writes after it"
    assert t == pytest.approx(harness.writes[at][0]), "on the same loop"
    assert _speed(speeds) > 0.5, "moving on"


def test_a_drive_the_core_planned_for_runs_wherever_the_robot_reads(harness, monkeypatch):
    built = _connectors_built(monkeypatch)
    first = _route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True)
    second = _route(_Pose(5.4, 2, 0), _Pose(8, 2, 0))
    auto = Setlist.named("planned connector").drive(first).then(_Stand()).drive(second)
    run, steps, _ = auto._compiled_top_steps_for_testing()
    run.mark_start(harness.t)
    assert harness.run(steps[0], 0, 20.0, run.execute, direct=False)
    assert harness.run(steps[1], 1, 20.0, run.execute, direct=False)
    # the route before ended moving into a drive to this start, as the core
    # chose (flowed_out's fifth value 0), and the robot reads itself 2 cm short
    # of the start, inside the handover distance
    run.route_ended(True, 0.05, 0.05235987755982989, (2.0, 0.0, 0.0, 0.25, 0.0))
    harness.place(_Pose(5.38, 2, 0))
    assert harness.run(steps[2], 2, 20.0, run.execute, direct=False)
    assert built, "the drive the core planned the exit for ran"


def test_a_join_held_for_the_next_runtime_keeps_the_robots_motion(harness, monkeypatch):
    import threading
    from tempo import _background
    waits = {"value": False}
    monkeypatch.setattr(_background, "loop_waits", lambda: waits["value"])
    built = _connectors_built(monkeypatch)
    first = _route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True)
    second = _route(_Pose(5, 2, 0), _Pose(8, 2.8, 0))
    run, steps, routes = Setlist.named("held").drive(first).drive(second) \
        ._compiled_top_steps_for_testing()
    following = routes[1]
    release = threading.Event()
    held = {"loops": -1}

    def gate():
        if held["loops"] < 0 and harness._pose.x > 4.8:
            # the next route's runtime is built again while both helpers stay
            # busy until the join has waited two loops for it
            busy = threading.Barrier(3)

            def occupy():
                busy.wait(10)
                release.wait(10)
            _background.submit_urgent(occupy)
            _background.submit(occupy)
            busy.wait(10)
            following._discard_upcoming()
            following._prebuild()
            held["loops"] = 0
        elif held["loops"] >= 0 and following._join_held_since is not None:
            held["loops"] += 1
            if held["loops"] == 2:
                # released, the build lands on the next loop, the loop waiting
                release.set()
                waits["value"] = True

    def every():
        run.execute()
        gate()
    run.mark_start(harness.t)
    try:
        for index, step in enumerate(steps):
            assert harness.run(step, index, 20.0, every, direct=False)
    finally:
        release.set()
    assert held["loops"] >= 2, "the join never waited"
    # the join goes on from the robot's slowed motion: it has passed through the
    # start within the handover distance, so no drive to it is planned from rest
    assert not built, "a drive to the start ran"
    around = [_speed(tick.speeds) for tick in harness.ticks if 4.9 < tick.pose.x < 5.6]
    assert around and min(around) > 0.5, around


def test_a_cancel_after_a_step_that_ends_at_once_reaches_the_step_after_it(harness):
    started = []
    cleaned = []
    first = _route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True)
    brief = _route(_Pose(5, 2, 0), _Pose(8, 2, 0))
    last = _route(_Pose(5, 2, 0), _Pose(8, 2.8, 0)).finally_do(lambda: cleaned.append(1))
    auto = (Setlist.named("three").drive(first)
            .drive(brief).end_when(lambda: True)
            .drive(last).run_before(lambda: started.append(1)))
    root = auto.command()

    class Stop(Exception):
        pass

    def every():
        if started:
            raise Stop()
    with pytest.raises(Stop):
        harness.run(root, 0, 20.0, every)
    # the last step has run its first loop: the auto is cancelled here
    root.end(True)
    assert cleaned == [1], "the cancel ended the last step"


def test_a_finally_do_that_raises_at_a_moving_join_still_stops_the_robot(harness):
    def fail():
        raise RuntimeError("finally failed")
    first = _route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True).finally_do(fail)
    second = _route(_Pose(5, 2, 0), _Pose(8, 2.8, 0))
    run, steps, _ = Setlist.named("raises").drive(first).drive(second) \
        ._compiled_top_steps_for_testing()
    run.mark_start(harness.t)
    with pytest.raises(RuntimeError):
        harness.run(steps[0], 0, 20.0, run.execute, direct=False)
    assert _speed(harness._speeds) == 0.0, "the chassis was told to stop"


def _slowest_near(harness, x):
    """the slowest the routes commanded while the robot stood within 0.15 m
    of ``x`` along the field."""
    writes = _route_writes(harness)
    near = [speed for (_, speed), tick in zip(writes, harness.ticks)
            if abs(tick.pose.x - x) < 0.15]
    assert near, f"the robot never reached x = {x}"
    return min(near)


def test_a_route_flows_into_the_first_route_of_a_nested_setlist(harness):
    first = _route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True)
    nested = (Setlist().drive(_route(_Pose(5, 2, 0), _Pose(8, 2, 0)))
              .drive(_route(_Pose(8, 2, 0), _Pose(11, 2.8, 0))))
    assert harness.run(Setlist.named("into nested").drive(first).then(nested).command(),
                       max_s=30.0)
    assert _slowest_near(harness, 5.0) > 0.5, "the robot slowed at the first join"
    assert _slowest_near(harness, 8.0) > 0.5, "the robot slowed at the second join"


def test_the_last_route_of_a_nested_setlist_flows_into_the_route_after_it(harness):
    nested = (Setlist().drive(_route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True))
              .drive(_route(_Pose(5, 2, 0), _Pose(8, 2, 0))))
    last = _route(_Pose(8, 2, 0), _Pose(11, 2.8, 0))
    assert harness.run(Setlist.named("out of nested").then(nested).drive(last).command(),
                       max_s=30.0)
    assert _slowest_near(harness, 5.0) > 0.5, "the robot slowed at the first join"
    assert _slowest_near(harness, 8.0) > 0.5, "the robot slowed at the second join"


def test_a_route_flows_into_a_sequence_that_starts_on_a_route(harness):
    first = _route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True)
    second = _route(_Pose(5, 2, 0), _Pose(8, 2.8, 0))
    auto = Setlist.named("into sequence").drive(first).sequence(second, _Stand())
    assert harness.run(auto.command(), max_s=30.0)
    assert _slowest_near(harness, 5.0) > 0.5, "the robot slowed at the join"


def test_a_nested_setlist_whose_finally_do_runs_as_it_ends_stops_before_the_route_after_it(
        harness):
    nested = (Setlist().drive(_route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True))
              .finally_do(lambda: None))
    last = _route(_Pose(5, 2, 0), _Pose(8, 2.8, 0))
    assert harness.run(Setlist.named("finally nested").then(nested).drive(last).command(),
                       max_s=30.0)
    assert _slowest_near(harness, 5.0) < 0.05, "the robot passed the join moving"


def test_a_cancel_reaches_a_route_a_nested_setlist_started_early(harness):
    started = []
    cleaned = []
    first = _route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True)
    brief = _route(_Pose(5, 2, 0), _Pose(8, 2, 0))
    last = _route(_Pose(5, 2, 0), _Pose(8, 2.8, 0)).finally_do(lambda: cleaned.append(1))
    nested = (Setlist().drive(brief).end_when(lambda: True)
              .drive(last).run_before(lambda: started.append(1)))
    root = Setlist.named("nested three").drive(first).then(nested).command()

    class Stop(Exception):
        pass

    def every():
        if started:
            raise Stop()
    with pytest.raises(Stop):
        harness.run(root, 0, 20.0, every)
    # the last step has run its first loop: the auto is cancelled here
    root.end(True)
    assert cleaned == [1], "the cancel ended the last step"


def test_a_nested_setlists_finally_do_runs_when_its_first_route_fails_as_the_route_before_starts_it(
        harness):
    cleaned = []
    first = _route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True)

    def fails():
        raise RuntimeError("end_when failed")
    nested = (Setlist().drive(_route(_Pose(5, 2, 0), _Pose(8, 2.8, 0))).end_when(fails)
              .finally_do(lambda: cleaned.append(1)))
    root = Setlist.named("raises nested").drive(first).then(nested).command()
    # the failure ends the auto inside its root.
    assert harness.run(root, 0, 20.0)
    root.end(True)
    assert cleaned == [1], "the nested Setlist's finally_do ran once"


def test_a_cancel_reaches_the_first_route_of_a_nested_setlist_the_route_before_started(harness):
    started = []
    cleaned = []
    first = _route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True)
    brief = _route(_Pose(5, 2, 0), _Pose(8, 2.8, 0)).finally_do(lambda: cleaned.append(1))
    nested = (Setlist().drive(brief).run_before(lambda: started.append(1))
              .drive(_route(_Pose(8, 2.8, 0), _Pose(10, 2.8, 0))))
    root = Setlist.named("nested first").drive(first).then(nested).command()

    class Stop(Exception):
        pass

    def every():
        if started:
            raise Stop()
    with pytest.raises(Stop):
        harness.run(root, 0, 20.0, every)
    # the route the link started across the nested boundary has run its first loop
    root.end(True)
    assert cleaned == [1], "the cancel ended the nested Setlist's first route"


def test_a_finally_do_two_nested_setlists_share_runs_once_when_the_first_route_fails(harness):
    cleaned = []
    first = _route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True)

    def fails():
        raise RuntimeError("end_when failed")
    inner = (Setlist().drive(_route(_Pose(5, 2, 0), _Pose(8, 2.8, 0))).end_when(fails)
             .finally_do(lambda: cleaned.append("inner")))
    outer = Setlist().then(inner)
    root = Setlist.named("shared scope").drive(first).then(outer).command()
    # the failure ends the auto inside its root.
    assert harness.run(root, 0, 20.0)
    root.end(True)
    assert cleaned == ["inner"], "the inner finally_do ran once"


def test_a_route_that_fails_as_it_starts_runs_its_own_finally_do_before_its_nested_setlists(
        harness):
    cleaned = []
    first = _route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True)

    def fails():
        raise RuntimeError("run_before failed")
    route = (_route(_Pose(5, 2, 0), _Pose(8, 2.8, 0))
             .finally_do(lambda: cleaned.append("route")))
    nested = (Setlist().drive(route).run_before(fails)
              .finally_do(lambda: cleaned.append("nested")))
    root = Setlist.named("fails starting").drive(first).then(nested).command()
    # the failure ends the auto inside its root.
    assert harness.run(root, 0, 20.0)
    root.end(True)
    assert cleaned == ["route", "nested"], cleaned


def test_a_run_reads_each_routes_exit_heading_from_its_freeze(harness, monkeypatch):
    """the join test, the plan of the next route's entry and the compile of the
    next run as a run ends read each route's static exit heading from its
    freeze, as Java's RouteSection and C++'s route section do, and ask the core
    nothing on the loop."""
    import tempo._authoring as authoring

    asked = []
    query = authoring.query

    def counting(request, pack=None):
        if request.get("op") == "headings":
            asked.append(request)
        return query(request, pack)

    first = _route(_Pose(2, 2, 0), _Pose(5, 2, 0)).reset_odometry(True)
    second = _route(_Pose(5, 2, 0), _Pose(8, 2.8, 0))
    command = Setlist.named("frozen exits").drive(first).drive(second).command()
    monkeypatch.setattr(authoring, "query", counting)
    assert harness.run(command, max_s=20.0)
    assert asked == []
