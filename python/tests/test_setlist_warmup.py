"""warm-up of the command a Setlist hands out, while the robot is disabled: it
compiles the next run early and builds every route's runtime, planning ahead
the routes that could be the first to start. The next initialize runs that
tree, and warming never changes what the robot does. Mirrors the C++
``RouteWarmupTest`` and the Java ``WarmupTest``."""

import pytest

# the robotpy stack is optional; CI installs pytest only. These tests import it at
# module scope, so collection must skip rather than error when it is absent.
pytest.importorskip("commands2")

from tempo import Composer, Setlist, TempoAutos
from tempo._geometry import _Point, _Pose
from tempo.tempo_auto import TempoAuto
from tempo.wpi.setlist import _root_routes_for_testing

from ._setlist_harness import harness  # noqa: F401  (fixture)


@pytest.fixture(autouse=True)
def _unregistered(harness):
    # these tests make several Setlists under one name; none is meant as a chooser entry.
    TempoAutos.auto_register(False)


def _path(start, *targets):
    """a path from ``start`` through ``targets`` that resets odometry to its start."""
    route = Composer.start_at(start).reset_odometry(True)
    for target in targets:
        route.to(target)
    return route


def test_a_root_warms_once_and_its_next_run_is_the_tree_it_compiled(harness, capsys):
    first = _path(_Pose(2, 2, 0), _Point(5, 2))
    second = _path(_Pose(5, 2, 0), _Point(5, 5))
    root = Setlist.named("warm once").drive(first).drive(second).command()

    root.warmup()
    routes = list(_root_routes_for_testing(root))
    assert len(routes) == 2
    first_built, second_built = routes[0]._warmed_auto, routes[1]._warmed_auto
    assert first_built is not None and second_built is not None
    warm_plan = first_built._planned_poses(16)
    assert warm_plan, "the auto's first route plans ahead"
    later_plan = second_built._planned_poses(16)
    assert later_plan, "a later route with a start pose plans its first leg ahead too"
    assert later_plan[0].x == 5 and later_plan[0].y == 2, "from its authored start"

    capsys.readouterr()
    for _ in range(5):
        root.warmup()
    assert capsys.readouterr().err == ""
    assert all(a is b for a, b in zip(_root_routes_for_testing(root), routes))
    assert routes[0]._warmed_auto is first_built
    assert routes[1]._warmed_auto is second_built

    harness.place(_Pose(0.5, 0.5, 0))
    harness.scheduler.direct = root
    root.initialize()
    try:
        assert all(a is b for a, b in zip(_root_routes_for_testing(root), routes)), (
            "the run compiled a tree of its own")
        assert routes[0]._auto is first_built
        assert first_built.phase is TempoAuto.Phase.NOT_STARTED
        assert first_built._planned_poses(16) == warm_plan
        # a warmup while the run is live leaves the run alone.
        root.warmup()
        assert all(a is b for a, b in zip(_root_routes_for_testing(root), routes))
    finally:
        root.end(True)
        harness.scheduler.direct = None
    assert first_built._closed
    assert second_built._closed, "the runtime warmed for the route that never ran was left open"
    assert routes[1]._warmed_auto is None

    fresh = []

    def record():
        if not fresh:
            fresh.extend(_root_routes_for_testing(root))

    assert harness.run(root, 0, 20.0, record)
    assert fresh and all(new is not old for new, old in zip(fresh, routes)), (
        "a run that was not warmed ran the tree of the one before it")


def test_a_warmup_while_the_root_runs_inside_a_group_leaves_its_run_alone(harness):
    first = _path(_Pose(2, 2, 0), _Point(8, 2))
    # turns back on ``first``, a reversal the route stops at, so it does not
    # flow into ``second`` and build its runtime ahead
    second = Composer.start_at(_Pose(8, 2, 0)).to(_Point(3, 2))
    root = Setlist.named("warm while running").drive(first).drive(second).command()
    built = []

    def warm():
        later = _root_routes_for_testing(root)[1]
        root.warmup()
        built.append(later._warmed_auto is not None)

    assert not harness.run(root, 0, 0.5, warm, direct=False)
    assert built and not any(built), (
        "a warmup built a runtime for a route of the run in progress")


@pytest.mark.parametrize("pick", [True, False])
def test_a_warm_branch_first_step_plans_both_sides_and_closes_the_one_not_taken(harness, pick):
    yes = _path(_Pose(2, 2, 0), _Point(4, 2))
    no = _path(_Pose(2, 6, 0), _Point(4, 6))
    after = _path(_Pose(4, 4, 0), _Point(6, 4))
    root = (Setlist.named("branch first").when(lambda: pick, yes).otherwise(no)
            .drive(after).command())
    root.warmup()
    routes = list(_root_routes_for_testing(root))
    assert len(routes) == 3
    built = [route._warmed_auto for route in routes]
    assert built[0]._planned_poses(16) and built[1]._planned_poses(16)
    assert built[2] is not None and built[2]._planned_poses(16)

    harness.place(_Pose(0.5, 0.5, 0))
    adopted = []

    def watch():
        if routes[2]._auto is not None and not adopted:
            adopted.append(routes[2]._auto is built[2])

    assert harness.run(root, 0, 30.0, watch)
    assert adopted == [True], "the route after the branch built a second runtime"
    taken, passed_over = (0, 1) if pick else (1, 0)
    assert built[taken]._closed and built[2]._closed
    assert built[passed_over]._closed, "the runtime warmed for the side not taken was left open"
    assert len(harness.resets) == 1, "only the auto's first route localizes"
    assert harness.resets[0].y_m == pytest.approx(2.0 if pick else 6.0, abs=1e-12)
    assert harness.pose().x_m == pytest.approx(6.0, abs=0.1)
    assert harness.pose().y_m == pytest.approx(4.0, abs=0.1)


def test_a_warmed_root_drives_exactly_as_a_cold_one(harness):
    def run_auto(warm):
        # the drive to ``second``'s start turns back on ``first``, and
        # ``second`` back on that drive: reversals, so the robot stops at each
        first = _path(_Pose(4, 4, 0), _Point(4, 2))
        second = _path(_Pose(4, 2.5, 0), _Point(4, 0.5))
        # with no otherwise, the check that picks nothing leaves ``second`` first.
        root = Setlist.named("warm or cold").when(lambda: True, first).drive(second).command()
        if warm:
            root.warmup()
            assert _root_routes_for_testing(root)[1]._warmed_auto._planned_poses(16), (
                "the second route could be first")
        harness.ticks.clear()
        harness.resets.clear()
        harness.t = 100.0
        harness.place(_Pose(0.5, 0.5, 0))
        first_tick = []

        def watch():
            later = _root_routes_for_testing(root)[1]
            if (later._auto is not None and not first_tick
                    and later._auto.phase is not TempoAuto.Phase.NOT_STARTED):
                first_tick.append((harness.pose(), later._auto._planned_poses(16)))

        assert harness.run(root, 0, 30.0, watch)
        assert first_tick, "the second route never ticked"
        pose, plan = first_tick[0]
        assert (pose.x_m, pose.y_m) != (4.0, 2.5), "the robot stood exactly on the authored start"
        assert plan[0].x_m == pytest.approx(pose.x_m, abs=1e-9), (
            "the plan warmed from the authored start drove")
        assert plan[0].y_m == pytest.approx(pose.y_m, abs=1e-9)
        return list(harness.ticks)

    cold = run_auto(False)
    warm = run_auto(True)
    assert len(warm) == len(cold)
    for loop, (w, c) in enumerate(zip(warm, cold)):
        assert w.connecting == c.connecting, loop
        assert w.speeds.vx == pytest.approx(c.speeds.vx, abs=1e-12), loop
        assert w.speeds.vy == pytest.approx(c.speeds.vy, abs=1e-12), loop
        assert w.speeds.omega == pytest.approx(c.speeds.omega, abs=1e-12), loop


def test_an_interrupted_warmed_auto_closes_the_runtimes_of_routes_that_never_ran(harness):
    first = _path(_Pose(2, 2, 0), _Point(8, 2))
    second = _path(_Pose(8, 2, 0), _Point(8, 5))
    root = Setlist.named("interrupted").drive(first).drive(second).command()
    root.warmup()
    later = _root_routes_for_testing(root)[1]
    never = later._warmed_auto
    assert never is not None
    harness.place(_Pose(0.5, 0.5, 0))
    assert not harness.run(root, 0, 0.5)
    assert later._auto is None, "half a second of a six-meter route does not finish it"
    assert never._closed, "the runtime warmed for the route was left open"
    assert later._warmed_auto is None


def _hand_built(harness, path):
    from tempo.wpi.tempo_command import TempoCommand
    from tempo._geometry import as_pose, out_pose

    return TempoCommand(
        harness.drive, lambda: out_pose(harness.pose()),
        lambda pose: harness.place(as_pose(pose)), harness._command,
        lambda: path._new_runtime_for_testing(), "authored",
        _clock=lambda: harness.t, _scheduler=harness.scheduler)


def test_a_route_command_running_inside_a_larger_command_ignores_a_warmup(harness):
    command = _hand_built(harness, _path(_Pose(2, 2, 0), _Point(8, 2)))
    harness.place(_Pose(0.5, 0.5, 0))
    built = []

    def warm():
        command.warmup()
        built.append(command._warmed_auto is not None)

    assert not harness.run(command, 0, 0.5, warm, direct=False)
    assert built and not any(built), "a warmup built a runtime behind the route driving now"
    command.warmup()
    assert command._warmed_auto is not None, "a warmup after the run ended built nothing"


def test_a_warmup_reaches_the_routes_of_a_nested_setlist(harness):
    first = _path(_Pose(2, 2, 0), _Point(5, 2))
    second = _path(_Pose(5, 2, 0), _Point(5, 5))
    inner = Setlist.named("inner").drive(first).drive(second)
    root = Setlist.named("outer").then(inner).command()
    root.warmup()
    routes = list(_root_routes_for_testing(root))
    assert len(routes) == 2
    built = [route._warmed_auto for route in routes]
    assert built[0] is not None and built[0]._planned_poses(16)
    assert built[1] is not None and built[1]._planned_poses(16)

    harness.place(_Pose(0.5, 0.5, 0))
    adopted = [None, None]

    def watch():
        for index in (0, 1):
            if adopted[index] is None and routes[index]._auto is not None:
                adopted[index] = routes[index]._auto is built[index]

    assert harness.run(root, 0, 30.0, watch)
    assert adopted == [True, True], "a nested route built a runtime of its own"
    assert harness.pose().y_m == pytest.approx(5.0, abs=0.1)


def test_an_alliance_source_installed_after_composing_decides_the_frame(harness, monkeypatch):
    """a route reads the alliance source as it warms up and as its run starts,
    never the source installed when it was composed. Mirrors the Java
    ``SetlistRouteTest`` case of the same name and the C++ ``RouteWarmupTest``."""
    from tempo import Alliance, Tempo

    path = _path(_Pose(2, 2, 0), _Point(5, 2))
    root = Setlist.named("late source").drive(path).command()
    monkeypatch.setattr(Tempo, "_alliance_source", lambda: Alliance.RED)
    root.warmup()
    warmed = _root_routes_for_testing(root)[0]._warmed_auto
    assert warmed is not None, "the warmup built no runtime"
    assert warmed.runtime_alliance == Alliance.RED
    assert warmed.is_flipped, "a blue route on the red alliance runs mirrored"

    direct = path._new_runtime_for_testing()
    try:
        direct._runtime_start_pose()
        assert direct.is_flipped, "a runtime built from the frozen route reads the source too"
    finally:
        direct.close()

    # the source answers blue by the time the auto starts: the run drives unmirrored.
    monkeypatch.setattr(Tempo, "_alliance_source", lambda: Alliance.BLUE)
    harness.place(_Pose(2, 2, 0))
    drove = []

    def record():
        if not drove:
            drove.append(_root_routes_for_testing(root)[0]._auto)

    assert harness.run(root, 0, 20.0, record)
    assert drove[0].runtime_alliance == Alliance.BLUE
    assert not drove[0].is_flipped
