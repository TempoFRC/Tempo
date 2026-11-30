"""a route command's start, as tests/fixtures/api/routeStart.json pins it in
every binding: registered autos are built ahead of their runs and a start
adopts what was built only on the same pack and route; a start build that
fails twice fails the drive without raising; a start that holds for a second
says so once; and on a roboRIO a robot loop thread that is not at real-time
priority is reported once. Mirrors the Java ``RouteStartTest``."""

from __future__ import annotations

import dataclasses
import gc
import json
import threading
import time
from pathlib import Path

import pytest

pytest.importorskip("commands2")

import commands2  # type: ignore[import]

from tempo import Alliance, Composer, GamePack, Setlist, Tempo
from tempo._geometry import _Point, _Pose
from tempo import _auto_registry, _background, _live_config, _loop_priority
from tempo.wpi import _route_build, tempo_command
from tempo.wpi import setlist as setlist_module
from tempo.wpi.setlist import _root_routes_for_testing

from .conftest import _MINIMAL_PACK_TOML, _make_test_config, _native_available
from ._setlist_harness import harness  # noqa: F401  (fixture)
from ._robotpy import UserSubsystem, is_done  # noqa: E402

FIXTURE = json.loads(
    (Path(__file__).resolve().parents[2] / "tests" / "fixtures" / "api" / "routeStart.json")
    .read_text(encoding="utf-8"))


def _await(condition, what: str) -> None:
    deadline = time.monotonic() + 10.0
    while not condition() and time.monotonic() < deadline:
        time.sleep(0.001)
    assert condition(), what


def _drain_helpers() -> None:
    for _ in range(2):
        for submit in (_background.submit_urgent, _background.submit):
            after = submit(lambda: True)
            _await(after.done, "a helper never drained")


class _Counts:
    """counts the roots Setlists make and the builds route commands start."""

    def __init__(self, monkeypatch) -> None:
        self.roots = 0
        self.unplanned = 0
        self.urgent = 0
        counts = self
        original_init = setlist_module._FreshRoot.__init__

        def init(root, *args, **kwargs):
            counts.roots += 1
            original_init(root, *args, **kwargs)

        monkeypatch.setattr(setlist_module._FreshRoot, "__init__", init)
        original_unplanned = _route_build.RouteBuild.unplanned
        original_urgent = _route_build.RouteBuild.urgent

        def unplanned(*args, **kwargs):
            counts.unplanned += 1
            return original_unplanned(*args, **kwargs)

        def urgent(*args, **kwargs):
            counts.urgent += 1
            return original_urgent(*args, **kwargs)

        monkeypatch.setattr(_route_build.RouteBuild, "unplanned", staticmethod(unplanned))
        monkeypatch.setattr(_route_build.RouteBuild, "urgent", staticmethod(urgent))


class _Drive(UserSubsystem):
    """the drivetrain the prebuild tests bind."""


@pytest.fixture
def robot(monkeypatch):
    """Tempo configured on a pack of its own, the loop not waiting for builds,
    and a Setlist drivetrain standing at (2, 2)."""
    if not _native_available():
        pytest.skip("libtempo_core not available")
    monkeypatch.setattr(_background, "loop_waits", lambda: False)
    Tempo.reset_for_testing()
    Setlist._reset_registry_for_testing()
    pose = {"value": _Pose(2, 2, 0)}
    from tempo._geometry import as_pose, out_pose
    Setlist.configure(_Drive(), lambda: out_pose(pose["value"]),
                      lambda reset: None, lambda speeds: None)
    Tempo._alliance_source_for_testing(lambda: Alliance.BLUE)
    yield pose
    _drain_helpers()
    Setlist._reset_registry_for_testing()
    Tempo.reset_for_testing()
    gc.collect()


def _configure(pack_toml: str = _MINIMAL_PACK_TOML, **changes) -> None:
    config = dataclasses.replace(
        _make_test_config(), selected_game_pack=GamePack.from_toml(pack_toml), **changes)
    Tempo.configure(config)


def _route(name=None):
    starter = Composer if name is None else Composer.named(name)
    route = (starter.start_at(_Pose(2, 2, 0)).origin_alliance(Alliance.BLUE)
             .reset_odometry(True).to(_Point(6.0, 2.0)))
    return route


class _UrgentHelperHeld:
    """holds the urgent helper on a latch until released, so a build a start
    hands it cannot land before the test has looked at the held start."""

    def __init__(self) -> None:
        self._release = threading.Event()
        running = threading.Event()

        def occupy():
            running.set()
            self._release.wait(10)

        _background.submit_urgent(occupy)
        assert running.wait(10), "the urgent helper never took the latch"

    def release(self) -> None:
        self._release.set()


def _landed(command) -> bool:
    return command._build is None or command._build.landed()


def test_a_build_wait_keeps_the_zero_sent_by_the_completed_route(harness):
    from tempo._geometry import _Speeds, as_speeds
    harness.report_speeds(lambda: _Speeds(0.3, 0, 0))
    first = Setlist.named("completed").drive(
        Composer.start_at(_Pose(2, 2, 0)).limits(5, 1, 1).to(_Point(6, 2)))
    first._fingerprint()
    a = _root_routes_for_testing(first._start_root())[0]
    a._hold_for_join()
    assert as_speeds(harness._speeds).vx_mps == pytest.approx(0.28, abs=1e-9)
    a.end(False)
    assert as_speeds(harness._speeds).vx_mps == 0.0
    second = Setlist.named("held after zero").drive(
        Composer.start_at(_Pose(2, 2, 0)).limits(5, 1, 1).to(_Point(6, 2)))
    second._fingerprint()
    b = _root_routes_for_testing(second._start_root())[0]
    try:
        b._hold_for_join()
        assert as_speeds(harness._speeds).vx_mps == 0.0
    finally:
        a._discard_upcoming()
        b._discard_upcoming()



def test_a_join_held_for_the_next_runtime_brakes_from_the_motion_left(harness):
    from tempo._geometry import as_speeds
    held = Setlist.named("held from a flow").drive(
        Composer.start_at(_Pose(2, 2, 0)).limits(5, 1, 1).to(_Point(6, 2)))
    held._fingerprint()
    route = _root_routes_for_testing(held._start_root())[0]
    try:
        # nothing measured and nothing sent: the route before left 1 m/s
        route._hold_for_join((1.0, 0.0, 0.0, 0.25))
        assert as_speeds(harness._speeds).vx_mps == pytest.approx(0.98, abs=1e-9)
    finally:
        route._discard_upcoming()


def test_held_routes_brake_measured_motion_and_share_the_last_output(harness):
    from tempo._geometry import _Speeds, as_speeds

    measured = [_Speeds(2, 0, 0)]
    harness.report_speeds(lambda: measured[0])
    first = Setlist.named("first held").drive(
        Composer.start_at(_Pose(2, 2, 0)).limits(0.5, 1, 1).to(_Point(6, 2)))
    first._fingerprint()
    a = _root_routes_for_testing(first._start_root())[0]
    a._hold_for_join()
    assert as_speeds(harness._speeds).vx_mps == pytest.approx(1.98, abs=1e-9)
    measured[0] = None
    second = Setlist.named("second held").drive(
        Composer.start_at(_Pose(2, 2, 0)).limits(0.5, 0.5, 1).to(_Point(6, 2)))
    second._fingerprint()
    b = _root_routes_for_testing(second._start_root())[0]
    try:
        b._hold_for_join()
        assert as_speeds(harness._speeds).vx_mps == pytest.approx(1.97, abs=1e-9)
        b._hold_for_join()
        assert as_speeds(harness._speeds).vx_mps == pytest.approx(1.97, abs=1e-9)
        for _ in range(200):
            previous = as_speeds(harness._speeds).vx_mps
            harness.t += 0.02
            b._hold_for_join()
            following = as_speeds(harness._speeds).vx_mps
            assert 0 <= following
            assert previous - following <= 0.01 + 1e-9
        assert as_speeds(harness._speeds).vx_mps == 0
    finally:
        a._discard_upcoming()
        b._discard_upcoming()


def test_registered_autos_build_one_root_and_one_unplanned_build_per_route(robot, monkeypatch):
    counts = _Counts(monkeypatch)
    _configure()
    setlist = Setlist.named("Prebuilt").drive(_route()).drive(
        Composer.start_at(_Pose(6, 2, 0)).origin_alliance(Alliance.BLUE).to(_Point(6, 6)))
    named = _route("Named")
    setlist._fingerprint()
    named._freeze()
    # a second freeze asks for nothing more
    setlist._fingerprint()
    assert counts.roots == 2
    assert counts.unplanned == 3
    roots = [setlist._start_root(), named._direct_auto()._start_root()]
    assert counts.roots == 2
    routes = [route for root in roots for route in _root_routes_for_testing(root)]
    assert len(routes) == 3
    _await(lambda: all(_landed(route) for route in routes), "a prebuild never landed")


def test_a_later_route_asks_for_its_plans_while_the_route_before_it_drives(robot):
    # a start that comes before the warm-up has asked for a later route's
    # plans: the route is built with none, and asks for them while the route
    # before it drives, so its join finds them made.
    _configure()
    # each leg stops, so each has a plan of its own, and a later leg is asked
    # for only once the plan of the leg before it has landed
    from tempo import Arrival
    setlist = Setlist.named("Enabled early").drive(_route()).drive(
        Composer.start_at(_Pose(6, 2, 0)).origin_alliance(Alliance.BLUE).arrival(Arrival.STOP)
        .to(_Point(6, 6)).to(_Point(10, 6)).to(_Point(10, 10)).to(_Point(14, 10)))
    setlist._fingerprint()
    root = setlist._start_root()
    later = _root_routes_for_testing(root)[1]
    # the freeze built both routes ahead with no plans, and nothing warmed them
    assert later._build is not None and not later._build.asks_for_plans()
    root.initialize()
    try:
        deadline = time.monotonic() + 60.0
        # only the root's loops read the progress here, as on a robot
        while later._plans_due_ahead() and time.monotonic() < deadline:
            root.execute()
            time.sleep(0.002)
        assert not later._plans_due_ahead()
        progress = later.warm_progress()
        assert progress.ready, f"the later route's plans were not all made: {progress}"
        assert progress.plans_landed == progress.plans_asked >= 4
    finally:
        root.end(True)


def test_configure_builds_the_registered_autos_already_frozen(robot, monkeypatch):
    counts = _Counts(monkeypatch)
    _configure()
    setlist = Setlist.named("Before").drive(_route())
    setlist._fingerprint()
    assert counts.unplanned == 1
    # configuring again finds the auto built and starts nothing more
    _configure()
    assert counts.roots == 1
    assert counts.unplanned == 1


def test_a_first_freeze_through_the_start_root_compiles_one_root(robot, monkeypatch):
    # a pre-plan's first pick freezes the auto as it asks for the root its
    # start runs; that freeze builds the root ahead, and the pick warms it
    counts = _Counts(monkeypatch)
    _configure()
    setlist = Setlist.named("Picked").drive(_route()).drive(
        Composer.start_at(_Pose(6, 2, 0)).origin_alliance(Alliance.BLUE).to(_Point(6, 6)))
    root = setlist._start_root()
    assert counts.roots == 1
    assert counts.unplanned == 2
    assert root._prebuilds
    assert setlist._start_root() is root
    routes = _root_routes_for_testing(root)
    _await(lambda: all(_landed(route) for route in routes), "a prebuild never landed")


def test_a_start_adopts_the_prebuilt_runtime_without_an_urgent_build(robot, monkeypatch):
    counts = _Counts(monkeypatch)
    _configure()
    setlist = Setlist.named("Adopted").drive(_route())
    setlist._fingerprint()
    route = _root_routes_for_testing(setlist._start_root())[0]
    _await(lambda: _landed(route), "the prebuild never landed")
    route.initialize()
    try:
        assert not route._start_pending, "the start held for a build"
        assert counts.urgent == 0
        assert route._adopted_warm
    finally:
        route.end(True)


def test_a_runtime_built_on_another_pack_is_not_adopted(robot, monkeypatch):
    counts = _Counts(monkeypatch)
    _configure()
    setlist = Setlist.named("Repacked").drive(_route())
    setlist._fingerprint()
    route = _root_routes_for_testing(setlist._start_root())[0]
    _await(lambda: _landed(route), "the prebuild never landed")
    # another pack: the same TOML applied again would keep the active one
    _configure(_MINIMAL_PACK_TOML + "\n# another field\n")
    # the urgent helper is held across the start, so the start's own build
    # cannot land on the loop that asked for it
    held = _UrgentHelperHeld()
    try:
        route.initialize()
        assert route._start_pending, "a runtime built on the replaced pack was adopted"
        assert route._auto is None
        assert counts.urgent == 1
        build = route._build
        assert build is not None and not build.landed()
        held.release()
        _await(lambda: (route.execute(), not route._start_pending)[1],
               "the run never started after its build landed")
        assert route._auto is not None
        assert not route._adopted_warm, "the run started on the runtime built ahead"
        assert build.ran_on_for_testing().name == "TempoUrgent"
    finally:
        held.release()
        route.end(True)


class _Built:
    """what the adoption check reads of a runtime built ahead of a start."""

    def __init__(self, config, pack) -> None:
        self._built_config = config
        self._built_pack = (lambda: pack)
        self._start_pose = None


def _bare_command(factory):
    from tempo.wpi.tempo_command import TempoCommand
    return TempoCommand(_Drive(), lambda: None, lambda pose: None, lambda speeds: None,
                        factory, "authored", _clock=lambda: 0.0)


@pytest.mark.parametrize("change, tunable_for_planning", [
    ({"robot_radius_m": 0.30}, False),
    ({"follower_latency_s": 0.05}, True),
    ({"gains": "changed"}, False),
])
def test_the_fallback_check_compares_footprint_latency_and_gains(
        robot, change, tunable_for_planning):
    from tempo.types import FollowerGains
    _configure()
    built = Tempo.config()
    if change.get("gains") == "changed":
        change = {"gains": FollowerGains(9.0, 0.0, 0.1, 4.0, 0.0, 0.1)}
    rebuilt = dataclasses.replace(built, **change)
    assert _live_config.same_planning(built, rebuilt) is not tunable_for_planning
    command = _bare_command(lambda: None)
    warmed = _Built(built, Tempo.pack())
    Tempo._active_config = rebuilt
    assert not command._adoptable(warmed)
    Tempo._active_config = dataclasses.replace(built)
    assert command._adoptable(warmed), "the same values under a rebuilt config were refused"


def test_a_rebuilt_config_serializes_the_route_once(robot):
    _configure()
    route = _route()
    calls = []

    def factory():
        calls.append(1)
        return route._new_runtime_for_testing()

    command = _bare_command(factory)
    warmed = factory()
    warmed._runtime_start_pose()
    Tempo._active_config = dataclasses.replace(Tempo.config())
    before = len(calls)
    assert command._adoptable(warmed)
    assert len(calls) == before + 1
    assert command._adoptable(warmed)
    assert len(calls) == before + 1, "a matched route was serialized again"
    warmed.close()


def test_a_start_build_that_fails_twice_fails_the_drive(harness, capfd):
    recovery = commands2.InstantCommand()
    route = (Composer.start_at(_Pose(2, 2, 0)).origin_alliance(Alliance.BLUE)
             .reset_odometry(True).to(_Point(6.0, 2.0)).run_on_failure(recovery))
    builds = []

    def factory():
        auto = route._new_runtime_for_testing()

        def refuse():
            raise RuntimeError("no route here")

        auto._runtime_start_pose = refuse
        builds.append(auto)
        return auto

    from tempo.wpi.tempo_command import TempoCommand
    from tempo._geometry import as_pose, out_pose
    command = TempoCommand(
        harness.drive, lambda: out_pose(harness.pose()),
        lambda pose: harness.place(as_pose(pose)), harness._command,
        factory, "authored", _clock=lambda: harness.t, _scheduler=harness.scheduler)
    command._waits_for_builds = False
    failures = []
    command._on_leg_failure(lambda: failures.append(1))
    harness.place(_Pose(2, 2, 0))
    command.initialize()
    _await(lambda: (command.execute(), is_done(command))[1], "the failed start never ended")
    command.end(False)
    err = capfd.readouterr().err
    line = FIXTURE["messages"]["buildFailed"].format(error="RuntimeError: no route here")
    assert err.count(line) == 1
    assert len(builds) == 2
    assert failures == [1]
    assert any(scheduled is recovery for scheduled in harness.scheduler.scheduled), \
        "the first leg's run_on_failure never ran"


def test_a_start_held_past_the_threshold_says_so_once(harness, capfd, monkeypatch):
    monkeypatch.setattr(tempo_command, "START_HELD_AFTER_S", 0.05)
    gate = threading.Event()
    route = (Composer.start_at(_Pose(2, 2, 0)).origin_alliance(Alliance.BLUE)
             .reset_odometry(True).to(_Point(6.0, 2.0)))

    def factory():
        gate.wait(10)
        return route._new_runtime_for_testing()

    from tempo.wpi.tempo_command import TempoCommand
    from tempo._geometry import as_pose, out_pose
    command = TempoCommand(
        harness.drive, lambda: out_pose(harness.pose()),
        lambda pose: harness.place(as_pose(pose)), harness._command,
        factory, "authored", _clock=lambda: harness.t, _scheduler=harness.scheduler)
    command._waits_for_builds = False
    harness.place(_Pose(2, 2, 0))
    try:
        command.initialize()
        deadline = time.monotonic() + 0.3
        while time.monotonic() < deadline:
            command.execute()
            time.sleep(0.005)
        assert command._start_pending
        err = capfd.readouterr().err
        assert err.count(FIXTURE["messages"]["startHeld"]) == 1
        assert tempo_command.START_HELD == FIXTURE["messages"]["startHeld"]
        assert tempo_command.BUILD_FAILED == FIXTURE["messages"]["buildFailed"]
        assert FIXTURE["startHeldAfterS"] == 1.0
    finally:
        gate.set()
        command.end(True)


@pytest.fixture
def priority(monkeypatch):
    _loop_priority._reset_for_testing()
    yield monkeypatch
    _loop_priority._reset_for_testing()


def _check(priority, roborio: bool, real_time: bool, arm: bool = True) -> None:
    """configure on a roboRIO or not, then run two loops on a thread at
    real-time priority or not."""
    priority.setattr(_loop_priority, "_on_roborio", lambda: roborio)
    priority.setattr(_loop_priority, "_sched_getscheduler",
                     lambda: lambda thread: 1 if real_time else 0)
    if arm:
        _loop_priority.arm()
    _loop_priority.check_once()
    _loop_priority.check_once()


def test_the_priority_line_is_the_shared_text():
    assert _loop_priority.NOT_REAL_TIME == (
        FIXTURE["messages"]["loopNotRealTime"] + FIXTURE["raiseCalls"]["python"])


def test_the_priority_check_is_silent_before_configure(priority, capfd):
    _check(priority, roborio=True, real_time=False, arm=False)
    assert _loop_priority.NOT_REAL_TIME not in capfd.readouterr().err


def test_a_roborio_loop_at_normal_priority_is_reported_once(priority, capfd):
    _check(priority, roborio=True, real_time=False)
    assert capfd.readouterr().err.count(_loop_priority.NOT_REAL_TIME) == 1


def test_a_real_time_loop_is_not_reported(priority, capfd):
    _check(priority, roborio=True, real_time=True)
    assert _loop_priority.NOT_REAL_TIME not in capfd.readouterr().err


def test_a_loop_off_a_roborio_is_not_reported(priority, capfd):
    _check(priority, roborio=False, real_time=False)
    assert _loop_priority.NOT_REAL_TIME not in capfd.readouterr().err


def _timed_command(harness, gate=None):
    from tempo.wpi.tempo_command import TempoCommand
    from tempo._geometry import as_pose, out_pose
    route = (Composer.start_at(_Pose(2, 2, 0)).origin_alliance(Alliance.BLUE)
             .reset_odometry(True).to(_Point(6.0, 2.0)))
    prepared = route._new_runtime_for_testing()
    prepared._runtime_start_pose()
    prepared.close()

    def factory():
        if gate is not None:
            gate.wait(10)
        return route._new_runtime_for_testing()

    command = TempoCommand(
        harness.drive, lambda: out_pose(harness.pose()),
        lambda pose: harness.place(as_pose(pose)), harness._command,
        factory, "authored", _clock=lambda: harness.t, _scheduler=harness.scheduler)
    command._waits_for_builds = False
    harness.place(_Pose(2, 2, 0))
    return command


def test_a_start_build_in_flight_holds_and_never_blocks_the_loop(harness):
    gate = threading.Event()
    command = _timed_command(harness, gate)
    try:
        before = time.monotonic()
        command.initialize()
        took = time.monotonic() - before
        assert command._start_pending
        assert took < 0.05, f"initialize blocked {took * 1000:.1f} ms on the build"
        before = time.monotonic()
        command.execute()
        took = time.monotonic() - before
        assert command._start_pending
        assert took < 0.05, f"execute blocked {took * 1000:.1f} ms on the build"
        gate.set()
        _await(lambda: (command.execute(), not command._start_pending)[1],
               "the run never started after its build landed")
        assert command._auto is not None
    finally:
        gate.set()
        command.end(True)


def _start(root, route, loops: int = 1000) -> bool:
    """run ``root`` until ``route`` has started its run; whether it did."""
    for _ in range(loops):
        root.execute()
        if route._auto is not None and not route._start_pending:
            return True
        time.sleep(0.002)
    return False


def test_a_target_reading_route_starts_after_its_start_build_is_rejected(robot, capfd):
    """a route that reads its target as it starts, whose start build lands
    after the config changed, reads its target again and builds a runtime on
    the new config and pack, instead of building from the factory with its
    target unread over and over."""
    _configure()
    setlist = Setlist.named("Supplied").drive(Tempo.to(lambda: _Point(6.0, 2.0)))
    root = setlist._start_root()
    route = _root_routes_for_testing(root)[0]
    assert route._reads_targets_at_start
    held = _UrgentHelperHeld()
    try:
        root.initialize()
        assert route._start_pending, "the start did not wait for its build"
        _configure(robot_radius_m=0.3)
    finally:
        held.release()
    try:
        assert _start(root, route), "the route never started after its build was rejected"
        err = capfd.readouterr().err
        assert err.count("limits changed") <= 1, err
        assert route._auto._built_config is Tempo.config()
    finally:
        root.end(True)


def test_a_start_whose_builds_are_never_adoptable_fails_the_drive(robot, capfd, monkeypatch):
    """a start that cannot adopt the second build it asked for fails the drive
    as a twice-failed build does: one line, the first leg's run_on_failure, the
    leg-failure listener, and an end at rest, never a raise."""
    from tempo.wpi.tempo_command import START_BUILD_REJECTED
    assert START_BUILD_REJECTED == FIXTURE["messages"]["rejected"]
    _configure()
    recovered = []
    route_def = Tempo.to(lambda: _Point(6.0, 2.0)).run_on_failure(
        commands2.InstantCommand(lambda: recovered.append(1)))
    setlist = Setlist.named("Refused").drive(route_def)
    root = setlist._start_root()
    route = _root_routes_for_testing(root)[0]
    monkeypatch.setattr(route, "_adoptable", lambda warmed, starting=False: False)
    failures = []
    route._on_leg_failure(lambda: failures.append(1))
    root.initialize()
    try:
        deadline = time.monotonic() + 10.0
        while not route._route_done and time.monotonic() < deadline:
            root.execute()
            time.sleep(0.002)
        assert route._route_done, "the start never gave up on builds it cannot adopt"
        for _ in range(5):
            root.execute()
        err = capfd.readouterr().err
        line = FIXTURE["messages"]["buildFailed"].format(error=tempo_command.START_BUILD_REJECTED)
        assert err.count(line) == 1, err
        assert failures == [1]
        assert recovered == [1], "the first leg's run_on_failure never ran"
    finally:
        root.end(True)


def test_a_join_holding_for_its_routes_build_says_so_once(harness, capfd, monkeypatch):
    """a Setlist step whose join waits for its route's runtime says once, as a
    pending start does, that it has held past the threshold."""
    from tempo.wpi.setlist import _route_for_testing

    from .test_route_build import _BusyHelper, _onward, _straight

    monkeypatch.setattr(tempo_command, "START_HELD_AFTER_S", 0.05)
    harness.place(_Pose(2, 2, 0))
    compiled = (Setlist.named("held join").drive(_straight()).drive(_onward())
                ._compiled_steps_for_testing())
    run, steps, _ = compiled
    run.mark_start(harness.t)
    assert harness.run_step(compiled, 0, 20.0), "the first route never finished"
    join = steps[1]
    route = _route_for_testing(join)
    route._waits_for_builds = False
    background = _BusyHelper()
    urgent = _BusyHelper(urgent=True)
    try:
        capfd.readouterr()
        join.initialize()
        deadline = time.monotonic() + 0.3
        while time.monotonic() < deadline:
            join.execute()
            time.sleep(0.005)
        assert route._auto is None, "the route started before its build landed"
        err = capfd.readouterr().err
        assert err.count(FIXTURE["messages"]["startHeld"]) == 1, err
        join.end(True)
    finally:
        urgent.drain()
        background.drain()


def test_a_route_with_a_start_pose_and_a_supplied_target_starts_in_a_setlist(harness):
    """a route with a start pose whose leg reads its target as it starts is
    serialized only once the target is read, so it drives to the target."""
    harness.place(_Pose(2, 2, 0))
    route = (Composer.start_at(_Pose(2, 2, 0)).origin_alliance(Alliance.BLUE)
             .reset_odometry(True).to(lambda: _Point(6.0, 2.0)))
    assert harness.run(Setlist.named("supplied with start").drive(route).command(), max_s=20.0)
    end = harness.pose()
    assert abs(end.x - 6.0) < 0.1 and abs(end.y - 2.0) < 0.1


def test_a_first_pick_takes_its_plans_with_the_build_its_freeze_started(robot, monkeypatch):
    # the first pick of a registered auto freezes it, and the freeze starts the
    # route's build with no plans. The pick's warm-up has that build ask for the
    # plans as well, so with a helper that finishes between loops the pick is
    # ready on the loop after it, and the route is built once.
    counts = _Counts(monkeypatch)
    _configure()
    setlist = Setlist.named("First pick").drive(_route())
    ready = []
    original = setlist_module._FreshRoot.warmup

    def warmup(root):
        original(root)
        ready.append(root.warm_progress().ready)

    monkeypatch.setattr(setlist_module._FreshRoot, "warmup", warmup)
    # the background helper is held through the first loop, so the build the
    # freeze queued is still waiting when the pick warms it
    release = threading.Event()
    held = threading.Event()

    def occupy():
        held.set()
        release.wait(10)

    _background.submit(occupy)
    assert held.wait(10), "the background helper never took the latch"
    try:
        for from_update in (True, False):
            setlist._pre_plan(from_update)
    finally:
        release.set()
    _drain_helpers()
    for from_update in (True, False):
        setlist._pre_plan(from_update)
    assert ready == [False, True]
    assert counts.roots == 1
    assert counts.unplanned == 1
