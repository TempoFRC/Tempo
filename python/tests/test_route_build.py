"""a route's runtime built off the loop: starting or cancelling a run never
waits on the helper that builds it. A run that starts while its warm-up's build
is in flight starts on the first loop after the build lands, and the build
moves to the urgent helper; a cancel drops a queued build without running it
and leaves a running one to close what it made. A start with nothing built has
the urgent helper build it. Mirrors the Java ``RouteBuildTest``."""

from __future__ import annotations

import gc
import threading
import time

import pytest

# the robotpy stack is optional; CI installs pytest only. These tests import it
# at module scope, so collection must skip rather than error when it is absent.
pytest.importorskip("commands2")

from ._robotpy import ChassisSpeeds

from tempo import Alliance, Composer, Setlist, Tempo
from tempo._geometry import _Point, _Pose
from tempo import _background
from tempo.wpi import _route_build
from tempo.wpi.setlist import _root_routes_for_testing

from ._setlist_harness import harness  # noqa: F401  (fixture)
from ._robotpy import is_done  # noqa: E402


def _straight():
    return (Composer.start_at(_Pose(2, 2, 0)).origin_alliance(Alliance.BLUE)
            .reset_odometry(True).to(_Point(6.0, 2.0)))


def _onward():
    """a route that starts where ``_straight`` ends and drives on from there."""
    return (Composer.start_at(_Pose(6, 2, 0)).origin_alliance(Alliance.BLUE)
            .to(_Point(6.0, 6.0)))


class _Gated:
    """a route command whose runtime build records its thread and waits at the
    gate."""

    def __init__(self, harness, waits_for_builds: bool) -> None:
        from tempo.wpi.tempo_command import TempoCommand
        from tempo._geometry import as_pose, out_pose

        self.gate = threading.Event()
        self.built_on: list = []
        self.built: list = []
        route = _straight()

        def factory():
            self.built_on.append(threading.current_thread())
            self.gate.wait(10)
            auto = route._new_runtime_for_testing()
            self.built.append(auto)
            return auto

        self.command = TempoCommand(
            harness.drive, lambda: out_pose(harness.pose()),
            lambda pose: harness.place(as_pose(pose)), harness._command,
            factory, "authored", _clock=lambda: harness.t, _scheduler=harness.scheduler)
        self.command._waits_for_builds = waits_for_builds


class _BusyHelper:
    """holds the background helper, or with ``urgent`` the urgent one, busy
    until released."""

    def __init__(self, urgent: bool = False) -> None:
        self._submit = _background.submit_urgent if urgent else _background.submit
        self._release = threading.Event()
        busy = threading.Event()

        def occupy():
            busy.set()
            self._release.wait(10)

        self._submit(occupy)
        assert busy.wait(10)

    def drain(self) -> None:
        """release the helper and return once it has passed everything
        queued."""
        self._release.set()
        after = self._submit(lambda: True)
        _await(after.done, "the helper never drained")


@pytest.fixture(autouse=True)
def _helpers_settle():
    """after each test, every helper has finished what the test left it, and
    every runtime the test dropped is freed, so none is freed during a later
    test."""
    yield
    for _ in range(2):
        for submit in (_background.submit_urgent, _background.submit):
            after = submit(lambda: True)
            _await(after.done, "a helper never drained")
    gc.collect()


def _await(condition, what: str) -> None:
    deadline = time.monotonic() + 10.0
    while not condition() and time.monotonic() < deadline:
        time.sleep(0.001)
    assert condition(), what


def test_initialize_during_a_running_build_is_bounded_and_the_run_starts_when_it_lands(harness):
    gated = _Gated(harness, waits_for_builds=False)
    command = gated.command
    harness.place(_Pose(2, 2, 0))
    try:
        command.warmup()
        _await(lambda: len(gated.built_on) == 1, "the warm-up never started its build")
        started = time.monotonic()
        command.initialize()
        assert time.monotonic() - started < 0.2, "initialize waited for the build"
        assert command._start_pending
        assert command._auto is None, "a run started before its runtime landed"
        harness._command(ChassisSpeeds(1.0, 0.0, 0.0))
        started = time.monotonic()
        command.execute()
        assert time.monotonic() - started < 0.2, "an execute waited for the build"
        assert harness._speeds.vx == 0.0, "a waiting run left the chassis moving"
        assert not is_done(command)
        gated.gate.set()

        def started_run():
            command.execute()
            return not command._start_pending

        _await(started_run, "the run never started after its build landed")
        assert any(command._auto is auto for auto in gated.built)
        assert all(thread is not threading.current_thread() for thread in gated.built_on)
    finally:
        gated.gate.set()
        command.end(True)


def test_initialize_moves_a_queued_build_to_the_urgent_helper(harness):
    gated = _Gated(harness, waits_for_builds=False)
    gated.gate.set()
    busy = _BusyHelper()
    command = gated.command
    harness.place(_Pose(2, 2, 0))
    try:
        command.warmup()
        command.initialize()
        assert command._start_pending

        def started_run():
            command.execute()
            return not command._start_pending

        _await(started_run, "the run never started while the background helper was busy")
        assert [thread.name for thread in gated.built_on] == ["TempoUrgent"]
    finally:
        command.end(True)
        busy.drain()


def test_cancelling_right_after_a_warmup_builds_nothing(harness):
    gated = _Gated(harness, waits_for_builds=False)
    gated.gate.set()
    busy = _BusyHelper()
    command = gated.command
    command.warmup()
    build = command._build
    assert build is not None
    started = time.monotonic()
    command._discard_upcoming()
    assert time.monotonic() - started < 0.2, "the cancel waited"
    assert gated.built_on == [], "a cancel built the route it dropped"
    busy.drain()
    assert gated.built_on == [], "a dropped build ran after the cancel"
    assert build.ran_on_for_testing() is None


def test_cancelling_during_a_build_leaves_it_to_close_what_it_made(harness):
    gated = _Gated(harness, waits_for_builds=False)
    command = gated.command
    command.warmup()
    _await(lambda: len(gated.built_on) == 1, "the warm-up never started its build")
    started = time.monotonic()
    command._discard_upcoming()
    assert time.monotonic() - started < 0.2, "the cancel waited for the build"
    gated.gate.set()
    _await(lambda: len(gated.built) == 1 and gated.built[0]._closed,
           "the dropped build never closed the runtime it made")
    assert gated.built_on[0].name == "TempoBuild"


def test_a_start_with_nothing_built_holds_while_the_urgent_helper_builds(harness):
    """a start with nothing built never builds on the loop: the urgent helper
    builds the runtime, the chassis rests meanwhile, and the run starts on the
    first execute after it lands. The urgent helper is held busy across the
    start, so the build cannot land on the loop that asked for it."""
    gated = _Gated(harness, waits_for_builds=False)
    gated.gate.set()
    harness.place(_Pose(2, 2, 0))
    command = gated.command
    busy = _BusyHelper(urgent=True)
    try:
        command.initialize()
        assert command._start_pending
        assert command._auto is None, "a run started before its runtime landed"
        assert command._build is not None and not command._build.landed()
        busy.drain()

        def started_run():
            command.execute()
            return not command._start_pending

        _await(started_run, "the run never started after its build landed")
        assert command._auto is not None
        assert [thread.name for thread in gated.built_on] == ["TempoUrgent"]
    finally:
        busy.drain()
        command.end(True)


def test_a_replay_start_waits_for_the_build_and_adopts_it(harness):
    gated = _Gated(harness, waits_for_builds=True)
    harness.place(_Pose(2, 2, 0))
    gated.command.warmup()
    _await(lambda: len(gated.built_on) == 1, "the warm-up never started its build")
    opener = threading.Timer(0.05, gated.gate.set)
    opener.start()
    gated.command.initialize()
    try:
        assert not gated.command._start_pending
        assert gated.command._auto is gated.built[0], "the start did not adopt the build"
    finally:
        gated.command.end(True)


def test_cancelling_a_setlist_right_after_its_warmup_builds_no_route(harness, monkeypatch):
    # on a robot, whose loop never waits for a build
    monkeypatch.setattr(_background, "loop_waits", lambda: False)
    # every route hands its build over in the one warm-up, the registry's
    # builds queued behind the held helper notwithstanding
    monkeypatch.setattr(_route_build, "constructing", lambda: False)
    busy = _BusyHelper()
    second = (Composer.start_at(_Pose(6, 2, 0)).origin_alliance(Alliance.BLUE)
              .to(_Point(6.0, 6.0)))
    root = Setlist.named("cancelled").drive(_straight()).drive(second).command()
    root.warmup()
    builds = [route._build for route in _root_routes_for_testing(root)]
    assert len(builds) == 2 and all(build is not None for build in builds)
    started = time.monotonic()
    root.end(True)
    assert time.monotonic() - started < 0.2, "the cancel waited"
    busy.drain()
    assert all(build.ran_on_for_testing() is None for build in builds), (
        "a cancelled auto built one of its routes")


def test_a_setlist_started_and_cancelled_before_its_builds_land_never_builds_on_the_loop(
        harness, monkeypatch):
    # on a robot, whose loop never waits for a build
    monkeypatch.setattr(_background, "loop_waits", lambda: False)
    monkeypatch.setattr(_route_build, "constructing", lambda: False)
    busy = _BusyHelper()
    harness.place(_Pose(2, 2, 0))
    second = (Composer.start_at(_Pose(6, 2, 0)).origin_alliance(Alliance.BLUE)
              .to(_Point(6.0, 6.0)))
    root = Setlist.named("started").drive(_straight()).drive(second).command()
    root.warmup()
    routes = list(_root_routes_for_testing(root))
    builds = [route._build for route in routes]
    harness.scheduler.direct = root
    try:
        root.initialize()
        root.execute()
    finally:
        root.end(True)
        harness.scheduler.direct = None
    busy.drain()
    for build in builds:
        assert build.ran_on_for_testing() is not threading.current_thread(), (
            "a route was built on the loop")


def test_a_build_reads_the_alliance_the_loop_read(harness):
    """a build on the helper never calls the alliance source: the loop reads
    it as it hands the build over, and the runtime resolves its frame from that
    answer."""
    asked_on: list = []

    def source():
        asked_on.append(threading.current_thread())
        return Alliance.RED

    Tempo._alliance_source_for_testing(source)
    gated = _Gated(harness, waits_for_builds=False)
    gated.gate.set()
    gated.command.warmup()
    _await(lambda: gated.command._build is None or gated.command._build.landed(),
           "the warm-up never landed")
    gated.command._settle_warmup_for_testing()
    assert asked_on, "nothing read the alliance source"
    assert all(thread is threading.current_thread() for thread in asked_on), (
        "a helper thread called the alliance source")
    warmed = gated.command._ready_auto
    try:
        assert warmed is not None and warmed.runtime_alliance is Alliance.RED
        assert warmed.is_flipped
    finally:
        gated.command._discard_upcoming()


def test_a_join_waiting_for_its_build_holds_the_chassis_at_rest(harness):
    """a Setlist step whose route is not the first of its run holds the
    chassis at rest while the route's build is in flight, whatever a drivetrain
    command before it left standing, and a cancel of the waiting step stops the
    chassis too."""
    import commands2  # type: ignore[import]
    from tempo.wpi.setlist import _connector_for_testing, _route_for_testing

    harness.place(_Pose(2, 2, 0))
    nudge = commands2.InstantCommand(
        lambda: harness._command(ChassisSpeeds(1.0, 0.0, 0.0)), harness.drive)
    compiled = (Setlist.named("held").drive(_straight()).then(nudge).drive(_onward())
                ._compiled_steps_for_testing())
    run, steps, _ = compiled
    run.mark_start(harness.t)
    assert harness.run_step(compiled, 0, 20.0), "the first route never finished"
    assert harness.run_step(compiled, 1, 1.0), "the drive command never finished"
    assert harness._speeds.vx == 1.0, "the drive command left no command standing"

    join = steps[2]
    route = _route_for_testing(join)
    # on a robot, which never waits for a build, with both helpers busy so the
    # build stays in flight.
    route._waits_for_builds = False
    background = _BusyHelper()
    urgent = _BusyHelper(urgent=True)
    try:
        route.warmup()
        join.initialize()
        assert harness._speeds.vx == 0.0, (
            "the step left the drive command's speed standing while its build ran")
        for _ in range(3):
            harness._command(ChassisSpeeds(1.0, 0.0, 0.0))
            join.execute()
            assert harness._speeds.vx == 0.0, "a loop waiting for the build left the chassis moving"
            assert _connector_for_testing(join) is None, "the join was decided before the build"
            assert route._auto is None, "the route started before its build landed"
        harness._command(ChassisSpeeds(1.0, 0.0, 0.0))
        join.end(True)
        assert harness._speeds.vx == 0.0, (
            "a cancel while waiting for the build left the chassis moving")
    finally:
        urgent.drain()
        background.drain()


@pytest.mark.parametrize("ending", ["cancel", "end_when", "timeout"])
def test_ending_a_moving_build_wait_writes_zero(harness, ending):
    from tempo.wpi.setlist import _route_for_testing
    harness.report_speeds(lambda: ChassisSpeeds(3, 0, 0))
    harness.place(_Pose(2, 2, 0))
    end = [False]
    listing = Setlist.named("moving wait").drive(Composer.start_at(_Pose(2, 2, 0)).limits(5, 1, 1).to(_Point(6, 2)))
    if ending == "end_when":
        listing.end_when(lambda: end[0])
    if ending == "timeout":
        listing.give_up_after(0.03)
    run, steps, _ = listing._compiled_steps_for_testing()
    run.mark_start(harness.t)
    assert run.starts_first_route()
    join = steps[0]
    route = _route_for_testing(join)
    route._waits_for_builds = False
    background = _BusyHelper()
    urgent = _BusyHelper(urgent=True)
    try:
        route.warmup()
        join.initialize()
        assert harness._speeds.vx == pytest.approx(2.98, abs=1e-9)
        harness.t += 0.02
        join.execute()
        assert harness._speeds.vx == pytest.approx(2.96, abs=1e-9)
        assert route._auto is None
        harness.t += 0.02
        end[0] = True
        if ending == "cancel":
            join.end(True)
        else:
            join.execute()
            assert is_done(join)
            assert harness._speeds.vx == 0.0
            join.end(False)
        assert harness._speeds.vx == 0.0
    finally:
        urgent.drain()
        background.drain()



def test_a_mixed_setlist_on_a_neutral_source_keeps_and_adopts_what_it_warms(harness, monkeypatch):
    """a mixed blue and red Setlist whose alliance source answers neutral
    resolves its first route's origin, and a build presets that alliance: the
    runtime a warm-up builds stays consistent, a later warm-up keeps it, and a
    start adopts it rather than building again."""
    import math

    monkeypatch.setattr(Tempo, "_alliance_source", lambda: Alliance.NEUTRAL)
    first = (Composer.start_at(_Pose(1, 2, 0)).origin_alliance(Alliance.BLUE)
             .reset_odometry(True).to(_Point(3.0, 2.0)))
    second = (Composer.start_at(_Pose(17, 18, math.pi)).origin_alliance(Alliance.RED)
              .to(_Point(16.0, 18.0)))
    commands = Setlist.named("mixed neutral").drive(first).drive(second)._compiled_routes_for_testing()
    try:
        for command in commands:
            # on a robot, which never waits for a build.
            command._waits_for_builds = False
            command.warmup()
            warmed = command._warmed_auto
            assert warmed is not None, "the warm-up built no runtime"
            assert warmed.runtime_alliance == Alliance.BLUE
            assert warmed.warm_consistent(), "a build resolved an alliance its runtime rejects"
            for _ in range(3):
                command.warmup()
            assert command._warmed_auto is warmed, "a warm-up rebuilt a consistent runtime"
        start = commands[0]
        warmed = start._warmed_auto
        harness.place(_Pose(1, 2, 0))
        start.initialize()
        assert not start._start_pending, "the start built its runtime again"
        assert start._auto is warmed, "the start did not adopt the warmed runtime"
        start.end(True)
    finally:
        for command in commands:
            command._discard_upcoming()


_SMALL_PACK_TOML = """
[meta]
name = "Small"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"
[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [8.0, 4.0]
[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"""


def test_a_configure_during_a_build_leaves_the_build_on_what_it_started_with(monkeypatch):
    """a configure on the loop while a build runs changes nothing the build
    reads: the build resolves its frame against the pack, and serializes the
    config, the loop had as it started the build, and that pack stays open
    until the build is done although configure replaced it."""
    from tempo import GamePack
    from tempo.config import _ResolvedConfig
    from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints
    from tempo.wpi._route_build import RouteBuild

    from .conftest import _MINIMAL_PACK_TOML, _native_available

    if not _native_available():
        pytest.skip("libtempo_core not built; run: cd rust && cargo build --release")

    def robot(radius_m):
        return _ResolvedConfig(
            replan_settings=ReplanSettings.defaults(),
            constraints=TrajectoryConstraints(4.8, 7.0, 8.1, 0.0, 0.0),
            gains=FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1),
            robot_radius_m=radius_m)

    Tempo.reset_for_testing()
    monkeypatch.setattr(Tempo, "_alliance_source", lambda: Alliance.BLUE)
    try:
        started = GamePack.from_toml(_MINIMAL_PACK_TOML)
        Tempo.use_game_pack_for_testing(started)
        Tempo.configure(robot(0.2))
        # a red route on the blue alliance runs flipped about the pack's center.
        route = (Composer.start_at(_Pose(2, 2, 0)).origin_alliance(Alliance.RED)
                 .to(_Point(4.0, 2.0)))
        gate = threading.Event()
        building = threading.Event()

        def factory():
            building.set()
            gate.wait(10)
            return route._new_runtime_for_testing()

        build = RouteBuild.ahead(factory, Alliance.BLUE, "authored")
        assert building.wait(10), "the build never started"
        Tempo.use_game_pack_for_testing(GamePack.from_toml(_SMALL_PACK_TOML))
        Tempo.configure(robot(0.45))
        assert started._handle, "configure closed the pack a build still reads"
        gate.set()
        warmed = build.settle()
        assert warmed.failure is None, warmed.failure
        try:
            assert warmed.auto.is_flipped
            # about (10, 10), the center of the pack the build started with;
            # about the replacing pack's (8, 4) it would be (14, 6).
            start = warmed.auto._runtime_start_pose()
            assert start.x_m == pytest.approx(18.0)
            assert start.y_m == pytest.approx(18.0)
            assert not started._handle, "the replaced pack outlived the build that read it"
        finally:
            warmed.auto.close()
    finally:
        Tempo.reset_for_testing()


def test_a_second_hold_on_released_inputs_is_refused_and_leaves_the_closed_pack_alone():
    """a second hold on the inputs of a build is refused once that build let
    its pack go, though Tempo replaced the pack meanwhile: the pack is closed
    by the release, and the refused hold leaves nothing that could close it
    again or keep it from closing. Mirrors the Java test."""
    from tempo import GamePack, _build_inputs
    from tempo.config import _ResolvedConfig
    from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints

    from .conftest import _MINIMAL_PACK_TOML, _native_available

    if not _native_available():
        pytest.skip("libtempo_core not built; run: cd rust && cargo build --release")

    def robot(radius_m):
        return _ResolvedConfig(
            replan_settings=ReplanSettings.defaults(),
            constraints=TrajectoryConstraints(4.8, 7.0, 8.1, 0.0, 0.0),
            gains=FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1),
            robot_radius_m=radius_m)

    Tempo.reset_for_testing()
    try:
        started = GamePack.from_toml(_MINIMAL_PACK_TOML)
        Tempo.use_game_pack_for_testing(started)
        Tempo.configure(robot(0.2))
        inputs = _build_inputs.capture()
        running = threading.Event()
        finish = threading.Event()

        def build():
            running.set()
            finish.wait(10)

        original = threading.Thread(target=lambda: inputs.run(build))
        original.start()
        assert running.wait(10), "the build never started"
        Tempo.use_game_pack_for_testing(GamePack.from_toml(_SMALL_PACK_TOML))
        Tempo.configure(robot(0.45))
        assert started._handle, "configure closed the pack a build still reads"
        # a rescue taken while the build runs holds the pack as well.
        rescue = inputs.again()
        # the build ends and lets its pack go before a rescue asks for another hold.
        finish.set()
        original.join(10)
        assert not original.is_alive(), "the build never ended"
        assert started._handle, "the rescue's hold did not keep the pack open"
        with pytest.raises(RuntimeError, match="released"):
            inputs.again()
        rescue.release()
        assert not started._handle, "the last hold let go and the replaced pack stayed open"
        with pytest.raises(RuntimeError, match="released"):
            inputs.again()
        with pytest.raises(RuntimeError, match="released"):
            rescue.again()
    finally:
        Tempo.reset_for_testing()


def test_a_rescue_after_the_only_hold_ended_finds_the_inputs_released():
    from tempo import GamePack, _build_inputs
    from tempo.config import _ResolvedConfig
    from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints

    from .conftest import _MINIMAL_PACK_TOML, _native_available

    if not _native_available():
        pytest.skip("libtempo_core not built; run: cd rust && cargo build --release")

    config = _ResolvedConfig(
        replan_settings=ReplanSettings.defaults(),
        constraints=TrajectoryConstraints(4.8, 7.0, 8.1, 0.0, 0.0),
        gains=FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1),
        robot_radius_m=0.2)
    Tempo.reset_for_testing()
    try:
        started = GamePack.from_toml(_MINIMAL_PACK_TOML)
        Tempo.use_game_pack_for_testing(started)
        Tempo.configure(config)
        inputs = _build_inputs.capture()
        Tempo.use_game_pack_for_testing(GamePack.from_toml(_SMALL_PACK_TOML))
        Tempo.configure(config)
        assert started._handle
        inputs.run(lambda: None)
        assert not started._handle
        with pytest.raises(RuntimeError, match="released"):
            inputs.again()
    finally:
        Tempo.reset_for_testing()
