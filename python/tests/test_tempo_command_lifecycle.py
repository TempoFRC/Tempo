"""TempoCommand driving a real core runtime under a real robotpy stack.

the stall-parity suite stubs the runtime and the publishers to pin event
ordering. This one keeps both real: a route on the minimal pack, the core
sequencer behind it, and the default NetworkTables instance, so that the
adapter's lifecycle (publish, tick, close, warm) is exercised the way a robot
program exercises it.
"""

from __future__ import annotations

import gc
import math
import time

import pytest

# the robotpy stack is optional; CI installs pytest only. These tests import it at
# module scope, so collection must skip rather than error when it is absent.
pytest.importorskip("commands2")
pytest.importorskip("ntcore")

import commands2  # type: ignore[import]
from ntcore import NetworkTableInstance  # type: ignore[import]
from ._robotpy import Pose2d as WpiPose2d, Rotation2d

from tempo.alliance import Alliance
from tempo.composer import Composer
from tempo._geometry import _Point, _Pose
from tempo.wpi.tempo_command import TempoCommand

from .conftest import requires_native
from ._robotpy import call, is_done  # noqa: E402

START = _Pose(5.0, 10.0, 0.0)


def _route():
    return (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
            .to(_Point(10.0, 10.0)))


class _Drive:
    """a drivetrain stand-in that records what the adapter asked of it."""

    def __init__(self) -> None:
        self.pose = WpiPose2d(START.x_m, START.y_m, Rotation2d(0.0))
        self.commands = []
        self.resets = []

    def get_pose(self):
        return self.pose

    def set_pose(self, pose) -> None:
        self.resets.append(pose)
        self.pose = pose

    def run(self, speeds) -> None:
        self.commands.append(speeds)


def _command(route_factory=_route, drive=None, clock=None):
    drive = drive or _Drive()
    command = TempoCommand(
        commands2.Subsystem(),
        drive.get_pose,
        drive.set_pose,
        drive.run,
        lambda: route_factory()._new_runtime_for_testing(),
        _clock=clock,
    )
    return command, drive


def _topic_exists(name: str) -> bool:
    return call(call(NetworkTableInstance, "getDefault"), "getTopic", name).exists()


@requires_native
def test_initialize_and_execute_publish_nothing_to_networktables(minimal_pack):
    """with no logging applied a route command publishes no topic."""
    command, _ = _command()
    try:
        command.initialize()
        for _ in range(3):
            command.execute()
        for name in ("Tempo/StartPose", "Tempo/Setpoint", "Tempo/PlannedPath",
                     "Tempo/PlannedPathAhead", "Tempo/TickTime"):
            assert not _topic_exists(name), name
    finally:
        command.end(True)


@requires_native
def test_a_refused_tick_stops_the_chassis_and_ends_the_auto(minimal_pack, capsys):
    command, drive = _command()
    command.initialize()
    rt = None
    live = 0
    try:
        for _ in range(10):
            command.execute()
        moving = drive.commands[-1]
        assert (moving.vx, moving.vy) != (0.0, 0.0), "the leg must be driving"

        rt = command._auto._native_rt
        live = rt._ptr
        rt._ptr = 0
        command.execute()
        # the fault tick commands rest, not the previous tick's velocity.
        stopped = drive.commands[-1]
        assert (stopped.vx, stopped.vy, stopped.omega) == (0.0, 0.0, 0.0)
        assert is_done(command), "a faulted run is over"
        err = capsys.readouterr().err
        assert "[Tempo] auto tick failed: " in err
        assert "; commanding zero and ending this route" in err
        # later ticks stay at rest and are not forwarded to the core.
        before = len(drive.commands)
        command.execute()
        assert len(drive.commands) == before
    finally:
        if rt is not None:
            rt._ptr = live
        command.end(True)
    from tempo.tempo_auto import TempoAuto
    assert command._auto.phase is TempoAuto.Phase.CANCELLED


@requires_native
def test_a_raising_custom_controller_stops_the_chassis_and_ends_the_auto(
        minimal_pack, capsys):
    """a custom controller that returns a non-finite command raises inside the
    tick. The run ends at rest as it does for a refused tick, since an
    exception out of execute() takes the robot program down mid-match."""
    from tempo import Control, PathFollower
    from tempo.tempo_auto import TempoAuto
    from tempo._geometry import _Speeds

    class Diverging(PathFollower):
        def __init__(self):
            self.ticks = 0
            self.ended = []

        def compute(self, ctx):
            self.ticks += 1
            if self.ticks > 5:
                return _Speeds(math.nan, 0.0, 0.0)
            return ctx.suggested

        def end(self, interrupted):
            self.ended.append(interrupted)

    follower = Diverging()
    command, drive = _command(lambda: (
        Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
        .control(Control.custom(follower)).to(_Point(10.0, 10.0))))
    command.initialize()
    try:
        for _ in range(5):
            command.execute()
        moving = drive.commands[-1]
        assert (moving.vx, moving.vy) != (0.0, 0.0), "the leg must be driving"

        command.execute()
        stopped = drive.commands[-1]
        assert (stopped.vx, stopped.vy, stopped.omega) == (0.0, 0.0, 0.0)
        assert is_done(command), "a faulted run is over"
        assert ("[Tempo] auto tick failed: custom controller failed: ValueError"
                in capsys.readouterr().err)
        assert follower.ended == [True], "the controller is ended once"
    finally:
        command.end(True)
    assert command._auto.phase is TempoAuto.Phase.CANCELLED


@requires_native
def test_a_raising_end_when_ends_the_command_and_reaches_the_caller(minimal_pack):
    """when an end_when predicate raises, execute() ends the command, stops
    the chassis, and rethrows the error, as Java's TempoCommand does."""
    from tempo.tempo_auto import TempoAuto

    class SensorUnplugged(Exception):
        pass

    broken = [False]

    def beam_break():
        if broken[0]:
            raise SensorUnplugged("beam break read failed")
        return False

    command, drive = _command(lambda: (
        Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
        .to(_Point(10.0, 10.0)).end_when(beam_break)))
    command.initialize()
    try:
        for _ in range(5):
            command.execute()
        moving = drive.commands[-1]
        assert (moving.vx, moving.vy) != (0.0, 0.0), "the leg must be driving"

        broken[0] = True
        with pytest.raises(SensorUnplugged, match="beam break read failed"):
            command.execute()
        stopped = drive.commands[-1]
        assert (stopped.vx, stopped.vy, stopped.omega) == (0.0, 0.0, 0.0)
        assert not command._faulted, "a predicate that raised is not a tick fault"
        assert command._route_done, "the command ended its route"
    finally:
        command.end(True)
    assert command._auto.phase is TempoAuto.Phase.CANCELLED


@requires_native
def test_a_controller_end_that_raises_on_arrival_ends_the_command_quietly(minimal_pack):
    """the last leg's arrival ends its custom controller outside the tick. An
    end() that raises there latches the reason, and execute() returns: the
    run finishes as arrived, and the command ends and stops the chassis."""
    from tempo import Control, PathFollower

    class FailingEnd(PathFollower):
        def __init__(self):
            self.ended = []

        def compute(self, ctx):
            return ctx.suggested

        def end(self, interrupted):
            self.ended.append(interrupted)
            raise ValueError("cleanup failed")

    follower = FailingEnd()
    loops = iter(range(10_000))
    command, drive = _command(lambda: (
        Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
        .control(Control.custom(follower)).to(_Point(10.0, 10.0))),
        clock=lambda: next(loops) * 0.02)
    command.initialize()
    try:
        for _ in range(3):
            command.execute()
        drive.pose = WpiPose2d(10.0, 10.0, Rotation2d(0.0))
        command.execute()
        assert follower.ended == [False], "the arrival ends the controller"
        for _ in range(200):
            if is_done(command):
                break
            command.execute()
        assert is_done(command), "an arrived run is over"
        reason = command._auto._fault_reason()
        assert reason is not None and reason.startswith("custom controller cleanup failed")
    finally:
        command.end(False)
    stopped = drive.commands[-1]
    assert (stopped.vx, stopped.vy, stopped.omega) == (0.0, 0.0, 0.0)
    assert not command._run_failed(), "the drive arrived"


def _drain_background() -> None:
    """return once the background helper has passed everything queued, so the
    runtimes it frees off the loop are freed."""
    from tempo import _background
    deadline = time.monotonic() + 10.0
    for _ in range(2):
        after = _background.submit(lambda: True)
        while not after.done() and time.monotonic() < deadline:
            time.sleep(0.001)
        assert after.done(), "the background helper never drained"


@requires_native
def test_every_run_frees_its_core_runtime(minimal_pack, monkeypatch):
    """three scheduled runs are three native runtimes; each is freed when its
    run ends, not when the process exits."""
    from tempo import _native as native_module

    # runtimes that earlier tests left in reference cycles, such as a route and
    # its one-route auto, are freed first, so the count is this test's alone.
    gc.collect()
    _drain_background()
    real_free = native_module._lib.tempo_auto_free
    freed = []

    def counting_free(ptr):
        freed.append(ptr)
        return real_free(ptr)

    monkeypatch.setattr(native_module._lib, "tempo_auto_free", counting_free)

    command, _ = _command()
    for _ in range(3):
        command.initialize()
        command.execute()
        command.end(False)
    # each run's runtime is freed on the background helper.
    _drain_background()
    assert len(freed) == 3, f"tempo_auto_free calls: {len(freed)}"
    # the finished runtime is still answerable for a post-match report.
    assert command._auto.progress(0.0).of == 1


@requires_native
def test_reinitialize_without_end_frees_the_previous_runtime(minimal_pack, monkeypatch):
    """initialize() re-entered without end() releases the run it replaces."""
    from tempo import _native as native_module

    # runtimes that earlier tests left in reference cycles, such as a route and
    # its one-route auto, are freed first, so the count is this test's alone.
    gc.collect()
    _drain_background()
    real_free = native_module._lib.tempo_auto_free
    freed = []

    def counting_free(ptr):
        freed.append(ptr)
        return real_free(ptr)

    monkeypatch.setattr(native_module._lib, "tempo_auto_free", counting_free)

    command, _ = _command()
    command.initialize()
    command.execute()
    first = command._auto
    command.initialize()
    try:
        _drain_background()
        assert len(freed) == 1, f"tempo_auto_free calls: {len(freed)}"
        assert first._closed and command._auto is not first
    finally:
        command.end(True)
    _drain_background()
    assert len(freed) == 2


@requires_native
def test_a_dropped_runtime_frees_itself(minimal_pack, monkeypatch):
    from tempo import _native as native_module

    # runtimes that earlier tests left in reference cycles, such as a route and
    # its one-route auto, are freed first, so the count is this test's alone.
    gc.collect()
    _drain_background()
    real_free = native_module._lib.tempo_auto_free
    freed = []

    def counting_free(ptr):
        freed.append(ptr)
        return real_free(ptr)

    monkeypatch.setattr(native_module._lib, "tempo_auto_free", counting_free)

    auto = _route()._new_runtime_for_testing()
    auto.tick(START, 0.0)
    del auto
    gc.collect()
    assert len(freed) == 1


@requires_native
def test_the_planned_path_is_sampled_only_when_the_plan_changes(minimal_pack, monkeypatch):
    """the path consumer hears the plan on the first tick and then only when
    the plan key moves; a steady leg does not resample 250 poses across the
    FFI on every 20 ms loop, and with no path consumer none are sampled."""
    from tempo import _native as native_module
    from tempo.logging import TempoLogging

    real = native_module._lib.tempo_auto_planned_poses
    calls = []

    def counting(ptr, count, buf):
        calls.append(count)
        return real(ptr, count, buf)

    monkeypatch.setattr(native_module._lib, "tempo_auto_planned_poses", counting)

    paths = []
    for logged in (False, True):
        calls.clear()
        if logged:
            TempoLogging.path(paths.append).apply()
        command, drive = _command()
        pose_reads = []
        real_get_pose = drive.get_pose
        command._pose_getter = lambda: (pose_reads.append(1), real_get_pose())[1]
        command.initialize()
        try:
            for _ in range(50):
                command.execute()
            assert command._auto.replans() == 0, "a steady leg must not have replanned"
            # tick 1 hands the polyline over, and no tick after it does while
            # the plan key stands.
            assert len(calls) == (1 if logged else 0), f"samples over 50 ticks: {len(calls)}"
            assert len(pose_reads) == 50, "one pose read per tick"
        finally:
            command.end(True)
            TempoLogging.off()
    assert len(paths) == 1 and len(paths[0]) == 250


@requires_native
def test_a_skipped_leg_is_announced_once(tempo_pack, capsys):
    """a leg the planner cannot route reaches the console exactly once, so a
    route that did less than it was told leaves evidence."""
    from .test_skipped_legs import START as DOOMED_START, doomed_route

    recover = commands2.cmd.none()
    drive = _Drive()
    drive.pose = WpiPose2d(DOOMED_START.x_m, DOOMED_START.y_m, Rotation2d(0.0))
    command, _ = _command(lambda: doomed_route(recover), drive)
    command.initialize()
    try:
        for _ in range(40):
            command.execute()
        assert command._auto.skipped_segments() == 1
        err = capsys.readouterr().err
        assert err.count("has no plannable route") == 1, err
        assert "leg 1 (target 10.0, 4.03)" in err, err
    finally:
        command.end(True)


def _count_runtime_builds(monkeypatch):
    from tempo import _native as native_module

    real_new = native_module._lib.tempo_auto_new_v2
    builds = []

    def counting(*args):
        builds.append(1)
        return real_new(*args)

    monkeypatch.setattr(native_module._lib, "tempo_auto_new_v2", counting)
    return builds


@requires_native
def test_a_warmed_run_takes_no_first_plan_on_enable(minimal_pack, monkeypatch):
    """warmup() while disabled builds the runtime and its first plan; the run
    that follows adopts it, so initialize() and the first execute() build
    nothing and plan nothing."""
    builds = _count_runtime_builds(monkeypatch)
    drive = _Drive()
    command = TempoCommand(
        commands2.Subsystem(), drive.get_pose, drive.set_pose, drive.run,
        lambda: _route()._new_runtime_for_testing(), "force_reset")

    command.warmup()
    command._settle_warmup_for_testing()
    assert len(builds) == 1
    assert command._warmed_auto._planned_poses(2), "the first plan is taken while disabled"
    command.warmup()
    command._settle_warmup_for_testing()
    assert len(builds) == 1, "a consistent warm runtime is kept"

    command.initialize()
    try:
        command.execute()
        assert len(builds) == 1, "the run adopted the warm runtime"
        assert command._adopted_warm
        assert drive.resets, "force_reset still seeds odometry at initialize"
        assert command._auto.phase is not None
    finally:
        command.end(True)


@requires_native
def test_a_later_warmup_takes_the_first_plan_once_the_junctions_land(minimal_pack):
    """a robot runtime negotiates its route's junctions on a worker, so the
    warmup that builds it may warm nothing yet: a warmup after the negotiation
    lands takes the first plan, and a warmed runtime keeps it. Mirrors the
    Java ``aLaterWarmupTakesTheFirstPlanOnceTheJunctionsLand``."""
    import time

    def runtime():
        auto = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
                .reset_odometry(True)
                .to(_Point(10.0, 10.0)).limits(2.0, 2.0, 3.0)
                .to(_Point(13.0, 12.0)))._new_runtime_for_testing()
        auto._robot_planning(0.0)
        return auto

    drive = _Drive()
    command = TempoCommand(
        commands2.Subsystem(), drive.get_pose, drive.set_pose, drive.run, runtime)
    deadline = time.monotonic() + 30.0
    built = None
    while time.monotonic() < deadline:
        command.warmup()
        built = command._warmed_auto
        if built is not None and built._planned_poses(2):
            break
        time.sleep(0.001)
    assert built is not None, "the warmup built no runtime"
    assert built._planned_poses(2), "no warmup took the first plan"
    for _ in range(4):
        command.warmup()
    assert command._warmed_auto is built, "a warmup rebuilt a runtime it had"
    assert built._planned_poses(2), "a warmup dropped the first plan"


@requires_native
def test_a_warm_runtime_for_a_stale_alliance_is_discarded(minimal_pack, monkeypatch):
    from tempo.tempo_facade import Tempo

    live = [Alliance.BLUE]
    Tempo._alliance_source_for_testing(lambda: live[0])
    builds = _count_runtime_builds(monkeypatch)

    def blue_route():
        return (Composer.start_at(START).origin_alliance(Alliance.BLUE)
                .to(_Point(10.0, 10.0))._new_runtime_for_testing())

    drive = _Drive()
    command = TempoCommand(
        commands2.Subsystem(), drive.get_pose, drive.set_pose, drive.run,
        blue_route, "force_reset")
    command.warmup()
    command._settle_warmup_for_testing()
    assert len(builds) == 1
    live[0] = Alliance.RED
    assert not command._warmed_auto.warm_consistent()
    command.initialize()
    try:
        assert len(builds) == 2, "a stale warm runtime is rebuilt, never driven"
        assert not command._adopted_warm
        assert command._auto.runtime_alliance is Alliance.RED
    finally:
        command.end(True)


def _blue_route():
    return (Composer.start_at(START).origin_alliance(Alliance.BLUE)
            .to(_Point(10.0, 10.0))._new_runtime_for_testing())


def _warm_until(command, done, timeout_s=10.0):
    """warm ``command`` as a disabled loop does, its builds on the helpers,
    until ``done()``."""
    deadline = time.monotonic() + timeout_s
    while not done():
        assert time.monotonic() < deadline, "the warm-up never got there"
        command.warmup()
        time.sleep(0.005)


def _spare_command(monkeypatch, live):
    from tempo.tempo_facade import Tempo
    from tempo.wpi import tempo_command as module

    monkeypatch.setattr(module, "SPARE_AFTER_S", 0.0)
    Tempo._alliance_source_for_testing(lambda: live[0])
    drive = _Drive()
    command = TempoCommand(
        commands2.Subsystem(), drive.get_pose, drive.set_pose, drive.run,
        _blue_route, "force_reset")
    command._waits_for_builds = False
    # a Setlist's route command, whose factory builds one frozen route
    command._fixed_route = True
    return command


@requires_native
def test_an_alliance_change_swaps_in_the_runtime_built_for_it(minimal_pack, monkeypatch,
                                                               capsys):
    """once its plans have landed, a warmed route builds a runtime for the
    opposite alliance; a change to that alliance swaps it in and builds
    nothing, and the change back swaps the first one in again. Each swapped-in
    runtime reports itself not warmed until its plans stand, as a rebuilt one
    does."""
    live = [Alliance.BLUE]
    command = _spare_command(monkeypatch, live)
    _warm_until(command, lambda: command._spare is not None)
    first = command._ready_auto
    spare = command._spare[0]
    assert spare.runtime_alliance is Alliance.RED
    assert first.runtime_alliance is Alliance.BLUE
    builds = _count_runtime_builds(monkeypatch)
    capsys.readouterr()

    live[0] = Alliance.RED
    command.warmup()
    assert command._build is not None and command._ready_auto is None
    assert command._spare[0] is first
    assert command.warm_progress() == (0, 0, False), "reported as a rebuilt route is"
    assert "[Tempo] warm runtime discarded: resolved alliance changed" in capsys.readouterr().err
    _warm_until(command, lambda: command.warm_progress().ready)
    assert command._ready_auto is spare
    assert not builds, "the change built no runtime"

    live[0] = Alliance.BLUE
    command.warmup()
    assert command.warm_progress() == (0, 0, False)
    _warm_until(command, lambda: command.warm_progress().ready)
    assert command._ready_auto is first
    command.initialize()
    try:
        assert not builds
        assert command._adopted_warm
        assert command._auto is first
        assert command._spare is None, "a run releases the spare"
    finally:
        command.end(True)


def _config(max_velocity):
    from tempo.config import (
        RobotFootprint, TempoConfig, MecanumConfigs,
        LimitsConfigs,
    )
    return (TempoConfig().with_mecanum(MecanumConfigs())
            .with_footprint(RobotFootprint.circle(0.46))
            .with_limits(LimitsConfigs().max_velocity(max_velocity).max_acceleration(6.0))
            )._resolved()


@requires_native
def test_a_spare_built_under_other_planning_values_is_not_swapped_in(minimal_pack,
                                                                    monkeypatch):
    """a config that plans differently, set after the spare was built, makes
    the alliance change build the route again under it."""
    from tempo.tempo_facade import Tempo

    monkeypatch.setattr(Tempo, "_active_config", _config(4.0))
    live = [Alliance.BLUE]
    command = _spare_command(monkeypatch, live)
    _warm_until(command, lambda: command._spare is not None)
    spare = command._spare[0]
    slower = _config(2.0)
    monkeypatch.setattr(Tempo, "_active_config", slower)
    builds = _count_runtime_builds(monkeypatch)
    live[0] = Alliance.RED
    command.warmup()
    assert command._ready_auto is not spare
    assert spare not in [kept for kept in (command._spare or ())]
    _warm_until(command, lambda: command._ready_auto is not None)
    assert len(builds) == 1, "the route was built again for the new alliance"
    assert command._ready_auto.runtime_alliance is Alliance.RED
    assert command._ready_auto._built_config is slower
    command._drop_warmup()


@requires_native
def test_a_route_command_of_a_team_factory_builds_no_spare(minimal_pack, monkeypatch):
    """a factory robot code wrote may build another route on each call, so
    its runtime is never built ahead for an alliance."""
    live = [Alliance.BLUE]
    command = _spare_command(monkeypatch, live)
    command._fixed_route = False
    _warm_until(command, lambda: command.warm_progress().ready)
    for _ in range(5):
        command.warmup()
        time.sleep(0.005)
    assert command._spare is None and command._spare_build is None
    command._drop_warmup()


@requires_native
def test_a_route_of_a_fixed_alliance_builds_its_spare_once(minimal_pack, monkeypatch):
    """a runtime that resolves no alliance source ignores the alliance a
    build presets; the spare it builds is closed, and none is built again."""
    live = [Alliance.BLUE]
    command = _spare_command(monkeypatch, live)

    def fixed():
        auto = _blue_route()
        auto._runtime_alliance_supplier = None
        return auto
    command._runtime_factory = fixed
    _warm_until(command, lambda: command._spare_failed)
    builds = _count_runtime_builds(monkeypatch)
    for _ in range(20):
        command.warmup()
        time.sleep(0.005)
    assert not builds and command._spare is None
    command._drop_warmup()


@requires_native
def test_a_loop_hands_over_one_build_at_a_time(minimal_pack, monkeypatch):
    """a route whose warm-up finds another route's build still making its
    runtime hands its own over on a later warm-up."""
    import threading

    from tempo.wpi import _route_build

    release = threading.Event()

    def held():
        release.wait(5.0)
        return _blue_route()

    drive = _Drive()
    first = TempoCommand(commands2.Subsystem(), drive.get_pose, drive.set_pose,
                         drive.run, held, "force_reset")
    second = TempoCommand(commands2.Subsystem(), drive.get_pose, drive.set_pose,
                          drive.run, _blue_route, "force_reset")
    for command in (first, second):
        command._waits_for_builds = False
    try:
        first.warmup()
        second.warmup()
        assert first._build is not None
        assert second._build is None, "a second build was handed over beside the first"
        assert _route_build.constructing()
    finally:
        release.set()
    _warm_until(second, lambda: second._build is not None)
    _warm_until(first, lambda: first.warm_progress().ready)
    _warm_until(second, lambda: second.warm_progress().ready)
    assert not _route_build.constructing()
    first._drop_warmup()
    second._drop_warmup()


@requires_native
def test_a_discarded_queued_build_is_no_longer_counted(minimal_pack, monkeypatch):
    from tempo import _background
    from tempo.wpi import _route_build
    from tempo.wpi._route_build import RouteBuild

    monkeypatch.setattr(_background, "submit", lambda work: _background.Task(work))
    build = RouteBuild.unplanned(_blue_route, Alliance.BLUE, "force_reset")
    assert _route_build.constructing()
    build.discard()
    assert not _route_build.constructing()


@requires_native
def test_a_build_held_for_room_between_loops_leaves_a_loop_free_to_hand_one_over(
        minimal_pack, monkeypatch):
    """a rebuild waiting for room runs no Python yet, so a loop's own build goes
    ahead of it; asked for its plans, it counts again."""
    from tempo import _background
    from tempo.wpi import _route_build
    from tempo.wpi._route_build import RouteBuild

    monkeypatch.setattr(_background, "submit_between_loops",
                        lambda work, deferrable: _background.Task(work))
    build = RouteBuild.unplanned(_blue_route, Alliance.BLUE, "force_reset", True)
    assert not _route_build.constructing()
    build.ask_for_plans()
    assert _route_build.constructing()
    build.discard()
    assert not _route_build.constructing()


@requires_native
def test_a_build_that_fails_before_it_starts_is_no_longer_counted(minimal_pack,
                                                                  monkeypatch):
    from tempo import _background
    from tempo.wpi import _route_build
    from tempo.wpi._route_build import RouteBuild

    tasks = []
    monkeypatch.setattr(_background, "submit",
                        lambda work: tasks.append(_background.Task(work)) or tasks[-1])
    RouteBuild.unplanned(_blue_route, Alliance.BLUE, "force_reset")
    job = tasks[0]._work

    def refused(work):
        raise RuntimeError("the build inputs were released")
    import types
    job.inputs.release()
    job.inputs = types.SimpleNamespace(run=refused)
    tasks[0]._run()
    assert tasks[0].done()
    assert not _route_build.constructing()


@requires_native
def test_dropping_the_warm_up_releases_the_spare(minimal_pack, monkeypatch):
    live = [Alliance.BLUE]
    command = _spare_command(monkeypatch, live)
    _warm_until(command, lambda: command._spare is not None)
    spare = command._spare[0]
    command._drop_warmup()
    assert command._spare is None and command._ready_auto is None
    deadline = time.monotonic() + 5.0
    while not spare._closed:
        assert time.monotonic() < deadline, "the spare was never closed"
        time.sleep(0.005)


@requires_native
def test_a_route_with_no_alliance_builds_no_spare(minimal_pack, monkeypatch):
    live = [Alliance.NEUTRAL]
    command = _spare_command(monkeypatch, live)
    _warm_until(command, lambda: command.warm_progress().ready)
    for _ in range(5):
        command.warmup()
        time.sleep(0.005)
    assert command._spare is None and command._spare_build is None
    command._drop_warmup()


@requires_native
def test_a_changed_live_gain_reaches_the_running_auto(minimal_pack, monkeypatch):
    from tempo import _live_config
    from tempo.config import (
        RobotFootprint, TempoConfig, MecanumConfigs, LimitsConfigs,
    )
    from tempo.tempo_facade import Tempo
    from tempo.types import PIDConstants
    from tempo import _native as native_module

    applied = []
    real_apply = native_module._lib.tempo_auto_apply_gains

    def recording(ptr, *gains):
        applied.append(gains)
        return real_apply(ptr, *gains)

    monkeypatch.setattr(native_module._lib, "tempo_auto_apply_gains", recording)
    translation = [PIDConstants(8.0)]
    Tempo._active_config = (
        TempoConfig().with_mecanum(MecanumConfigs())
        .with_footprint(RobotFootprint.circle(0.46))
        .with_limits(LimitsConfigs().max_velocity(5.0).max_acceleration(6.0))
        .with_tunable_pid(lambda: translation[0], lambda: PIDConstants(6.0)))._resolved()

    command, _ = _command()
    command.initialize()
    try:
        assert not applied, "a run starts on the gains its route was built with"
        translation[0] = PIDConstants(9.0, 0.5, 0.25)
        _live_config._reset_for_testing()
        command.execute()
        assert applied and applied[-1] == (9.0, 0.5, 0.25, 6.0, 0.0, 0.0)
        assert len(applied) == 1
        command.execute()
        assert len(applied) == 1, "an unchanged gain is applied once"
    finally:
        command.end(True)
        _live_config._reset_for_testing()


def test_a_route_command_records_the_speeds_it_sends_as_the_drivetrain_would_read_them():
    """a route command hands the drivetrain the WPILib form of the core's
    command and records the core's own speeds; the drivetrain gets the same
    object, and the record equals what reading that object back gives, NaN
    and -0.0 included."""
    from tempo._geometry import _Speeds, out_speeds
    from tempo.wpi._drive_output import DriveOutput

    for speeds in (_Speeds(1.25, -0.0, 0.1 + 0.2), _Speeds(math.nan, 1e308, -3.5)):
        command = out_speeds(speeds)
        got = []
        sent, called = DriveOutput(got.append), DriveOutput(got.append)
        sent.send(command, speeds)
        called(command)
        assert got == [command, command]
        assert repr(tuple(vars(sent.last).values())) == repr(tuple(vars(called.last).values()))
