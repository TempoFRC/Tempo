"""a route command off the loop's way: a warmed route is compared with values
that have held on a helper thread, and a start takes in a config already built."""

from __future__ import annotations

import threading
import time

import pytest

pytest.importorskip("commands2")

import commands2  # type: ignore[import]  # noqa: E402

from tempo import _background, _live_config  # noqa: E402
from tempo.alliance import Alliance  # noqa: E402
from tempo.composer import Composer  # noqa: E402
from tempo.config import LimitsConfigs, TerrainConfigs  # noqa: E402
from tempo.tempo_auto import TempoAuto  # noqa: E402
from tempo.tempo_facade import Tempo  # noqa: E402
from tempo._geometry import _Point, _Pose  # noqa: E402
from tempo.wpi import _warm_selection  # noqa: E402
from tempo.wpi.tempo_command import TempoCommand  # noqa: E402

from ._robotpy import kraken_x60_foc  # noqa: E402
from ._tunable_settings import Entry, Parts  # noqa: E402
from .conftest import requires_native  # noqa: E402
from .test_live_tuning_wpi import _Robot  # noqa: E402

pytestmark = requires_native

START = _Pose(2.0, 10.0, 0.0)


@pytest.fixture(autouse=True)
def _off_the_loop(monkeypatch):
    monkeypatch.setattr(_background, "loop_waits", lambda: False)
    Tempo._alliance_source_for_testing(lambda: Alliance.BLUE)
    _warm_selection._reset_for_testing()
    yield
    task = _live_config._rebuilding
    if task is not None:
        task._finished.wait(10.0)
    _live_config._reset_for_testing()


def _command(robot) -> TempoCommand:
    route = Composer.start_at(START).origin_alliance(Alliance.NEUTRAL).to(_Point(18.0, 10.0))
    return TempoCommand(commands2.Subsystem(), robot.pose, robot.reset, robot.drive,
                        route._new_runtime_for_testing, "force_reset", _clock=lambda: robot.t)


def _until(check, what: str, step=lambda: None) -> None:
    deadline = time.monotonic() + 15.0
    while time.monotonic() < deadline:
        step()
        if check():
            return
        time.sleep(0.002)
    raise AssertionError(f"timed out waiting for {what}")


def _warmed(command):
    _until(lambda: command._ready_auto is not None and command._warm_planned,
           "the warmed route", command.warmup)
    return command._ready_auto


def _poll_loop(command, robot) -> None:
    robot.t += 0.25
    command.warmup()


def _config(**given):
    parts = Parts(kraken_x60_foc(1))
    if "speed" in given:
        parts.limits = LimitsConfigs().max_velocity(given["speed"].get)
    if "cap" in given:
        parts.terrain = TerrainConfigs().default_cap(given["cap"].get)
    return parts.config()._resolved()


def _adoptions(monkeypatch) -> list:
    """the thread of each comparison of a warmed route with the active config."""
    threads = []
    real = TempoCommand._adoptable

    def recorded(self, warmed):
        threads.append(threading.current_thread())
        return real(self, warmed)

    monkeypatch.setattr(TempoCommand, "_adoptable", recorded)
    return threads


def test_a_value_that_held_is_compared_on_a_helper_and_builds_the_route_again(
        minimal_pack, monkeypatch):
    speed = Entry(3.0)
    Tempo._active_config = _config(speed=speed)
    robot = _Robot()
    command = _command(robot)
    warmed = _warmed(command)
    threads = _adoptions(monkeypatch)
    speed.value = 2.5

    def step():
        _poll_loop(command, robot)

    _until(lambda: command._ready_auto is not None and command._ready_auto is not warmed
           and command._ready_auto._built_config.constraints.max_velocity_mps == 2.5,
           "the route built again", step)
    assert threads, "the route was compared"
    assert threading.current_thread() not in threads
    command._drop_warmup()


def test_a_value_that_keeps_moving_keeps_the_warmed_route(minimal_pack, monkeypatch):
    speed = Entry(3.0)
    Tempo._active_config = _config(speed=speed)
    robot = _Robot()
    command = _command(robot)
    warmed = _warmed(command)
    threads = _adoptions(monkeypatch)
    for step in range(12):
        speed.value = 2.0 + 0.05 * step
        before = Tempo._active_config
        _poll_loop(command, robot)
        _until(lambda: Tempo._active_config is not before, "the new config",
               lambda: _live_config.land())
        robot.t += 0.25
        command.warmup()
        assert command._ready_auto is warmed
    assert threading.current_thread() not in threads
    command._drop_warmup()


def test_a_held_value_no_route_reads_keeps_the_warmed_route(minimal_pack):
    cap = Entry(2.0)
    Tempo._active_config = _config(cap=cap)
    robot = _Robot()
    command = _command(robot)
    warmed = _warmed(command)
    cap.value = 1.5

    def step():
        _poll_loop(command, robot)

    _until(lambda: warmed._built_config is Tempo.config()
           and Tempo.config().terrain.default_cap_mps == 1.5, "the comparison", step)
    for _ in range(4):
        step()
    assert command._ready_auto is warmed, "a route that crosses no terrain plans the same"
    command._drop_warmup()


def test_a_comparison_of_a_config_replaced_meanwhile_counts_for_nothing(minimal_pack):
    speed = Entry(3.0)
    Tempo._active_config = _config(speed=speed)
    robot = _Robot()
    command = _command(robot)
    warmed = _warmed(command)
    speed.value = 2.5
    _until(lambda: Tempo.config().constraints.max_velocity_mps == 2.5, "the new config",
           lambda: _poll_loop(command, robot))
    speed.value = 2.2
    _until(lambda: command._ready_auto is not None and command._ready_auto is not warmed
           and command._ready_auto._built_config.constraints.max_velocity_mps == 2.2,
           "the route built for the newest value", lambda: _poll_loop(command, robot))
    command._drop_warmup()


def _route_writes(monkeypatch) -> list:
    """the thread of each route written under a config to compare it."""
    threads = []
    real = TempoAuto._builds_as

    def recorded(self, warmed):
        threads.append(threading.current_thread())
        return real(self, warmed)

    monkeypatch.setattr(TempoAuto, "_builds_as", recorded)
    return threads


def test_a_start_with_no_comparison_ready_runs_the_warmed_route_as_built(
        minimal_pack, monkeypatch):
    speed = Entry(3.0)
    Tempo._active_config = _config(speed=speed)
    robot = _Robot()
    command = _command(robot)
    warmed = _warmed(command)
    speed.value = 2.0
    robot.t += 0.25
    _live_config.poll(robot.t)
    assert _live_config._rebuilding._finished.wait(5.0)
    written = _route_writes(monkeypatch)
    factory, made = command._runtime_factory, []
    command._runtime_factory = lambda: made.append(1) or factory()

    command.initialize()
    try:
        assert Tempo.config().constraints.max_velocity_mps == 2.0, "the finished config lands"
        assert command._auto is warmed, "the start does not wait"
        assert warmed._built_config.constraints.max_velocity_mps == 3.0
        assert not written and not made, "the loop writes no route to decide"
    finally:
        command.end(True)
    following = _command(robot)
    following.initialize()
    try:
        _until(lambda: following._auto is not None, "the next run", following.execute)
        assert following._auto._built_config.constraints.max_velocity_mps == 2.0
    finally:
        following.end(True)


def test_a_start_during_a_rebuild_runs_on_the_active_config(minimal_pack):
    speed = Entry(3.0)
    Tempo._active_config = _config(speed=speed)
    robot = _Robot()
    command = _command(robot)
    warmed = _warmed(command)
    recipe = _live_config.recipe_of(Tempo._active_config)
    rebuild, opened = recipe._rebuild, threading.Event()

    def held(answers):
        assert opened.wait(10.0)
        return rebuild(answers)

    recipe._rebuild = held
    speed.value = 2.0
    robot.t += 0.25
    _live_config.poll(robot.t)
    command.initialize()
    try:
        assert command._auto is warmed
        assert Tempo.config().constraints.max_velocity_mps == 3.0
    finally:
        opened.set()
        command.end(True)


def test_a_route_already_found_different_is_built_again_before_it_runs(minimal_pack):
    speed = Entry(3.0)
    Tempo._active_config = _config(speed=speed)
    robot = _Robot()
    command = _command(robot)
    warmed = _warmed(command)
    speed.value = 2.0
    robot.t += 0.25
    _live_config.poll(robot.t)
    _until(lambda: Tempo.config().constraints.max_velocity_mps == 2.0, "the new config",
           _live_config.land)
    command.warmup()
    held = command._comparison
    assert held is not None and held[0] is warmed
    assert held[2]._finished.wait(5.0)
    assert command._ready_auto is warmed, "the value has yet to settle"

    command.initialize()
    try:
        _until(lambda: command._auto is not None, "the run", command.execute)
        assert command._auto is not warmed
        assert command._auto._built_config.constraints.max_velocity_mps == 2.0
    finally:
        command.end(True)


def test_a_route_compared_and_found_the_same_starts_on_the_new_config(minimal_pack):
    cap = Entry(2.0)
    Tempo._active_config = _config(cap=cap)
    robot = _Robot()
    command = _command(robot)
    warmed = _warmed(command)
    cap.value = 1.5
    robot.t += 0.25
    _live_config.poll(robot.t)
    _until(lambda: Tempo.config().terrain.default_cap_mps == 1.5, "the new config",
           _live_config.land)
    command.warmup()
    held = command._comparison
    assert held is not None
    assert held[2]._finished.wait(5.0)
    command.initialize()
    try:
        assert command._auto is warmed
    finally:
        command.end(True)


class _Blocked(_Robot):
    """a robot stopped by something in front of it."""

    def __init__(self, wall_x: float) -> None:
        super().__init__()
        self.wall_x = wall_x

    def step(self) -> None:
        super().step()
        if self.x > self.wall_x:
            self.x = self.wall_x


@pytest.mark.parametrize("waits", (False, True), ids=("robot", "replay"))
def test_a_running_route_keeps_the_arrival_tolerance_it_was_built_with(
        waits, minimal_pack, monkeypatch):
    """a tolerance raised mid-run would count a blocked robot as arrived in the
    wrapper while the core still holds the leg, and the stall watchdog would
    never run."""
    monkeypatch.setattr(_background, "loop_waits", lambda: waits)
    tolerance = Entry(0.05)
    parts = Parts(kraken_x60_foc(1))
    parts.top.with_tolerance(tolerance.get, 0.05)
    Tempo._active_config = parts.config()._resolved()
    robot = _Blocked(5.0)
    route = (Composer.start_at(_Pose(2.0, 10.0, 0.0)).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(6.0, 10.0)))
    command = TempoCommand(commands2.Subsystem(), robot.pose, robot.reset, robot.drive,
                           route._new_runtime_for_testing, "force_reset", _clock=lambda: robot.t)
    command.initialize()
    try:
        _until(lambda: command._auto is not None, "the run", command.execute)
        auto = command._auto
        spec = auto._segment_spec(0)
        tolerance.value = 1.5
        for _ in range(60):
            command.execute()
            robot.step()
            _live_config.land()
            time.sleep(0.0005)
        _until(lambda: Tempo.config().default_translation_tolerance_m == 1.5, "the new config",
               lambda: _live_config.poll(robot.t + 1.0))
        assert command._resolve_tolerances(spec)[0] == 0.05
        ended = False
        for _ in range(3000):
            command.execute()
            robot.step()
            if command.isFinished() if hasattr(command, "isFinished") else command.is_finished():
                ended = True
                break
            if 0 in auto._failed_segment_indices():
                ended = True
                break
        assert ended, "the stall watchdog ended the blocked leg"
        assert 0 in auto._failed_segment_indices()
    finally:
        command.end(True)
