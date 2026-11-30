"""a route command samples the live config at 5 Hz: a new gain reaches the
running route within 200 ms, a new limit waits for the next route built, and a
route warmed while disabled is built again from the new limit. Callables are
never read on every tick. Mirrors Java LiveTuningTest."""

from __future__ import annotations

import math

import pytest

pytest.importorskip("commands2")

import commands2  # type: ignore[import]
from ._robotpy import Pose2d as WpiPose2d, Rotation2d

from tempo import _live_config
from tempo.alliance import Alliance
from tempo.composer import Composer
from tempo.config import (
    RobotFootprint, TempoConfig, MecanumConfigs, LimitsConfigs,
)
from tempo.tempo_facade import Tempo
from tempo.types import PIDConstants
from tempo._geometry import _Point, _Pose
from tempo.wpi import _warm_selection
from tempo.wpi.tempo_command import TempoCommand

from .conftest import requires_native

START = _Pose(2.0, 10.0, 0.0)
DT = 0.02


class _Robot:
    """a robot that follows the commanded speeds exactly, on a clock of its own."""

    def __init__(self) -> None:
        self.t = 0.0
        self.x, self.y, self.heading = START.x_m, START.y_m, START.heading_rad
        self.vx = self.vy = self.omega = 0.0

    def pose(self):
        return WpiPose2d(self.x, self.y, Rotation2d(self.heading))

    def reset(self, pose) -> None:
        self.x, self.y = pose.x, pose.y
        self.heading = pose.rotation().radians()

    def drive(self, speeds) -> None:
        self.vx, self.vy, self.omega = speeds.vx, speeds.vy, speeds.omega

    def step(self) -> None:
        cos, sin = math.cos(self.heading), math.sin(self.heading)
        self.x += (self.vx * cos - self.vy * sin) * DT
        self.y += (self.vx * sin + self.vy * cos) * DT
        self.heading += self.omega * DT
        self.t += DT


@pytest.fixture
def live(minimal_pack):
    """a live config on the minimal pack: translation kP and max speed answer
    from lists the test changes, and every translation read is counted."""
    state = {"kp": 5.0, "speed": 3.0, "reads": 0}
    robot = _Robot()

    def translation():
        state["reads"] += 1
        return PIDConstants(state["kp"])

    Tempo._active_config = (
        TempoConfig().with_mecanum(MecanumConfigs())
        .with_footprint(RobotFootprint.circle(0.4))
        .with_limits(LimitsConfigs().max_velocity(lambda: state["speed"]).max_acceleration(3.0))
        .with_tunable_pid(translation, lambda: PIDConstants(4.0)))._resolved()
    Tempo._alliance_source_for_testing(lambda: Alliance.BLUE)
    _warm_selection._reset_for_testing()
    yield state, robot
    _live_config._reset_for_testing()


def _command(robot):
    route = Composer.start_at(START).origin_alliance(Alliance.NEUTRAL).to(_Point(18.0, 10.0))
    return TempoCommand(commands2.Subsystem(), robot.pose, robot.reset, robot.drive,
                        route._new_runtime_for_testing, "force_reset",
                        _clock=lambda: robot.t)


def _start(command, robot):
    """initialize and run until the build lands and the run drives."""
    command.initialize()
    for _ in range(500):
        if command._auto is not None:
            return
        command.execute()
        robot.step()
    raise AssertionError("the run never started")


def _tick(command, robot):
    command.execute()
    robot.step()


@requires_native
def test_a_gain_change_reaches_the_running_route_within_200_milliseconds(live):
    state, robot = live
    command = _command(robot)
    _start(command, robot)
    try:
        for _ in range(23):
            _tick(command, robot)
        state["kp"] = 9.0
        changed_at = robot.t
        applied_at = None
        for _ in range(30):
            now = robot.t
            _tick(command, robot)
            applied = command._auto._live_gains
            if applied is not None and applied.kp_xy == 9.0:
                applied_at = now
                break
        assert applied_at is not None
        assert applied_at - changed_at <= 0.2 + 1e-9
    finally:
        command.end(True)


@requires_native
def test_callables_are_not_read_on_every_tick(live):
    state, robot = live
    command = _command(robot)
    _start(command, robot)
    try:
        before = state["reads"]
        for _ in range(100):
            _tick(command, robot)
        sampled = state["reads"] - before
        # two seconds of 20 ms ticks: ten samples at 5 Hz.
        assert 9 <= sampled <= 11, sampled
    finally:
        command.end(True)


def _warm(command):
    command.warmup()
    command._settle_warmup_for_testing()
    command.warmup()
    return command._warmed_auto


@requires_native
def test_a_limit_change_while_disabled_builds_the_warmed_route_again(live, capsys):
    state, robot = live
    command = _command(robot)
    warmed = _warm(command)
    assert warmed is not None
    assert warmed._built_config.constraints.max_velocity_mps == 3.0
    state["speed"] = 2.0
    # the new limit holds for two polls before the warmed route is built again.
    for poll in ("first", "second"):
        robot.t += 0.25
        command.warmup()
        assert command._warmed_auto is warmed, f"{poll} poll of the new limit"
    robot.t += 0.25
    rebuilt = _warm(command)
    assert rebuilt is not None and rebuilt is not warmed
    assert rebuilt._built_config.constraints.max_velocity_mps == 2.0
    assert ("[Tempo] limits changed while disabled; preparing the auto again"
            in capsys.readouterr().err)
    command._drop_warmup()


@requires_native
def test_a_limit_that_keeps_moving_while_disabled_keeps_the_warmed_route_until_it_settles(live):
    state, robot = live
    command = _command(robot)
    warmed = _warm(command)
    for i in range(10):
        state["speed"] = 2.0 + 0.1 * (i % 3)
        robot.t += 0.25
        command.warmup()
        assert command._warmed_auto is warmed, f"jitter poll {i}"
    state["speed"] = 2.5
    for _ in range(2):
        robot.t += 0.25
        command.warmup()
    robot.t += 0.25
    rebuilt = _warm(command)
    assert rebuilt is not warmed
    assert rebuilt._built_config.constraints.max_velocity_mps == 2.5
    command._drop_warmup()


@requires_native
def test_a_limit_changed_just_before_enable_reaches_that_run(live):
    state, robot = live
    command = _command(robot)
    warmed = _warm(command)
    state["speed"] = 2.0
    # one poll sees the new limit; the warm-up's debounce has not run out before enable.
    robot.t += 0.25
    command.warmup()
    assert command._warmed_auto is warmed
    _start(command, robot)
    try:
        assert command._auto is not warmed
        assert command._auto._built_config.constraints.max_velocity_mps == 2.0
    finally:
        command.end(True)


@requires_native
def test_a_gain_change_while_disabled_keeps_the_warmed_route(live):
    state, robot = live
    command = _command(robot)
    warmed = _warm(command)
    state["kp"] = 7.0
    robot.t += 0.25
    command.warmup()
    assert command._warmed_auto is warmed
    command._drop_warmup()


@requires_native
def test_a_limit_change_while_enabled_waits_for_the_next_route(live):
    state, robot = live
    running = _command(robot)
    _start(running, robot)
    auto = running._auto
    try:
        _tick(running, robot)
        state["speed"] = 2.0
        for _ in range(20):
            _tick(running, robot)
        assert Tempo.config().constraints.max_velocity_mps == 2.0
        assert running._auto is auto
        assert auto._built_config.constraints.max_velocity_mps == 3.0
    finally:
        running.end(True)
    following = _command(robot)
    _start(following, robot)
    try:
        assert following._auto._built_config.constraints.max_velocity_mps == 2.0
    finally:
        following.end(True)


def test_a_route_compares_one_installed_config_once_and_each_new_one_again(monkeypatch):
    """a config is frozen, so while the one installed stands a route's loop
    neither reads it nor applies anything; a new config, equal gains or not,
    is compared, a receiver that raised is offered the gains again on the
    next loop, and a loop on a build thread reads the build's config."""
    from dataclasses import dataclass

    from tempo import _build_inputs
    from tempo.wpi._live_gains import LiveGains

    @dataclass(frozen=True)
    class Config:
        gains: tuple

    reads = []
    monkeypatch.setattr(_live_config, "poll", lambda now: False)
    monkeypatch.setattr(Tempo, "_active_pack", object())
    monkeypatch.setattr(Tempo, "_active_config", Config(("kp", 1.0)))
    real_config = Tempo.config.__func__
    monkeypatch.setattr(Tempo, "config", classmethod(
        lambda cls: reads.append(1) or real_config(cls)))

    received = []
    gains = LiveGains()
    gains.update(received.append, 0.0)
    assert received == [("kp", 1.0)]
    reads.clear()
    for loop in range(3):
        gains.update(received.append, 0.02 * loop)
    assert received == [("kp", 1.0)] and reads == []

    monkeypatch.setattr(Tempo, "_active_config", Config(("kp", 1.0)))
    gains.update(received.append, 0.1)
    assert received == [("kp", 1.0)], "equal gains apply nothing"
    assert reads == [1]

    monkeypatch.setattr(Tempo, "_active_config", Config(("kp", 2.0)))

    def refuse(value):
        raise RuntimeError("refused")
    with pytest.raises(RuntimeError):
        gains.update(refuse, 0.2)
    gains.update(received.append, 0.22)
    assert received == [("kp", 1.0), ("kp", 2.0)], "gains a receiver refused are offered again"

    build = _build_inputs.BuildInputs(Config(("kp", 3.0)), object())
    _build_inputs._active.inputs = build
    try:
        gains.update(received.append, 0.24)
    finally:
        _build_inputs._active.inputs = None
    assert received[-1] == ("kp", 3.0), "a build thread reads the build's config"
    gains.update(received.append, 0.26)
    assert received[-1] == ("kp", 2.0)


def test_a_route_that_read_no_gains_before_a_pack_is_installed_applies_them_after(monkeypatch):
    """a loop that found Tempo not ready, a config installed with no pack yet,
    compared nothing: once the pack is installed under the same config, the
    next loop applies its gains."""
    from dataclasses import dataclass

    from tempo.wpi._live_gains import LiveGains

    @dataclass(frozen=True)
    class Config:
        gains: tuple

    monkeypatch.setattr(_live_config, "poll", lambda now: False)
    monkeypatch.setattr(Tempo, "_active_config", Config(("kp", 1.0)))
    monkeypatch.setattr(Tempo, "_active_pack", None)
    received = []
    gains = LiveGains()
    gains.update(received.append, 0.0)
    assert received == []
    monkeypatch.setattr(Tempo, "_active_pack", object())
    gains.update(received.append, 0.02)
    assert received == [("kp", 1.0)]
