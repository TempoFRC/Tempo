"""a throwaway route command run through its warm-up, start, every loop and
end before the first auto, the twin of the route part of Java's
``RouteWarmup``.

The first run after boot spent 0.8 to 1.4 ms more of the robot thread's CPU in
its enable loop than a second run of the same auto on a bench roboRIO
(2026-11-04): code a route command, its runtime and its route log run on every
loop runs slower the first times the interpreter runs it, until the
interpreter has specialized it. This run executes that code first, on a
two-leg route at a spot that plans, so the auto's first loops run it warm.

It runs on the calling thread, in robot init, where robot code has no loop
deadline: a helper thread would hold the GIL against the loop. Nothing reaches
the robot: the drivetrain is a point that follows the commanded speeds, the
clock is the run's own, the command reports to no scheduler and requires a
drivetrain no other command names, its start leaves the autos robot code
warms alone, the core says nothing about how its legs drove
(``config.warmup``) and the lines Tempo says meanwhile are dropped. Logging
goes to a sink of its own holding the items the installed logging consumes,
so the route log takes the branches the auto's will. A run that fails is
abandoned silently.
"""

from __future__ import annotations

import math
import time
from typing import Any

#: the most loops the run takes; the route is about 2 m.
MAX_TICKS = 250
#: the longest the run waits for its route's runtime and plans.
WARM_WAIT_S = 2.0
_TICK_S = 0.02

_done = False


class _Idle:
    """a scheduler with nothing scheduled."""

    def is_scheduled(self, command: Any) -> bool:
        return False

    def schedule(self, command: Any) -> None:
        pass

    def cancel(self, command: Any) -> None:
        pass

    def requiring(self, subsystem: Any) -> Any:
        return None

    def default_command(self, subsystem: Any) -> Any:
        return None

    def identity(self) -> Any:
        return self

    def on_command_initialize(self, action: Any) -> None:
        pass

    def on_command_end(self, action: Any) -> None:
        pass

    def on_loop_start(self, action: Any) -> None:
        pass


class _Robot:
    """the stand-in drivetrain: a point that follows the commanded speeds."""

    def __init__(self, x: float, y: float) -> None:
        self.x, self.y, self.heading = x, y, 0.0
        self.vx = self.vy = self.omega = 0.0
        self.clock_s = 0.0

    def step(self) -> None:
        c, s = math.cos(self.heading), math.sin(self.heading)
        self.x += (self.vx * c - self.vy * s) * _TICK_S
        self.y += (self.vx * s + self.vy * c) * _TICK_S
        self.heading += self.omega * _TICK_S
        self.clock_s += _TICK_S


def run_once() -> None:
    """run the throwaway route, once per process. Never raises."""
    global _done
    if _done:
        return
    _done = True
    from . import _console
    try:
        with _console.private():
            _run()
    except Exception:  # noqa: BLE001 - an optimization never fails its caller
        pass


def _run() -> None:
    from . import _warmup, _wpi_compat
    from . import logging as _logging
    from ._geometry import _Point, _Pose, as_speeds
    from .composer import Composer
    from .tempo_facade import Tempo, _Drivetrain
    from .wpi.tempo_command import TempoCommand

    pack = Tempo.pack()
    length_m, width_m = pack.field_length_m(), pack.field_width_m()
    fx, fy = _warmup._PROBES[0]
    x, y = fx * length_m, fy * width_m
    dx = 1.0 if x < length_m / 2.0 else -1.0
    dy = 0.6 if y < width_m / 2.0 else -0.6
    route = (Composer.start_at(_Pose(x, y, 0.0))
             .to(_Point(x + dx, y))
             .to(_Point(x + dx * 0.4, y + dy)))
    definition = route._freeze()

    def runtime():
        auto = Composer._new_runtime(definition)
        auto._warmup_route = True
        return auto

    robot = _Robot(x, y)
    pose2d = _wpi_compat.wpimath_type("Pose2d")
    rotation2d = _wpi_compat.wpimath_type("Rotation2d")

    def pose():
        return pose2d(robot.x, robot.y, rotation2d(robot.heading))

    def reset(at):
        robot.x, robot.y, robot.heading = at.x, at.y, at.rotation().radians()

    def drive(speeds):
        moved = as_speeds(speeds, "speeds")
        robot.vx, robot.vy, robot.omega = moved.vx_mps, moved.vy_mps, moved.omega_rad_ps

    command = TempoCommand(_Drivetrain(), pose, reset, drive, runtime, "force_reset",
                           _clock=lambda: robot.clock_s, _scheduler=_Idle())
    command._private = True
    installed = _logging._active_wiring()
    # the installed consumers' items, each written to a sink of the run's own
    sink: dict = {}
    private = _logging._LogWiring([
        None if consumer is None else _logging._sink_consumer(item, "TempoWarmup/",
                                                              sink.__setitem__)
        for item, consumer in zip(_logging._Item, installed.consumers)])
    _logging._active = private
    try:
        deadline = time.monotonic() + WARM_WAIT_S
        while time.monotonic() < deadline:
            command._warmup_here()
            if command.warm_progress().ready:
                break
            time.sleep(_TICK_S)
        command.initialize()
        finished = False
        try:
            for _ in range(MAX_TICKS):
                robot.step()
                command.execute()
                if _wpi_compat.finished(command):
                    finished = True
                    break
                # the core's workers plan the later leg meanwhile
                time.sleep(0.002)
        finally:
            command.end(not finished)
    finally:
        if _logging._active is private:
            _logging._active = installed
        command._discard_upcoming()
