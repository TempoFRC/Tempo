"""the WPILib commands read the robot clock through the robotpy name shim.

robotpy 2027 renames ``Timer.getFPGATimestamp`` to ``Timer.getTimestamp``. A
command that names the 2026 spelling directly raises AttributeError inside the
scheduler loop on 2027 while the Java and C++ adapters keep running. These
tests stand in a ``wpilib`` that carries only the 2027 spelling and run the
real ``initialize()`` / ``execute()`` paths against it.
"""

from __future__ import annotations

import sys
import types

import pytest

# the robotpy stack is optional; CI installs pytest only. These tests import it at
# module scope, so collection must skip rather than error when it is absent.
pytest.importorskip("commands2")

import commands2  # type: ignore[import]
from ._robotpy import Pose2d as WpiPose2d, Rotation2d

from tempo.tempo_auto import TempoAuto
from tempo._geometry import _Pose as TempoPose2d, _Speeds
from tempo.wpi.tempo_command import TempoCommand

_CLOCK_2027 = 1234.5


@pytest.fixture
def wpilib_2027_only(monkeypatch):
    """a ``wpilib`` whose Timer has the 2027 name and not the 2026 one."""
    module = types.ModuleType("wpilib")

    class Timer:
        getTimestamp = staticmethod(lambda: _CLOCK_2027)

    module.Timer = Timer
    monkeypatch.setitem(sys.modules, "wpilib", module)
    return module


class _Runtime:
    """the surface initialize() needs, with no core handle behind it."""

    def _awaits_live_start(self):
        return False

    def _starts_at_live_pose(self):
        return False

    def _reads_targets_at_start(self):
        return False

    def apply_gains(self, gains):
        raise AssertionError("No live gain override is registered")

    reset_odometry = False
    phase = TempoAuto.Phase.NOT_STARTED

    def _runtime_start_pose(self):
        return TempoPose2d(1.0, 2.0, 0.0)

    def tick(self, pose, now_s):
        return _Speeds.ZERO

    def close(self) -> None:
        pass

    def cancel(self) -> None:
        pass


def test_tempo_command_reads_the_clock_through_the_shim(wpilib_2027_only, monkeypatch):
    command = TempoCommand(
        commands2.Subsystem(),
        lambda: WpiPose2d(1.0, 2.0, Rotation2d(0.0)),
        lambda pose: None,
        lambda speeds: None,
        _Runtime,
    )
    command.initialize()
    assert command._start_time_s == _CLOCK_2027



def _first(owner, *names):
    for name in names:
        if hasattr(owner, name):
            return getattr(owner, name)
    raise AttributeError(f"{owner.__name__} has none of {names}")


def test_routes_read_the_time_source_a_log_replay_installs(monkeypatch):
    # AdvantageKit-style replay installs its log's timestamps with
    # RobotController.setTimeSource. Timer.getTimestamp follows that source and
    # Timer.getFPGATimestamp does not, so a route command and a Setlist read the
    # first; Java and C++ read the same clock.
    import wpilib  # type: ignore[import]

    from tempo.wpi.setlist import Setlist

    controller = wpilib.RobotController
    set_source = _first(controller, "setTimeSource", "set_time_source")
    hardware = _first(controller, "getFPGATime", "get_fpga_time", "getMonotonicTime",
                      "get_monotonic_time")
    timestamp = _first(wpilib.Timer, "getTimestamp", "get_timestamp")
    monkeypatch.setattr(Setlist, "_clock", None)
    try:
        # RobotController.getTime counts microseconds on 2026 and nanoseconds on 2027.
        set_source(lambda: 1_000_000_000)
        per_second = 1e9 / timestamp()
        set_source(lambda: round(123.25 * per_second))
        assert Setlist._now() == pytest.approx(123.25)
        command = TempoCommand(
            commands2.Subsystem(),
            lambda: WpiPose2d(1.0, 2.0, Rotation2d(0.0)),
            lambda pose: None,
            lambda speeds: None,
            _Runtime,
        )
        command.initialize()
        assert command._start_time_s == pytest.approx(123.25)
    finally:
        set_source(hardware)
