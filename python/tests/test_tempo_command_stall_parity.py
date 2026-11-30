"""Parity oracle for TempoCommand's universal stalled-or-timeout watchdog."""

from __future__ import annotations

import pytest

# the robotpy stack is optional; CI installs pytest only. These tests import it at
# module scope, so collection must skip rather than error when it is absent.
pytest.importorskip("commands2")

from types import SimpleNamespace

import commands2
from ._robotpy import Pose2d

import tempo.wpi.tempo_command as tempo_command_module
from tempo._geometry import _Speeds
from tempo.tempo_auto import TempoAuto
from tempo.wpi.tempo_command import TempoCommand
from ._robotpy import UserCommand  # noqa: E402


class _Rotation:
    @staticmethod
    def target_heading_rad():
        return None


class _Runtime:
    def _awaits_live_start(self):
        return False

    def _starts_at_live_pose(self):
        return False

    def _reads_targets_at_start(self):
        return False

    def apply_gains(self, gains):
        raise AssertionError("No live gain override is registered")

    # mirrors the exact (underscore-private) surface tempo_command.py drives, so
    # a rename on the wrapper side surfaces here as an AttributeError instead of
    # leaving these tests green against a surface nothing calls.
    def __init__(self, *, stalled: bool, timeout_s, fallback=None):
        self.phase = TempoAuto.Phase.DRIVING
        self._current_segment = 0
        self.stalled = stalled
        self.elapsed_s = 0.0
        self.stall_polls = 0
        self.elapsed_polls = 0
        self.events: list[object] = []
        self.spec = SimpleNamespace(
            translation_tolerance_m=0.01,
            rotation_tolerance_rad=0.01,
            fail_case_timeout_s=timeout_s,
            fail_case_fallback=fallback,
            follow_mode=None,
            aims=[],
        )

    # Bound straight off TempoAuto: the wrapper delegates arrival to it, so a second
    # copy here could drift from the shipped predicate while these tests stayed green.
    _arrived_by_tolerance = TempoAuto._arrived_by_tolerance
    _current_target_heading_rad = TempoAuto._current_target_heading_rad
    # no reactive aim: the arrival heading comes from the stub's own profile.
    _headings_from_core = False
    _native_rt = None

    def _tick(self, pose, now_s):
        return _Speeds.ZERO

    def is_complete(self, now_s):
        return False

    def _drain_pending_schedule_commands(self):
        return []

    def _drain_hook_events(self):
        return []

    def _drain_pending_blocking_commands(self):
        return []

    def _notify_blocking_done(self, now_s):
        pass

    def _current_segment_spec(self):
        return self.spec

    def _phase_and_segment(self):
        return self.phase, self._current_segment

    def _phase_segment_key(self):
        return self.phase, self._current_segment, 0

    def _segment_spec(self, index):
        return self.spec

    def _current_segment_target(self):
        return SimpleNamespace(x_m=0.0, y_m=0.0)

    def _current__heading_spec(self):
        return _Rotation()

    def _current_segment_elapsed_s(self, now_s):
        self.elapsed_polls += 1
        return self.elapsed_s

    def wedged(self):
        self.stall_polls += 1
        return self.stalled

    def _take_arrival(self):
        return None

    def _is_failure_fallback(self, command):
        return command is self.spec.fail_case_fallback

    def _notify_segment_arrived_by_tolerance(self, now_s):
        self.events.append("arrived")

    def _notify_segment_failed(self, now_s):
        self.events.append("failed")
        self.phase = TempoAuto.Phase.POST_BLOCKING

    def _planned_pose_values(self, count):
        return []

    def _planned_pose_values_ahead(self, count):
        return []

    def replans(self):
        return 0

    def _plan_key(self):
        return 0

    def _ahead_key(self):
        return 0

    def skipped_segments(self):
        return 0

    def skipped_segment_indices(self):
        return []


class _Recovery(UserCommand):
    """a fallback that records the moment the command starts it."""

    def __init__(self):
        super().__init__()
        self.runtime = None
        self.started = 0

    def initialize(self):
        self.started += 1
        self.runtime.events.append(("fallback", self))


def _command(monkeypatch, runtime: _Runtime):
    if runtime.spec.fail_case_fallback is not None:
        runtime.spec.fail_case_fallback.runtime = runtime

    class _Timer:
        now = 0.0

        @staticmethod
        def robot_timestamp():
            return _Timer.now

    # the command reads the clock through the robotpy name shim, so the shim's
    # own function is what a test clock replaces.
    monkeypatch.setattr(
        tempo_command_module._wpi_compat, "robot_timestamp", _Timer.robot_timestamp)

    # built as Setlist and Composer build a route command, so the fallback runs
    # in the command's own run rather than through the scheduler.
    command = TempoCommand(
        commands2.Subsystem(),
        lambda: Pose2d(10.0, 0.0, 0.0),
        lambda pose: None,
        lambda speeds: None,
        lambda: runtime,
    )._require_hooks(())
    command._auto = runtime
    command._start_time_s = 0.0
    return command, _Timer


def _started(runtime: _Runtime) -> list:
    """the fallback once per start: recoveries run in the command's own run."""
    fallback = runtime.spec.fail_case_fallback
    return [] if fallback is None else [fallback] * fallback.started


def test_stall_without_timeout_advances_once(monkeypatch):
    fallback = _Recovery()
    runtime = _Runtime(stalled=True, timeout_s=None, fallback=fallback)
    command, _ = _command(monkeypatch, runtime)

    command.execute()
    command.execute()

    assert runtime.events == [("fallback", fallback), "failed"]
    assert _started(runtime) == [fallback]
    assert runtime.phase == TempoAuto.Phase.POST_BLOCKING
    assert runtime.stall_polls == 1
    assert runtime.elapsed_polls == 0


def test_timeout_without_stall_advances_once(monkeypatch):
    runtime = _Runtime(stalled=False, timeout_s=2.0)
    command, timer = _command(monkeypatch, runtime)

    runtime.elapsed_s = 1.99
    timer.now = 1.99
    command.execute()
    runtime.elapsed_s = 2.0
    timer.now = 2.0
    command.execute()
    command.execute()

    assert runtime.events == ["failed"]
    assert _started(runtime) == []

    runtime.phase = TempoAuto.Phase.DRIVING
    runtime._current_segment = 1
    runtime.elapsed_s = 2.0
    command.execute()
    assert runtime.events == ["failed", "failed"]


def test_neither_stall_nor_timeout_does_not_advance(monkeypatch):
    runtime = _Runtime(stalled=False, timeout_s=None, fallback=_Recovery())
    command, timer = _command(monkeypatch, runtime)

    timer.now = 100.0
    command.execute()
    assert runtime.stall_polls == 1

    runtime.spec.fail_case_timeout_s = 5.0
    runtime.elapsed_s = 4.99
    timer.now = 104.99
    command.execute()

    assert runtime.events == []
    assert _started(runtime) == []
    assert runtime.phase == TempoAuto.Phase.DRIVING


def test_arrival_does_not_run_failure_watchdog(monkeypatch):
    fallback = _Recovery()
    runtime = _Runtime(stalled=True, timeout_s=0.0, fallback=fallback)
    command, _ = _command(monkeypatch, runtime)
    command._pose_getter = lambda: Pose2d(0.0, 0.0, 0.0)

    command.execute()

    assert runtime.events == ["arrived"]
    assert _started(runtime) == []
    assert runtime.stall_polls == 0
    assert runtime.elapsed_polls == 0

    command._pose_getter = lambda: Pose2d(10.0, 0.0, 0.0)
    command.execute()
    assert runtime.events == ["arrived", ("fallback", fallback), "failed"]
