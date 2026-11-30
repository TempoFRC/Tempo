"""calibration routines run without the command scheduler on a drivetrain
weaker than its configuration read the drivetrain's own limits, stop at once
on disable, log their result and save it where ``MeasuredConfigs.saved()``
reads it back. Mirrors the Java ``TempoCalibrationTest``."""

from __future__ import annotations

import os
import errno
import collections
import math

import pytest

pytest.importorskip("wpimath")

from tempo import Tempo, TempoAutos, TempoCalibration, MeasuredConfigs  # noqa: E402
from tempo import _direct_runs  # noqa: E402
from tempo.tempo_facade import _Drivetrain  # noqa: E402
from tempo.config import _ResolvedConfig
from tempo.logging import TempoLogging  # noqa: E402
from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints  # noqa: E402

from ._robotpy import ChassisSpeeds, Pose2d, Rotation2d  # noqa: E402
from .conftest import requires_native  # noqa: E402

DT = 0.02


class Plant:
    """a swerve drive at 75% of its configuration: commands act 30 ms late, a
    velocity loop of gain 25 drives toward them within the current-limited
    acceleration, and the modules share their speed between driving and
    turning."""

    module_speed = 3.375
    radius = 0.36
    accel = 6.75
    decel = 7.5
    alpha = 22.5

    def __init__(self) -> None:
        self.x = 2.0
        self.y = 2.0
        self.heading = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.w = 0.0
        self.time = 0.0
        self.queue: collections.deque = collections.deque()
        self.applied = (0.0, 0.0, 0.0)

    def step(self, command, dt: float) -> None:
        self.queue.append((self.time + 0.03, command.vx, command.vy, command.omega))
        n = 20
        h = dt / n
        for _ in range(n):
            while self.queue and self.queue[0][0] <= self.time + 1e-12:
                _, vx, vy, omega = self.queue.popleft()
                self.applied = (vx, vy, omega)
            cos, sin = math.cos(self.heading), math.sin(self.heading)
            dvx = self.applied[0] * cos - self.applied[1] * sin
            dvy = self.applied[0] * sin + self.applied[1] * cos
            dw = self.applied[2]
            demand = math.hypot(dvx, dvy) + abs(dw) * self.radius
            if demand > self.module_speed:
                k = self.module_speed / demand
                dvx, dvy, dw = dvx * k, dvy * k, dw * k
            speed = math.hypot(self.vx, self.vy)
            headroom = max(0.0, min(1.0, (self.module_speed - speed - abs(self.w) * self.radius)
                                    / (0.25 * self.module_speed)))
            ex, ey = dvx - self.vx, dvy - self.vy
            err = math.hypot(ex, ey)
            if err > 0:
                cap = self.accel * headroom if math.hypot(dvx, dvy) > speed else self.decel
                a = min(25.0 * err, cap)
                self.vx += ex / err * a * h
                self.vy += ey / err * a * h
            cap = self.alpha * headroom if abs(dw) > abs(self.w) else self.alpha * 1.1
            self.w += max(-cap, min(cap, 25.0 * (dw - self.w))) * h
            self.x += self.vx * h
            self.y += self.vy * h
            self.heading += self.w * h
            self.time += h

    def measured(self):
        cos, sin = math.cos(self.heading), math.sin(self.heading)
        return ChassisSpeeds(self.vx * cos + self.vy * sin, -self.vx * sin + self.vy * cos,
                             self.w)


class Rig:
    """the robot loop: a clock, the disabled state and the last command sent."""

    def __init__(self) -> None:
        self.plant = Plant()
        self.t = 0.0
        self.disabled = False
        self.output_fails = False
        self.command = ChassisSpeeds()

    def output(self, speeds) -> None:
        if self.output_fails:
            raise RuntimeError("the drive output failed")
        self.command = speeds

    def run(self, auto, max_s: float, every_loop=None) -> None:
        """run ``auto`` a loop at a time through ``Tempo.update()`` until it
        ends."""
        auto.start()
        # the calibration is made off the loop; wait for it so the loops below drive it
        auto.result()
        until = self.t + max_s
        while not auto.is_finished() and self.t < until:
            Tempo.update()
            if every_loop is not None:
                every_loop()
            self.plant.step(self.command, DT)
            self.t += DT
        assert auto.is_finished(), f"still running after {max_s} s"
        # the run's report and saving finish off the loop; result() waits for them
        auto.result()


@pytest.fixture
def rig(tmp_path):
    from tempo.wpi.setlist import Setlist
    rig = Rig()
    Tempo._active_config = _ResolvedConfig(
        ReplanSettings.defaults(), TrajectoryConstraints(4.5, 9.0, 9.0, 0.0, 0.0),
        FollowerGains.defaults(), 0.45)
    Setlist._reset_registry_for_testing()
    Setlist._set_clock_for_testing(lambda: rig.t)
    _direct_runs._set_disabled_source_for_testing(lambda: rig.disabled)
    plant = rig.plant
    Setlist.configure(_Drivetrain(), lambda: Pose2d(plant.x, plant.y, Rotation2d(plant.heading)),
                      lambda pose: None, rig.output, plant.measured)
    MeasuredConfigs.saved_file_for_testing(tmp_path / "calibration.json")
    TempoAutos.auto_register(False)
    yield rig
    Tempo.stop()
    TempoLogging.off()
    MeasuredConfigs.saved_file_for_testing(None)
    Setlist._reset_registry_for_testing()
    Tempo.reset_for_testing()


def _near(what: str, measured: float, truth: float, share: float) -> None:
    assert abs(measured / truth - 1.0) <= share, f"{what}: {measured} against {truth}"


@requires_native
def test_rotation_and_translation_read_the_drivetrains_own_limits(rig, capsys):
    logged = []
    TempoLogging.calibration(logged.append).apply()
    rotation_auto = TempoCalibration.rotation().space(6.0).save_to_robot()
    translation_auto = TempoCalibration.translation().space(6.0).save_to_robot()
    plant = rig.plant
    rig.run(rotation_auto, 60.0)
    rotation = rotation_auto.result()
    _near("top turn rate", rotation.max_angular_velocity_rad_s,
          plant.module_speed / plant.radius, 0.03)
    _near("angular acceleration", rotation.max_angular_acceleration_rad_s2, plant.alpha, 0.03)
    # a spin ends facing the heading it started at
    assert abs(math.remainder(plant.heading, math.tau)) < 0.06
    rig.run(translation_auto, 90.0)
    translation = translation_auto.result()
    _near("top speed", translation.max_velocity_mps, plant.module_speed, 0.03)
    _near("acceleration", translation.max_acceleration_mps2, plant.accel, 0.03)
    _near("deceleration", translation.max_deceleration_mps2, plant.decel, 0.03)
    assert translation.capped == ()
    assert math.isnan(translation.extrapolated_above_mps)
    # the report's config line is the Python spelling
    assert "MeasuredConfigs()" in translation.report, translation.report
    assert ".max_velocity(" in translation.report, translation.report
    printed = capsys.readouterr().out
    assert "  Saved to " + str(MeasuredConfigs.saved_file()) in printed
    # each routine's result was logged, and the saved file keeps both runs' readings
    assert logged
    assert logged[-1].routine == "translation"
    assert logged[-1].finished
    saved = MeasuredConfigs.saved()
    assert saved.max_velocity_mps == translation.max_velocity_mps
    assert saved.max_angular_velocity_rad_s == rotation.max_angular_velocity_rad_s
    assert translation.limits().max_velocity_mps == translation.max_velocity_mps


@requires_native
def test_a_short_floor_estimates_the_top_speed(rig):
    auto = TempoCalibration.translation().space(2.0)
    rig.run(auto, 90.0)
    result = auto.result()
    assert result.extrapolated_above_mps < rig.plant.module_speed
    assert result.max_velocity_mps > result.extrapolated_above_mps
    assert '"topSpeedEstimate"' in result.json, result.json
    assert "(extrapolated)" in result.report, result.report


@requires_native
def test_a_measured_top_speed_replaces_the_estimate_in_the_saved_file(rig):
    rig.run(TempoCalibration.translation().space(2.0).save_to_robot(), 90.0)
    assert MeasuredConfigs.saved().max_velocity_mps > rig.plant.module_speed * 1.05
    short = TempoCalibration.top_speed().space(2.0).save_to_robot()
    rig.run(short, 90.0)
    assert '"topSpeedAtLeastMps"' in short.result().json, short.result().json
    assert '"floorNeededM"' in short.result().json
    measured = TempoCalibration.top_speed().space(10.0).save_to_robot()
    rig.run(measured, 90.0)
    top = measured.result().max_velocity_mps
    _near("top speed", top, rig.plant.module_speed, 0.03)
    saved = MeasuredConfigs.saved()
    assert saved.max_velocity_mps == top
    # the translation run's acceleration is kept beside it
    assert saved.max_acceleration_mps2 == pytest.approx(rig.plant.accel, rel=0.03)


def _pasted(report: str) -> MeasuredConfigs:
    """the limits the report's config line builds, as pasting it would."""
    lines = report.splitlines()
    start = next(i for i, line in enumerate(lines)
                 if line.strip() == "MeasuredConfigs()")
    code = [lines[start].strip()]
    for line in lines[start + 1:]:
        if not line.strip().startswith("."):
            break
        code.append(line.strip())
    return eval("(" + "\n".join(code) + ")", {"MeasuredConfigs": MeasuredConfigs})


@requires_native
def test_the_config_line_builds_the_limits_saved_loads(rig, capsys):
    translation = TempoCalibration.translation().space(6.0).save_to_robot()
    rig.run(translation, 90.0)
    rotation = TempoCalibration.rotation().save_to_robot()
    rig.run(rotation, 60.0)
    pasted = _pasted(rotation.result().report)
    assert pasted.to_json() == MeasuredConfigs.saved().to_json()
    assert rotation.result().report.rstrip().endswith(")")
    assert "acceleration(" in rotation.result().report


@requires_native
def test_a_save_that_fails_says_so_in_the_report(rig, tmp_path):
    # the file's directory is a regular file, so the write cannot succeed
    blocker = tmp_path / "blocker"
    blocker.write_text("")
    MeasuredConfigs.saved_file_for_testing(blocker / "calibration.json")
    rotation = TempoCalibration.rotation().save_to_robot()
    rig.run(rotation, 60.0)
    report = rotation.result().report
    assert "Saved to" not in report, report
    assert "Could not save to " + str(blocker / "calibration.json") in report, report
    assert not (blocker / "calibration.json").exists()


@requires_native
def test_a_save_replaces_the_file_rather_than_writing_over_it(rig, tmp_path):
    import os
    file = MeasuredConfigs.saved_file()
    previous = '{"schema":"tempo.calibration/v1","measured":{"wheelRadiusM":0.05012,"lagS":0.0312},"configured":{},"routines":[],"notes":[]}'
    file.write_text(previous)
    # a second name for the file saved before sees any write made into it
    kept = tmp_path / "kept.json"
    os.link(file, kept)
    rig.run(TempoCalibration.rotation().save_to_robot(), 60.0)
    assert kept.read_text() == previous
    saved = file.read_text()
    assert "maxAngularVelocityRadS" in saved, saved
    assert "0.05012" in saved, saved
    assert not file.with_name(file.name + ".tmp").exists()


@requires_native
@pytest.mark.parametrize("damaged", ["", '{"schema":"tempo.calibration/v1","measured":{"maxVel'])
def test_a_save_over_a_damaged_file_leaves_a_whole_one(rig, damaged):
    file = MeasuredConfigs.saved_file()
    file.write_text(damaged)
    assert MeasuredConfigs.saved().is_empty()
    rig.run(TempoCalibration.rotation().save_to_robot(), 60.0)
    assert MeasuredConfigs.saved().max_angular_velocity_rad_s > 0.0


@pytest.mark.skipif(os.name == "nt", reason="Windows has no directory sync")
@pytest.mark.parametrize("code,told", [(errno.EIO, True), (errno.EINVAL, False),
                                       (errno.ENOTSUP, False)])
def test_a_directory_sync_that_fails_is_told_apart_from_one_that_is_unsupported(
        tmp_path, capsys, monkeypatch, code, told):
    """the file is whole either way: an I/O error is reported, and a
    filesystem with no directory sync is not."""
    import stat
    from tempo import calibration
    fsync = os.fsync

    def failing(handle):
        if stat.S_ISDIR(os.fstat(handle).st_mode):
            raise OSError(code, os.strerror(code))
        fsync(handle)

    monkeypatch.setattr(os, "fsync", failing)
    file = tmp_path / "calibration.json"
    calibration._write_replacing(file, "whole")
    assert file.read_text() == "whole"
    printed = capsys.readouterr().err
    if told:
        assert printed == (f"[Tempo] saved the calibration to {file}, but its directory could"
                           f" not be synced ({os.strerror(code)}); the save may not survive a"
                           " power loss\n")
    else:
        assert printed == ""


@requires_native
def test_without_saving_nothing_is_written_and_the_line_holds_this_run(rig):
    auto = TempoCalibration.rotation()
    rig.run(auto, 60.0)
    assert not MeasuredConfigs.saved_file().exists()
    report = auto.result().report
    assert "this run's readings only" in report
    assert "save_to_robot()" in report
    assert _pasted(report).to_json() == auto.result().limits().to_json()


@requires_native
def test_respecting_the_limits_caps_the_readings(rig):
    Tempo._active_config = _ResolvedConfig(
        ReplanSettings.defaults(), TrajectoryConstraints(2.5, 4.0, 9.0, 0.0, 0.0),
        FollowerGains.defaults(), 0.45)
    auto = TempoCalibration.translation().space(6.0).respect_limits()
    fastest = []
    rig.run(auto, 90.0, lambda: fastest.append(math.hypot(rig.command.vx, rig.command.vy)))
    result = auto.result()
    assert max(fastest) <= 2.5 + 1e-9
    assert "maxVelocityMps" in result.capped, result.json
    assert result.max_velocity_mps <= 2.5 * 1.02
    # by default the same limits cap nothing
    free = TempoCalibration.translation().space(6.0)
    rig.run(free, 90.0)
    assert free.result().capped == ()
    _near("top speed", free.result().max_velocity_mps, rig.plant.module_speed, 0.03)


@requires_native
def test_a_wheel_radius_without_wheel_positions_says_it_was_skipped(rig):
    auto = TempoCalibration.wheel_radius()
    rig.run(auto, 10.0)
    result = auto.result()
    assert '"outcome":"skipped"' in result.json, result.json
    assert "[skipped:" in result.report, result.report


@requires_native
def test_disabling_stops_the_routine_at_once(rig):
    auto = TempoCalibration.translation().space(6.0)
    plant = rig.plant
    disable_at = []

    def every_loop():
        if not disable_at and math.hypot(plant.vx, plant.vy) > 1.0:
            disable_at.append(rig.t)
            rig.disabled = True

    rig.run(auto, 30.0, every_loop)
    assert (rig.command.vx, rig.command.vy, rig.command.omega) == (0.0, 0.0, 0.0)
    result = auto.result()
    assert result is not None
    assert '"outcome":"stopped"' in result.json, result.json
    assert "disabled" in result.report, result.report


def test_each_calibration_auto_registers_itself_under_its_name(rig):
    TempoAutos.auto_register(True)
    everything = TempoCalibration.all()
    TempoCalibration.all()
    TempoCalibration.wheel_radius().module_positions(lambda: [])
    assert everything.name() == "Tempo Calibration: All"
    assert TempoAutos.names() == ["Tempo Calibration: All", "Tempo Calibration: Wheel Radius"]
    assert TempoAutos.get("Tempo Calibration: All") is everything


def test_a_space_or_fraction_that_is_not_one_raises():
    with pytest.raises(ValueError, match="space must be finite and positive"):
        TempoCalibration.all().space(0.0)
    with pytest.raises(ValueError, match=r"turning fractions must be in \(0, 1\]"):
        TempoCalibration.all().turning_fractions(0.5, 1.5)
    with pytest.raises(TypeError, match="not instantiated"):
        TempoCalibration()


def test_a_routines_command_requires_a_drivetrain_subsystem(rig):
    commands2 = pytest.importorskip("commands2")
    from tempo.wpi.setlist import Setlist
    from ._robotpy import requirements_of
    drive = commands2.Subsystem()
    Setlist.configure(drive, lambda: None, lambda pose: None, lambda speeds: None)
    scheduled = []
    Setlist._set_scheduler_for_testing(scheduled.append)
    routine = TempoCalibration.rotation()
    command = routine.command()
    assert isinstance(command, commands2.Command)
    assert any(r is drive for r in requirements_of(command))
    routine.start()
    assert scheduled == [command]


class _Gate:
    """a calibration logging consumer that holds the worker in its first
    ``holds`` calls until the test lets each go."""

    def __init__(self, holds: int) -> None:
        import threading
        self.holds = holds
        self.calls = 0
        self.entered = threading.Semaphore(0)
        self.release = threading.Semaphore(0)

    def __call__(self, result) -> None:
        self.calls += 1
        if self.calls <= self.holds:
            self.entered.release()
            assert self.release.acquire(timeout=10.0)

    def wait_entered(self) -> None:
        assert self.entered.acquire(timeout=10.0), "the worker never reached the consumer"


@requires_native
def test_a_restart_never_ticks_the_calibration_an_ended_run_made_late(rig):
    gate = _Gate(2)
    TempoLogging.calibration(gate).apply()
    auto = TempoCalibration.rotation()
    # an earlier run's end holds the worker, so what follows queues behind it
    auto.start()
    auto.cancel()
    gate.wait_entered()
    # a run cancelled before its calibration is made, and a restart
    auto.start()
    auto.cancel()
    auto.start()
    gate.release.release()
    # the cancelled run's calibration is made, then its end stops it and holds
    # the worker before freeing it
    gate.wait_entered()
    Tempo.update()
    # the restart has no calibration of its own yet: it holds still, running
    assert not auto.is_finished()
    assert (rig.command.vx, rig.command.vy, rig.command.omega) == (0.0, 0.0, 0.0)
    gate.release.release()
    auto.result()
    Tempo.update()
    assert not auto.is_finished()
    auto.cancel()
    assert auto.result().finished


@requires_native
def test_a_zero_command_that_raises_still_ends_the_run(rig):
    auto = TempoCalibration.rotation()
    auto.start()
    auto.result()
    for _ in range(5):
        Tempo.update()
        rig.plant.step(rig.command, DT)
        rig.t += DT
    rig.output_fails = True
    with pytest.raises(RuntimeError, match="drive output failed"):
        auto.cancel()
    rig.output_fails = False
    result = auto.result()
    assert result is not None, "the run's end never reached the worker"
    assert result.finished
    assert '"outcome":"stopped"' in result.json, result.json


@requires_native
def test_a_logging_consumer_reads_the_result_without_waiting_on_itself(rig):
    import threading
    auto = TempoCalibration.rotation()
    read = threading.Event()
    seen = []

    def consumer(result) -> None:
        seen.append(auto.result())
        read.set()

    TempoLogging.calibration(consumer).apply()
    auto.start()
    auto.cancel()
    assert read.wait(10.0), "result() from the consumer waited on the work calling it"
    assert seen[0] is not None
    assert seen[0].finished
