"""autos that measure the robot's own limits so routes plan with them: the
top speed and the acceleration at each speed, braking, how fast the robot can
still turn while it drives, the top turn rate and angular acceleration in
place, the command lag and the wheel radius. Each is an ordinary Tempo
:class:`~tempo.auto.Auto` that names itself and registers with ``TempoAutos``
as it is made, like ``Setlist.named(...)``::

    calibrate = (TempoCalibration.all()
                 .module_positions(lambda: drive.get_state().module_positions))

    chooser.addOption("Calibrate", calibrate.command())   # a team's own chooser
    # or: TempoAutos.chooser() lists it; or calibrate.start() without the scheduler

The straight drives run first, forward and back along the way the robot faces
at full speed, so aim it at clear floor; the routines that turn it run last,
and each turns it back to the heading it started at. Every drive stays within
half of :meth:`TempoCalibration.Routine.space` either side of where the robot
starts. Disabling the robot stops it at once.

The configured limits do not cap the routines: they measure the robot, and
the limits a team states still lower the measured ones when routes plan.
:meth:`~TempoCalibration.Routine.respect_limits` keeps every command within
the configured limits instead, and marks a reading at one of them capped.

When a routine ends it prints what it measured, ending with a
``MeasuredConfigs`` block to paste into ``with_measured(...)``, and
hands the result to the ``TempoLogging.calibration(...)`` consumer. With
:meth:`~TempoCalibration.Routine.save_to_robot` it also merges the readings
into :meth:`MeasuredConfigs.saved_file`, where
``MeasuredConfigs.saved()`` loads them. Mirrors Java
``com.tempo.TempoCalibration``.
"""

from __future__ import annotations

import ctypes
import json as _json
import math
import sys
import threading
from dataclasses import dataclass
from typing import Any, Callable, Optional, Sequence, Tuple

from . import _console
from ._command_base import Command
from .auto import Auto, _end_running
from .config import MeasuredConfigs

__all__ = ["TempoCalibration", "TempoCalibrationResult"]

# the routines all() runs, in order: the straight drives while the robot faces
# the floor it was aimed at, then the routines that turn it.
_NAMES = ("translation", "lag", "turning", "rotation", "wheelRadius")

# the clear floor a routine assumes when none is given (m, in a line).
DEFAULT_SPACE_M = 3.0

# the report's config line is written in Python (tempo_calibration_text_v1).
_PYTHON = 1
_RESULT, _REPORT, _ROUTINE = 0, 1, 2


@dataclass(frozen=True)
class TempoCalibrationResult:
    """what a calibration auto measured so far. Values not measured
    are NaN.

    ``routine`` is the routine that last ended, by name (``"wheelRadius"``,
    ``"lag"``, ``"translation"``, ``"rotation"``, ``"turning"``,
    ``"topSpeed"``), empty before one has; ``finished`` whether the calibration has ended, every routine
    run or stopped early. The limits are in m/s, m/s^2, rad/s, rad/s^2, s and
    m; ``acceleration`` is the acceleration curve, ``(speed, acceleration)``
    per point; ``turning`` is the turning headroom, ``(speed, rate,
    acceleration)`` per point; ``report`` the printed report, with the config line; ``json``
    the result as saved (``tempo.calibration/v1``).

    :param routine: the routine that last ended, by name, empty before one has
    :param finished: whether the calibration has ended, every routine run or stopped early
    :param max_velocity_mps: the measured top speed, in meters per second
    :param max_acceleration_mps2: the measured acceleration, in meters per second squared
    :param max_deceleration_mps2: the measured braking deceleration, in meters per second squared
    :param max_angular_velocity_rad_s: the measured top turn rate in place, in radians per second
    :param max_angular_acceleration_rad_s2: the measured angular acceleration in place, in radians
        per second squared
    :param lag_s: the measured command lag, in seconds
    :param steering_lag_s: the measured steering lag of a swerve drive, in seconds
    :param wheel_radius_m: the measured wheel radius, in meters
    :param acceleration: the acceleration curve, ``(speed, acceleration)`` per point (m/s, m/s^2)
    :param turning: the turning headroom, ``(speed, rate, acceleration)`` per point (m/s, rad/s,
        rad/s^2)
    :param capped: the readings at a configured limit the routines kept to
        (:meth:`TempoCalibration.Routine.respect_limits`), by their ``measured`` key, such as
        ``"maxVelocityMps"``: the robot may reach more
    :param extrapolated_above_mps: where the space ended every drive below the top speed, the
        fastest speed the acceleration was measured at; the curve above it and the top speed are
        estimated. NaN where the drives reached the top speed
    :param report: the printed report, with the config line
    :param json: the result as saved (``tempo.calibration/v1``)
    """

    routine: str
    finished: bool
    max_velocity_mps: float
    max_acceleration_mps2: float
    max_deceleration_mps2: float
    max_angular_velocity_rad_s: float
    max_angular_acceleration_rad_s2: float
    lag_s: float
    steering_lag_s: float
    wheel_radius_m: float
    acceleration: Tuple[Tuple[float, float], ...]
    turning: Tuple[Tuple[float, float, float], ...]
    capped: Tuple[str, ...]
    extrapolated_above_mps: float
    report: str
    json: str

    @staticmethod
    def _of(routine: str, finished: bool, text: str, report: str) -> "TempoCalibrationResult":
        """read a result from its JSON and report."""
        whole = _json.loads(text)
        measured = whole.get("measured") or {}

        def number(key: str) -> float:
            value = measured.get(key)
            return math.nan if value is None else float(value)

        acceleration = tuple((float(p[0]), float(p[1]))
                             for p in measured.get("acceleration") or ())
        turning = tuple((float(p[0]), float(p[1]), float(p[2]))
                        for p in measured.get("turning") or ())
        return TempoCalibrationResult(
            routine, finished, number("maxVelocityMps"), number("maxAccelerationMps2"),
            number("maxDecelerationMps2"), number("maxAngularVelocityRadS"),
            number("maxAngularAccelerationRadS2"), number("lagS"), number("steeringLagS"),
            number("wheelRadiusM"),
            acceleration, turning, tuple(whole.get("capped") or ()),
            float(whole.get("extrapolatedAboveMps", math.nan)), report, text)

    def limits(self) -> MeasuredConfigs:
        """the measured limits, to hand to ``with_measured(...)``.

        :returns: the limits parsed from ``json``
        """
        return MeasuredConfigs.from_json(self.json)


class TempoCalibration:
    """the calibration autos. Each call makes a new
    :class:`TempoCalibration.Routine`, which registers itself with
    ``TempoAutos`` under its name, as ``Setlist.named(...)`` does; make each
    once, in a field or a constant."""

    def __init__(self) -> None:
        raise TypeError("TempoCalibration is not instantiated; call TempoCalibration.all() or"
                        " another of its routines")

    @staticmethod
    def all() -> "_Routine":
        """every routine in order: translation, command lag, turning,
        rotation, wheel radius. The straight drives run first, while the robot
        faces the floor it was aimed at. Listed as ``"Tempo Calibration:
        All"``.

        :returns: a new calibration auto
        """
        return _Routine("Tempo Calibration: All", _NAMES)

    @staticmethod
    def translation() -> "_Routine":
        """drives forward and back that read the top speed, the acceleration
        at each speed and the braking deceleration. Listed as ``"Tempo
        Calibration: Translation"``.

        :returns: a new calibration auto
        """
        return _Routine("Tempo Calibration: Translation", ("translation",))

    @staticmethod
    def lag() -> "_Routine":
        """a speed ramp out and back that reads how far the drivetrain trails
        its commands. Listed as ``"Tempo Calibration: Command Lag"``.

        :returns: a new calibration auto
        """
        return _Routine("Tempo Calibration: Command Lag", ("lag",))

    @staticmethod
    def turning() -> "_Routine":
        """drives that read how fast the robot can still turn at each speed.
        Listed as ``"Tempo Calibration: Turning"``.

        :returns: a new calibration auto
        """
        return _Routine("Tempo Calibration: Turning", ("turning",))

    @staticmethod
    def rotation() -> "_Routine":
        """spins in place that read the top turn rate and angular
        acceleration. Listed as ``"Tempo Calibration: Rotation"``.

        :returns: a new calibration auto
        """
        return _Routine("Tempo Calibration: Rotation", ("rotation",))

    @staticmethod
    def top_speed() -> "_Routine":
        """one drive forward, held until its speed settles: the measured top
        speed, which replaces one :meth:`all` estimated in a short space when
        it is saved. :meth:`all` does not run it. It needs more floor than the
        others, about 8.5 m for a robot of 5 m/s and 10 m/s^2; in less it reads
        the fastest speed reached as a lower bound and reports the floor it
        needs. Listed as ``"Tempo Calibration: Top Speed"``.

        :returns: a new calibration auto
        """
        return _Routine("Tempo Calibration: Top Speed", ("topSpeed",))

    @staticmethod
    def wheel_radius() -> "_Routine":
        """a slow spin in place that reads the wheel radius from the gyro and
        the wheel positions, which it needs
        (:meth:`TempoCalibration.Routine.module_positions`). Listed as ``"Tempo
        Calibration: Wheel Radius"``.

        :returns: a new calibration auto
        """
        return _Routine("Tempo Calibration: Wheel Radius", ("wheelRadius",))


def _distance(position: Any) -> float:
    """a module position's distance (m): its ``distance``, or the number."""
    distance = getattr(position, "distance", position)
    return float(distance)


def _setlist() -> Any:
    from .wpi.setlist import Setlist
    return Setlist


class _Routine(Auto):
    """one calibration auto: a single routine, or :meth:`TempoCalibration.all`
    of them. The options chain as a Setlist's do; each returns this auto."""

    def __init__(self, name: str, routines: Tuple[str, ...]) -> None:
        from . import _auto_registry
        self._name = name
        self._routines = routines
        self._space_m = DEFAULT_SPACE_M
        self._wheels: Optional[Callable[[], Sequence[float]]] = None
        self._wheels_in_meters = False
        self._wheel_source: Any = None
        self._turning_fractions: Optional[Tuple[float, ...]] = None
        self._respect_limits = False
        self._save_to_robot = False
        self._latest: Optional[TempoCalibrationResult] = None
        # what command() hands out on a drivetrain without a subsystem, where
        # a composition may hold it while another owner starts a run
        self._command_root: Optional["_Run"] = None
        _auto_registry.declared(name, self)

    def space(self, meters: float) -> "_Routine":
        """the clear floor the robot has in a straight line along the way it
        faces, in meters; 3 m by default. The robot starts in the middle and
        stays within half of it either way. 2 m reads the acceleration to
        about half the top speed of most FRC drivetrains and estimates the
        rest from the drive model; 6 m reads the top speed itself. Spins need
        only the robot's own footprint. Takes meters, so
        ``Distances.feet(10)`` works too.

        :param meters: clear floor in a line, in meters; finite and positive
        :returns: this auto, for chaining
        """
        meters = float(meters)
        if not math.isfinite(meters) or meters <= 0.0:
            raise ValueError(
                f"[Tempo] a calibration's space must be finite and positive; got {meters}")
        self._space_m = meters
        return self

    def module_positions(self, positions: Callable[[], Sequence[Any]]) -> "_Routine":
        """the swerve modules' positions, for the wheel radius routine: a
        callable answering ``SwerveModulePosition`` values, such as a CTRE
        drivetrain's ``get_state().module_positions``, or their distances in
        meters. Each distance is divided by the configured wheel radius; the
        drivetrain converted its wheel turns to meters by its own radius, so
        the radius read is right when the two are the same value, whatever it
        is.

        :param positions: a callable answering each module's position, or its distance in meters
        :returns: this auto, for chaining
        """
        self._wheels = self._checked(positions, "module_positions")
        self._wheels_in_meters = True
        return self

    def wheel_distances(self, meters: Callable[[], Sequence[float]]) -> "_Routine":
        """the drive wheels' distances in meters, one per wheel, for the wheel
        radius routine; :meth:`module_positions` for a differential drive's
        two sides or any drivetrain that reports meters.

        :param meters: a callable answering the distance each drive wheel has rolled, in meters
        :returns: this auto, for chaining
        """
        self._wheels = self._checked(meters, "wheel_distances")
        self._wheels_in_meters = True
        return self

    def wheel_positions(self, radians: Callable[[], Sequence[float]]) -> "_Routine":
        """the drive wheels' total rotations in radians, one per wheel, for
        the wheel radius routine: a module's drive position before any
        conversion to meters.

        :param radians: a callable answering each drive wheel's total rotation, in radians
        :returns: this auto, for chaining
        """
        self._wheels = self._checked(radians, "wheel_positions")
        self._wheels_in_meters = False
        return self

    def _checked(self, supplier: Any, method: str) -> Callable[[], Sequence[float]]:
        if supplier is None:
            raise ValueError(f"{method}(...) takes a callable, not None")
        if not callable(supplier):
            raise TypeError(f"[Tempo] {method}(...) takes a callable answering the wheel"
                            f" positions; got {type(supplier).__name__}")
        self._wheel_source = supplier
        return lambda: [_distance(p) for p in supplier()]

    def turning_fractions(self, *fractions: float) -> "_Routine":
        """the fractions of the top speed the turning routine drives at;
        0.25, 0.5, 0.75 and 1 by default, each lowered to the fastest the
        space holds.

        :param fractions: fractions of the top speed, each in (0, 1]; none restores the default
        :returns: this auto, for chaining
        """
        checked = []
        for fraction in fractions:
            value = float(fraction)
            if not (0.0 < value <= 1.0):
                raise ValueError(f"[Tempo] turning fractions must be in (0, 1]; got {value}")
            checked.append(value)
        self._turning_fractions = tuple(checked) if checked else None
        return self

    def respect_limits(self, enabled: bool = True) -> "_Routine":
        """keep every command within the configured top speed, acceleration,
        turn rate and angular acceleration, for a small or crowded floor. A
        reading at one of them is marked capped in the result: the robot may
        reach more. Off by default, when the routines measure the robot.

        :param enabled: whether the commands stay within the configured limits
        :returns: this auto, for chaining
        """
        self._respect_limits = bool(enabled)
        return self

    def save_to_robot(self, enabled: bool = True) -> "_Routine":
        """merge each run's readings into the calibration file on the robot
        (:meth:`MeasuredConfigs.saved_file`), which
        ``MeasuredConfigs.saved()`` loads. The report's config line then
        holds every reading in the file. Off by default, when nothing is
        written and the config line holds this run's readings.

        :param enabled: whether runs write the robot's calibration file
        :returns: this auto, for chaining
        """
        self._save_to_robot = bool(enabled)
        return self

    def name(self) -> str:
        """the name it is listed under.

        :returns: the auto's name, such as ``"Tempo Calibration: All"``
        """
        return self._name

    def result(self) -> Optional[TempoCalibrationResult]:
        """the result of this auto's latest run, None before one has run. A
        run's report, saving and result are made off the robot loop as it
        ends; this waits for them.

        :returns: the latest result, or ``None``
        """
        _await_work()
        return self._latest

    def command(self) -> Any:
        """the command that runs it, for a team's own chooser of commands or a
        button: ``whileTrue`` stops it when the button is released.

        :returns: the command that runs this auto
        """
        if self._command_root is not None:
            self._require_drive()
            return self._command_root
        if _setlist()._drive_is_a_subsystem():
            return self._scheduled_root_now()
        self._command_root = self._new_root(False)
        return self._command_root

    def schedule(self) -> None:
        """schedule this routine's command. One already scheduled is
        cancelled and scheduled again. ``is_finished()`` reports this run and
        ``cancel()`` cancels it."""
        root = self._scheduled_root_now()
        Setlist = _setlist()
        if root._running:
            _end_running(root)
        self._scheduled_command = root
        self._scheduled(root)
        Setlist._scheduler(root)

    def is_finished(self) -> bool:
        """whether this routine's latest run has ended, as for any auto. A
        run of ``command()`` counts once ``start()`` or ``schedule()`` has
        given this routine a run to report on."""
        if self._started_root is not None and self._command_running():
            return False
        return super().is_finished()

    def cancel(self) -> None:
        """end this routine's latest run, as for any auto, and a run of
        ``command()`` the scheduler holds once ``start()`` or ``schedule()``
        has given this routine a run to cancel."""
        if self._started_root is not None and self._command_running():
            _end_running(self._command_root)
        super().cancel()

    def _command_running(self) -> bool:
        return self._command_root is not None and self._command_root._running

    def _kept_roots(self) -> tuple:
        return (self._direct_root, self._scheduled_root, self._command_root)

    def _require_drive(self) -> None:
        """have the commands the scheduler runs require the drivetrain, once
        it is a commands2 subsystem."""
        for root in (self._scheduled_root, self._command_root):
            if root is not None:
                root._require_drive()

    def _scheduled_root_now(self) -> "_Run":
        if self._scheduled_root is None:
            self._scheduled_root = self._new_root(False)
        self._require_drive()
        return self._scheduled_root

    def _start_root(self) -> "_Run":
        root = super()._start_root()
        if root is self._scheduled_root:
            self._require_drive()
        return root

    def _new_root(self, direct: bool) -> "_Run":
        return _Run(self, direct)

    def warmup(self) -> None:
        """a calibration plans nothing ahead."""

    def _fingerprint(self) -> str:
        """what two calibration autos under one name share exactly when they
        run the same: the routines and options, a wheel position callable by
        identity."""
        return _json.dumps([self._name, list(self._routines), self._space_m,
                            id(self._wheel_source) if self._wheel_source is not None else None,
                            self._wheels_in_meters, self._turning_fractions,
                            self._respect_limits, self._save_to_robot])

    def _settings(self) -> str:
        """the settings a run starts from: the configuration without its
        measured limits, which the core reads the drive model's own limits,
        the stated ones, the lever arm and the wheel radius from."""
        from . import _route_config
        from .tempo_facade import Tempo
        try:
            config = Tempo.config()
        except RuntimeError:
            raise RuntimeError(
                "[Tempo] call Tempo.configure(...) before a calibration runs"
            ) from None
        blob, _ = _route_config.unmeasured_blob(config)
        out: dict = {
            "schema": "tempo.calibration-settings/v1",
            "routines": list(self._routines),
            "spaceM": self._space_m / 2.0,
            "config": _json.loads(blob),
            "respectLimits": self._respect_limits,
            "wheelPositions": "meters" if self._wheels_in_meters else "radians",
        }
        if self._turning_fractions is not None:
            out["turningFractions"] = list(self._turning_fractions)
        if self._save_to_robot:
            file = MeasuredConfigs.saved_file()
            out["saveToRobot"] = True
            out["savedFile"] = str(file)
            try:
                if file.is_file():
                    out["previous"] = file.read_text(encoding="utf-8")
            except OSError:
                pass
        return _json.dumps(out)

    def __repr__(self) -> str:
        return self._name

    __str__ = __repr__


_Routine.__name__ = "Routine"
_Routine.__qualname__ = "TempoCalibration.Routine"
TempoCalibration.Routine = _Routine


#: the thread a run's setup and end-of-run work go to: building the settings
#: and the core calibration, and the report, the merged file and the logged
#: result, each long enough on a roboRIO to stall the robot loop. One thread,
#: so runs save in order.
_worker: Optional[Any] = None
_last_work: Optional[Any] = None
#: whether the calling thread is the worker's, which never waits for its own work
_on_worker = threading.local()


def _submit(work: Callable[[], Any]) -> Any:
    """hand ``work`` to the calibration worker; the future it returns."""
    global _worker, _last_work
    if _worker is None:
        from concurrent.futures import ThreadPoolExecutor
        _worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="tempo-calibration",
                                     initializer=_mark_worker)
    _last_work = _worker.submit(work)
    return _last_work


def _mark_worker() -> None:
    _on_worker.active = True


def _await_work() -> None:
    """wait for the work handed to the worker so far, as ``result()`` does. On
    the worker itself, as from a calibration logging consumer, it returns at
    once: the work it would wait for includes the work running."""
    if getattr(_on_worker, "active", False):
        return
    work = _last_work
    if work is not None:
        try:
            work.result()
        except Exception:  # noqa: BLE001 - the work reports its own failure
            pass


#: a run's status once another owner has taken the routine: whatever holds
#: this command sees it finished, and its end has nothing left to end
_TAKEN = 3


class _Made:
    """the core calibration one run's work makes, shared with the work that
    ends that run and with no other run: an ended run's calibration made late
    never reaches the next."""

    __slots__ = ("handle", "refused")

    def __init__(self) -> None:
        # None until the worker has made it, and again once it is freed
        self.handle: Optional[int] = None
        self.refused: Optional[str] = None


class _Run(Command):
    """one run of a routine on the drivetrain: a command the scheduler runs,
    or, ``direct``, one ``Tempo.update()`` runs."""

    # every calibration commands the drivetrain
    _drives = True

    def __init__(self, routine: _Routine, direct: bool) -> None:
        super().__init__()
        self._routine = routine
        self._direct = direct
        self._requires = False
        # the core calibration this run's work makes; None outside a run
        self._made: Optional[_Made] = None
        self._bindings: Any = None
        self._measured_speeds: Optional[Callable[[], Any]] = None
        self._status = 0
        self._current = ""
        self._last_ended = ""
        self._pose = (ctypes.c_double * 3)()
        self._measured = (ctypes.c_double * 3)()
        self._out = (ctypes.c_double * 3)()
        # whether a run is under way, and how many have started, for an auto
        # asking whether the run its schedule() scheduled has ended
        self._running = False
        self._starts = 0
        # the chooser option running this root (``wpi._auto_option``), which
        # the scheduler holds in its place; None otherwise
        self._through: Optional[Command] = None
        self.setName(routine.name())

    def _require_drive(self) -> None:
        """require the drivetrain, once it is a commands2 subsystem."""
        Setlist = _setlist()
        if not self._requires and not self._direct and Setlist._drive_is_a_subsystem():
            self.addRequirements(Setlist._bindings[0])
            self._requires = True

    def initialize(self) -> None:
        Setlist = _setlist()
        bindings = Setlist._bindings
        if bindings is None:
            raise RuntimeError(
                "[Tempo] wire the drivetrain with Tempo.configure(...) before a calibration runs")
        from .tempo_facade import Tempo
        try:
            Tempo.config()
        except RuntimeError:
            raise RuntimeError(
                "[Tempo] call Tempo.configure(...) before a calibration runs"
            ) from None
        if not self._routine._end_other_run(self, self._on_its_own()):
            if not self._running:
                self._status = _TAKEN
            return
        self._routine._note_run(self)
        self._bindings = bindings
        self._measured_speeds = Setlist._robot_relative_speeds
        self._status = 0
        self._current = ""
        self._last_ended = ""
        self._running = True
        self._starts += 1
        made = self._made = _Made()
        # after any earlier run's save, so that the file this run merges with is current
        _submit(lambda: self._make(made))

    def _make(self, made: _Made) -> None:
        """on the worker: the core calibration for one run."""
        from ._native import _lib, last_error
        try:
            settings = self._routine._settings().encode("utf-8")
            handle = _lib.tempo_calibration_new_v1(settings, len(settings))
        except Exception as error:  # noqa: BLE001 - reported on the loop
            made.refused = f"[Tempo] calibration refused: {error}"
            return
        if not handle:
            made.refused = "[Tempo] calibration refused: " + last_error()
            return
        made.handle = handle

    def execute(self) -> None:
        from ._geometry import as_pose
        from ._native import _lib, last_error
        # robot code called below can end this run, which hands the handle to
        # the worker to free: after each call, ``made`` still being this
        # command's says the handle is still this run's
        made = self._made
        if self._status != 0 or made is None:
            return
        handle = made.handle
        if handle is None:
            # the robot holds still while the worker makes the calibration
            self._drive(0.0, 0.0, 0.0)
            if self._made is not made:
                return
            refused = made.refused
            if refused is not None:
                self._status = 2
                raise RuntimeError(refused)
            return
        reading = self._bindings[1]()
        now = None if reading is None else as_pose(reading)
        if self._made is not made:
            return
        if now is None:
            self._drive(0.0, 0.0, 0.0)
            return
        self._pose[0], self._pose[1], self._pose[2] = now.x_m, now.y_m, now.heading_rad
        speeds = None
        if self._measured_speeds is not None:
            from ._geometry import as_speeds
            measured = self._measured_speeds()
            motion = (None if measured is None
                      else as_speeds(measured, "robot-relative speeds"))
            if self._made is not made:
                return
            if motion is not None:
                self._measured[0] = motion.vx_mps
                self._measured[1] = motion.vy_mps
                self._measured[2] = motion.omega_rad_ps
                speeds = self._measured
        positions = self._routine._wheels
        wheels = None if positions is None else positions()
        if self._made is not made:
            return
        count = 0 if wheels is None else len(wheels)
        wheel_array = (ctypes.c_double * count)(*wheels) if count else None
        self._status = _lib.tempo_calibration_tick_v1(
            handle, float(_setlist()._now()), self._pose, speeds, wheel_array, count,
            self._out)
        if self._status < 0:
            failed = last_error()
            self._drive(0.0, 0.0, 0.0)
            if self._made is not made:
                return
            raise RuntimeError("[Tempo] calibration failed: " + failed)
        self._drive(self._out[0], self._out[1], self._out[2])
        if self._made is not made:
            return
        routine_now = _text(handle, _ROUTINE)
        if routine_now != self._current:
            if self._current:
                self._last_ended = self._current
                # the texts now, while no tick runs beside them; the rest on the worker
                name = self._current
                text, report = _text(handle, _RESULT), _text(handle, _REPORT)
                _submit(lambda: self._publish(name, False, text, report))
            self._current = routine_now

    def _drive(self, vx: float, vy: float, omega: float) -> None:
        from ._geometry import _Speeds, out_speeds
        self._bindings[3](out_speeds(_Speeds(vx, vy, omega)))

    def isFinished(self) -> bool:
        return self._status != 0

    def end(self, interrupted: bool) -> None:
        if self._status == _TAKEN:
            return
        self._running = False
        made, self._made = self._made, None
        # read first: the zero command runs robot code, which can start this
        # command's next run
        stopped = self._status == 0
        name = self._current or self._last_ended
        # the run's end reaches the worker even where the zero command raises
        try:
            if self._bindings is not None:
                self._drive(0.0, 0.0, 0.0)
        finally:
            if made is not None:
                self._finish(made, stopped, name)

    def _give_up(self) -> None:
        """end this run now because another of the routine's commands is
        starting one. Whatever holds this command, the scheduler or a larger
        command, then sees it finished and goes on."""
        if self._scheduled_itself():
            _setlist()._scheduler_port.cancel(self)
        if self._running:
            try:
                self.end(True)
            finally:
                if not self._running:
                    self._status = _TAKEN

    def _scheduled_itself(self) -> bool:
        from ._command_base import HAS_COMMANDS2
        return HAS_COMMANDS2 and _setlist()._scheduler_port.is_scheduled(self)

    def _on_its_own(self) -> bool:
        """whether this run stands alone: only ``command()`` can hand this
        command to a larger one, which may be an auto it is a step of."""
        return self is not self._routine._command_root or self._scheduled_itself()

    def _finish(self, made: _Made, stopped: bool, name: str) -> None:
        """hand the end of a run to the worker: ``stopped`` is whether it was
        still going, ``name`` the routine it was on."""
        from . import _direct_runs
        why = ("the robot was disabled" if _direct_runs.robot_disabled()
               else "it was interrupted").encode("utf-8")
        save = self._routine._save_to_robot

        def finish() -> None:
            # no tick runs after this: the worker stops, reports, saves and
            # frees the calibration; this run's _make ran before it on the
            # one worker thread
            from ._native import _lib
            handle, made.handle = made.handle, None
            if handle is None:
                return
            try:
                if stopped:
                    _lib.tempo_calibration_stop_v1(handle, why, len(why))
                if save:
                    _save(handle, MeasuredConfigs.saved_file())
                report = _text(handle, _REPORT)
                print(report, end="")
                self._publish(name, True, _text(handle, _RESULT), report)
            finally:
                _lib.tempo_calibration_free_v1(handle)

        _submit(finish)

    def _publish(self, finished_routine: str, finished: bool, text: str, report: str) -> None:
        from .logging import TempoLogging, _active_wiring
        latest = TempoCalibrationResult._of(finished_routine, finished, text, report)
        self._routine._latest = latest
        consumer = _active_wiring().consumer(TempoLogging.CALIBRATION)
        if consumer is not None:
            consumer(latest)


def _text(handle: int, what: int) -> str:
    """a calibration's text: its result, report or routine running."""
    from ._native import _lib
    length = _lib.tempo_calibration_text_v1(handle, what, _PYTHON, None, 0)
    if length <= 0:
        return ""
    buffer = ctypes.create_string_buffer(length)
    _lib.tempo_calibration_text_v1(handle, what, _PYTHON, buffer, length)
    return buffer.raw[:length].decode("utf-8")


def _save(handle: int, file: Any) -> Optional[str]:
    """a calibration's result merged with ``file`` and written there, or None
    where it could not be; the core's report says which."""
    from ._native import _lib, last_error
    try:
        previous = file.read_bytes() if file.is_file() else None
    except OSError:
        previous = None
    size = 0 if previous is None else len(previous)
    length = _lib.tempo_calibration_merged_v1(handle, previous, size, None, 0)
    if length < 0:
        _saved(handle, last_error())
        return None
    buffer = ctypes.create_string_buffer(max(length, 1))
    _lib.tempo_calibration_merged_v1(handle, previous, size, buffer, length)
    text = buffer.raw[:length].decode("utf-8")
    try:
        file.parent.mkdir(parents=True, exist_ok=True)
        _write_replacing(file, text)
        _saved(handle, None)
        return text
    except OSError as error:
        _saved(handle, str(error))
        _console.say_here(f"[Tempo] could not save the calibration to {file}: {error}",
                          file=sys.stderr)
        return None


def _write_replacing(file: Any, text: str) -> None:
    """write a sibling file, force it to storage and rename it over ``file``,
    so that a write or a power cut leaves either the file saved before or the
    new one, each whole. A rename that reaches storage ahead of the data it
    names leaves an empty or cut-short file. The rename itself is durable once
    its directory is synced: a sync that fails is said in one line, since the
    file is whole but may not outlast a power loss."""
    import os
    partial = file.with_name(file.name + ".tmp")
    try:
        with open(partial, "w", encoding="utf-8") as out:
            out.write(text)
            out.flush()
            os.fsync(out.fileno())
        os.replace(partial, file)
    finally:
        try:
            partial.unlink()
        except FileNotFoundError:
            pass
    why = _sync_directory(file.parent)
    if why is not None:
        _console.say_here(f"[Tempo] saved the calibration to {file}, but its directory could not be"
                          f" synced ({why}); the save may not survive a power loss", file=sys.stderr)


def _sync_directory(directory: Any) -> Optional[str]:
    """force ``directory``'s entries to storage. None where they were, or
    where the platform or the filesystem has no directory sync: Windows cannot
    open a directory, and a filesystem without one answers EINVAL or ENOTSUP.
    Else the reason the sync failed."""
    import errno
    import os
    if os.name == "nt":
        return None
    unsupported = {errno.EINVAL, getattr(errno, "ENOTSUP", errno.EINVAL),
                   getattr(errno, "EOPNOTSUPP", errno.EINVAL)}
    try:
        handle = os.open(directory, os.O_RDONLY)
        try:
            os.fsync(handle)
        finally:
            os.close(handle)
    except OSError as error:
        return None if error.errno in unsupported else (error.strerror or str(error))
    return None


def _saved(handle: int, failure: Optional[str]) -> None:
    """tell the core whether the file was written: ``failure`` None where it
    was, else the reason."""
    from ._native import _lib
    why = None if failure is None else failure.encode("utf-8")
    _lib.tempo_calibration_saved_v1(handle, 1 if why is None else 0, why,
                                    0 if why is None else len(why))
