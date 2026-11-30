"""runs a whole robot program under RobotPy's HAL simulation, one 20 ms loop at
a time.

``RobotSim`` builds the robot class the way ``wpilib.run`` would, starts
``startCompetition`` on its own thread, and advances the simulated clock with
``wpilib.simulation.stepTiming``, which returns once every notifier due in the
step has run, so each step is exactly one robot loop. The robot is set up when
``robotInit`` returns: inside ``startCompetition`` on RobotPy 2026, and at the
end of construction on 2027 (see ``robots/_year.py``). The Driver Station is
``DriverStationSim``: the mode, the enable bit, the alliance station and the
match time are set on it before each loop, as a real Driver Station packet
would set them. Tempo's planning workers run on wall-clock threads beside
the stopped clock, as they run beside the loop on a robot.

Each test runs in a process of its own (see ``conftest.py``), so the HAL, the
command scheduler and Tempo start fresh for every robot.
"""

from __future__ import annotations

import math
import queue
import threading
import time
import types
from typing import Callable, Optional

import _year
from _year import STATIONS, ds

LOOP_S = 0.02


class RobotSim:
    """one robot program under the HAL simulation.

    ``robot_class`` is a ``wpilib.RobotBase`` subclass, constructed on
    :meth:`start`. ``robot`` is the instance once it has started."""

    def __init__(self, robot_class: type, *, station: Optional[str] = None,
                 ds_attached: bool = True) -> None:
        self._robot_class = robot_class
        self.robot = None
        self._thread: Optional[threading.Thread] = None
        self._initialized = threading.Event()
        self._failure: Optional[BaseException] = None
        self._init_failed = False
        self._step_requests: "queue.Queue[float]" = queue.Queue()
        self._stepped = threading.Event()
        threading.Thread(target=self._stepping, name="stepTiming", daemon=True).start()
        self._autonomous = False
        self._enabled = False
        self._teleop_match_time: Optional[float] = None
        self.loops = 0
        _year.start_local_networktables()
        _year.pause_timing()
        _year.restart_timing()
        _year.silence_joystick_warnings()
        ds("setDsAttached", ds_attached)
        if station is not None:
            self.station(station)
        _year.set_autonomous(False)
        ds("setEnabled", False)
        ds("notifyNewData")

    # lifecycle

    def start(self) -> "RobotSim":
        """construct the robot and run it until ``robotInit`` has returned."""
        try:
            self.robot = _simulated(self._robot_class, self)()
        except BaseException:
            # a robot set up in its constructor raised; robotInit recorded it.
            self._raise_failure()
            raise
        self._thread = threading.Thread(target=self._run, name="robot", daemon=True)
        self._thread.start()
        if not self._initialized.wait(timeout=30.0):
            raise AssertionError("robotInit did not return within 30 s of wall time")
        self._raise_failure()
        return self

    def _robot_raised(self, error: BaseException) -> None:
        if self._failure is None:
            self._failure = error

    def _run(self) -> None:
        try:
            _year.call(self.robot, "startCompetition")
        except BaseException as error:  # noqa: BLE001 - reported on the test thread
            if not self._init_failed:
                self._robot_raised(error)
        finally:
            self._initialized.set()

    def _raise_failure(self) -> None:
        failure, self._failure = self._failure, None
        if failure is not None:
            raise AssertionError("the robot program raised") from failure

    def stop(self) -> None:
        """end the robot program and wait for its thread. The robot object is
        kept: its process ends with the test, and destroying a robot whose
        thread died mid-loop waits on a notifier nothing will service."""
        if self.robot is None or self._thread is None:
            return
        if self._thread.is_alive():
            _year.call(self.robot, "endCompetition")
            _year.step_timing_async(1.0)
            self._thread.join(timeout=5.0)
            if self._thread.is_alive():
                raise AssertionError("the robot thread did not exit within 5 s")
        self._raise_failure()

    # the Driver Station

    def station(self, name: str) -> None:
        """report ``name`` (``Red1`` .. ``Blue3`` or ``Unknown``) as the
        alliance station from the next loop on."""
        ds("setAllianceStationId", STATIONS[name])
        ds("notifyNewData")

    def detach_driver_station(self) -> None:
        """no Driver Station: the robot reads no alliance."""
        ds("setDsAttached", False)
        ds("notifyNewData")

    def match_time(self, seconds: float) -> None:
        """the match time the Driver Station reports, counting down."""
        ds("setMatchTime", seconds)

    # stepping

    @property
    def now(self) -> float:
        return _year.now()

    def _mode(self, autonomous: bool, enabled: bool) -> None:
        self._autonomous = autonomous
        self._enabled = enabled
        _year.set_autonomous(autonomous)
        ds("setEnabled", enabled)
        ds("notifyNewData")

    def step(self, seconds: float = LOOP_S) -> None:
        """run the robot for ``seconds`` of simulated time in the current mode,
        one loop per ``stepTiming``. ``stepTiming`` waits for the robot's
        notifier, which a robot thread that has died never services, so it
        runs on one stepping thread for the life of the harness while this one
        watches the robot."""
        loops = max(1, int(round(seconds / LOOP_S)))
        for _ in range(loops):
            self._raise_failure()
            self._check_alive()
            ds("notifyNewData")
            self._stepped.clear()
            self._step_requests.put(LOOP_S)
            deadline = time.monotonic() + 60.0
            while not self._stepped.wait(0.05):
                self._raise_failure()
                self._check_alive()
                if time.monotonic() > deadline:
                    raise AssertionError("a robot loop took over 60 s of wall time")
            self.loops += 1
            self._raise_failure()

    def _stepping(self) -> None:
        while True:
            _year.step_timing(self._step_requests.get())
            self._stepped.set()

    def _check_alive(self) -> None:
        if self._thread is not None and not self._thread.is_alive():
            raise AssertionError("the robot thread exited")

    def disabled(self, seconds: float = LOOP_S) -> None:
        self._mode(self._autonomous, False)
        self.step(seconds)

    def autonomous(self, seconds: float = LOOP_S) -> None:
        self._mode(True, True)
        self.step(seconds)

    def teleop(self, seconds: float = LOOP_S) -> None:
        self._mode(False, True)
        self.step(seconds)

    def select_autonomous_disabled(self, seconds: float = LOOP_S) -> None:
        """disabled with Autonomous picked on the Driver Station."""
        self._mode(True, False)
        self.step(seconds)

    def run_until(self, done: Callable[[], bool], timeout_s: float,
                  what: str = "the condition") -> float:
        """step in the current mode until ``done()`` holds; returns the
        simulated seconds it took. Fails after ``timeout_s`` simulated seconds."""
        start = self.now
        while not done():
            if self.now - start > timeout_s:
                raise AssertionError(
                    f"{what} did not happen within {timeout_s} s of simulated time")
            self.step()
        return self.now - start

    def settle_disabled(self, ready: Callable[[], bool], wall_timeout_s: float = 20.0) -> None:
        """step disabled until ``ready()`` holds, giving the planning workers
        wall-clock time between loops, as a robot sitting disabled before a
        match gives them."""
        self._mode(self._autonomous, False)
        deadline = time.monotonic() + wall_timeout_s
        while not ready():
            if time.monotonic() > deadline:
                raise AssertionError("pre-planning did not finish while disabled")
            self.step()
            time.sleep(0.002)


#: the robot methods whose exceptions the harness records before they end the
#: robot thread, as the installed ``TimedRobot`` names them.
_LIFECYCLE = tuple(_year.native(name) for name in _year.LIFECYCLE)


def _defined_in_python(base: type, name: str) -> bool:
    """whether the nearest definition of ``name`` in ``base``'s MRO is a Python
    function; the defaults WPILib binds from C++ dispatch back to the most
    derived override, so only Python definitions are wrapped."""
    for cls in base.__mro__:
        if name in vars(cls):
            return isinstance(vars(cls)[name], types.FunctionType)
    return False


def _simulated(base: type, sim: RobotSim) -> type:
    """``base`` with each lifecycle method it defines reporting what it raises
    to ``sim``, and ``robotInit`` signalling its return."""

    def recorded(name: str):
        def method(self, *args):
            try:
                return getattr(super(simulated, self), name)(*args)
            except BaseException as error:
                sim._robot_raised(error)
                raise
        method.__name__ = name
        return method

    def robotInit(self) -> None:
        try:
            if _defined_in_python(base, "robotInit"):
                super(simulated, self).robotInit()
        except BaseException as error:
            sim._robot_raised(error)
            sim._init_failed = True
            raise
        finally:
            sim._initialized.set()

    members = {name: recorded(name) for name in _LIFECYCLE if _defined_in_python(base, name)}
    members.update(robotInit=robotInit, __qualname__=base.__qualname__)
    simulated = type(base.__name__, (base,), members)
    return simulated


def distance(a, b) -> float:
    """translation distance between two poses or translations."""
    ta = a.translation() if hasattr(a, "translation") else a
    tb = b.translation() if hasattr(b, "translation") else b
    return math.hypot(ta.x - tb.x, ta.y - tb.y)


def heading_error(a, b) -> float:
    """the absolute heading difference of two poses or rotations, radians."""
    ra = a.rotation() if hasattr(a, "rotation") else a
    rb = b.rotation() if hasattr(b, "rotation") else b
    return abs(math.remainder(ra.radians() - rb.radians(), math.tau))
