"""says once, on a roboRIO, that the robot loop thread does not run at
real-time priority, the twin of Java's ``LoopPriority``.

A roboRIO's two cores are shared with NI's services, the interpreter's own
threads and Tempo's helpers, so a loop at normal priority can wait several
milliseconds to run. On a bench robot on 2026-10-08 the worst warmed loop
inside Tempo took 9.7 ms at normal priority and 2.9 ms at real-time priority.
The check runs on the first loop Tempo does work on after it is configured,
since robot code raises its thread at the end of robot init, after configuring
Tempo.
"""

from __future__ import annotations
from . import _console

import sys
import threading
from typing import Any

#: the line printed for a robot loop thread that is not real-time on a roboRIO.
NOT_REAL_TIME = (
    "[Tempo] the robot loop thread is not at real-time priority, so on a roboRIO"
    " other threads can hold a loop for several milliseconds; raise it at the end"
    " of robotInit with wpilib.setCurrentThreadPriority(True, 99)")

_SCHED_FIFO = 1
_SCHED_RR = 2

_armed = False
_checked = False
_lock = threading.Lock()
# libc's sched_getscheduler, found as Tempo is configured on a roboRIO, None
# elsewhere: on a roboRIO loading libc and asking the runtime type held the
# first loop that checked about 1.5 ms (2026-11-04)
_policy_of: Any = None


def arm() -> None:
    """Tempo was configured: the next loop Tempo does work on is checked.
    Whether this is a roboRIO is asked here, off the loop."""
    global _armed, _policy_of
    try:
        _policy_of = _sched_getscheduler() if _on_roborio() else None
    except Exception:  # noqa: BLE001 - a host without robotpy or libc has nothing to check
        _policy_of = None
    _armed = True


def check_once() -> None:
    """check the calling thread, a robot loop, once after :func:`arm`: on a
    roboRIO, print :data:`NOT_REAL_TIME` when it is not at real-time priority.
    Costs a global read after the first call."""
    global _checked
    if not _armed or _checked:
        return
    with _lock:
        if _checked:
            return
        _checked = True
    try:
        if _policy_of is not None and _policy_of(0) not in (_SCHED_FIFO, _SCHED_RR):
            _console.say(NOT_REAL_TIME, file=sys.stderr)
    except Exception:  # noqa: BLE001 - a host without robotpy or libc has nothing to check
        pass


def _on_roborio() -> bool:
    import wpilib  # type: ignore[import]
    from . import _wpi_compat
    runtime = _wpi_compat.resolve(wpilib.RobotBase, "get_runtime_type", "getRuntimeType")
    return (_wpi_compat.is_real() and runtime is not None
            and "kRoboRIO" in str(runtime()))


def _sched_getscheduler() -> Any:
    """libc's ``sched_getscheduler``: the scheduling policy of a thread, 0
    for the calling one."""
    import ctypes
    return ctypes.CDLL(None, use_errno=True).sched_getscheduler


def _reset_for_testing() -> None:
    """unarm the check and forget that it ran."""
    global _armed, _checked, _policy_of
    _armed = False
    _checked = False
    _policy_of = None
