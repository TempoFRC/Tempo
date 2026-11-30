"""the autos ``start()`` began, run one loop at a time by ``Tempo.update()``.

Each runs its root the way the scheduler runs a command: initialize when it
starts, then execute and isFinished each loop, and end once it finishes or is
stopped. One auto runs at a time, since every auto drives the drivetrain: a
start ends the one running, interrupted. Nothing here decides how a route
drives; the root and its routes do, over the Rust core.

A start, cancel or stop made during ``update()``, from a hook or a check the
loop runs, waits until the loop is over, as the scheduler holds a schedule or
cancel made inside its own loop. An auto whose root does not run while disabled
ends, interrupted, on the first loop the robot is disabled.
"""

from __future__ import annotations

import threading
from typing import Any, Callable, List, Tuple

from . import _wpi_compat
from ._wpi_compat import finished, runs_when_disabled

_lock = threading.RLock()
# (auto, root) pairs in start order.
_running: List[Tuple[Any, Any]] = []
# ids of autos whose latest start has ended, with the auto kept alive beside it.
_ended: dict = {}
# whether update() is running its loop, and what was asked of it meanwhile.
_updating = False
_deferred: List[Callable[[], None]] = []
# the starts among those, which a scheduled run starting first can replace.
_waiting: List[Tuple[Any, Any]] = []


def _robot_disabled() -> bool:
    """whether the robot is disabled, as robotpy reports it; never without
    WPILib."""
    return _wpi_compat.robot_disabled(without_robotpy=False)


_disabled: Callable[[], bool] = _robot_disabled


def start(auto: Any, root: Any) -> None:
    """end every running auto, interrupted, then start ``auto`` over ``root``."""
    with _lock:
        if _updating:
            _ended.pop(id(auto), None)
            waiting = (auto, root)
            _waiting.append(waiting)
            _deferred.append(lambda: _start_waiting(waiting))
            return
        stop()
        _ended.pop(id(auto), None)
        root.initialize()
        _running.append((auto, root))


def _start_waiting(waiting: Tuple[Any, Any]) -> None:
    """make a start that waited for ``update()``, unless it was dropped."""
    if any(entry is waiting for entry in _waiting):
        _waiting[:] = [entry for entry in _waiting if entry is not waiting]
        start(*waiting)


def drop_waiting(auto: Any, every: bool) -> None:
    """forget the starts waiting for ``update()`` that a scheduled run starting
    now replaces: ``auto``'s and, with ``every``, each that drives. A dropped
    start counts as ended."""
    with _lock:
        if not _waiting:
            return
        kept = []
        for entry in _waiting:
            if entry[0] is auto or (every and entry[1]._drives):
                _ended[id(entry[0])] = entry[0]
            else:
                kept.append(entry)
        _waiting[:] = kept


def update() -> None:
    """one loop of every running auto. One that finishes ends, and so does one
    that does not run while disabled when the robot is. One whose loop raises
    ends interrupted, and the error propagates once the loop's waiting starts,
    cancels and stops have run."""
    global _updating
    with _lock:
        if _updating:
            return
        _updating = True
        failure = None
        try:
            disabled = _disabled() if _running else False
            for entry in list(_running):
                auto, root = entry
                if entry not in _running:
                    continue
                if disabled and not runs_when_disabled(root):
                    _finish(entry, interrupted=True)
                    continue
                try:
                    root.execute()
                    done = finished(root)
                except BaseException as error:  # the auto ends before the error leaves
                    failure = error
                    try:
                        _finish(entry, interrupted=True)
                    except BaseException as cleanup:  # the loop's own error wins
                        error.__context__ = cleanup
                    break
                if done:
                    _finish(entry, interrupted=False)
        finally:
            _updating = False
            deferred = list(_deferred)
            _deferred.clear()
            for operation in deferred:
                try:
                    operation()
                except BaseException as error:  # every waiting operation runs
                    failure = failure or error
        if failure is not None:
            raise failure


def stop() -> None:
    """end every running auto, interrupted."""
    with _lock:
        if _updating:
            _deferred.append(stop)
            return
        failure = None
        for entry in list(_running):
            try:
                _finish(entry, interrupted=True)
            except BaseException as error:  # every auto ends before one error leaves
                failure = failure or error
        if failure is not None:
            raise failure


def cancel(auto: Any) -> None:
    """end ``auto``'s running start, interrupted."""
    with _lock:
        if _updating:
            _deferred.append(lambda: cancel(auto))
            return
        for entry in list(_running):
            if entry[0] is auto:
                _finish(entry, interrupted=True)


def end_now(auto: Any) -> None:
    """end ``auto``'s running start, interrupted, without waiting for a loop
    of ``update()`` to be over: another run of the auto is starting, and the two
    must not both command the drivetrain. ``update()`` skips an entry that has
    left, and a root ended inside its own loop stops there."""
    with _lock:
        for entry in list(_running):
            if entry[0] is auto:
                _finish(entry, interrupted=True)


def has_ended(auto: Any) -> bool:
    with _lock:
        return _ended.get(id(auto)) is auto


def is_running(auto: Any) -> bool:
    with _lock:
        return any(entry[0] is auto for entry in _running)


def _finish(entry: Tuple[Any, Any], interrupted: bool) -> None:
    if entry not in _running:
        return
    auto, root = entry
    _running.remove(entry)
    _ended[id(auto)] = auto
    root.end(interrupted)


def robot_disabled() -> bool:
    """whether the robot is disabled, as ``update()`` reads it."""
    with _lock:
        return _disabled()


def _set_disabled_source_for_testing(source: Callable[[], bool]) -> None:
    """what ``update()`` asks to learn whether the robot is disabled."""
    global _disabled
    _disabled = source


def _reset_for_testing() -> None:
    global _updating, _disabled
    with _lock:
        _running.clear()
        _ended.clear()
        _deferred.clear()
        _waiting.clear()
        _updating = False
        _disabled = _robot_disabled
