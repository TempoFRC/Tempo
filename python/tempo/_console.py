"""Which Tempo console lines print, and the thread that prints the ones a
robot loop can say, the twin of Java's ``TempoConsole``.

The core drops its own lines by the same settings. Errors that end a route or
the auto (:func:`fatal`), and the start-up refusals of ``_wpilib_version``,
print regardless.

A loop hands over the finished line (:func:`say`, :func:`fatal`) and the
console thread writes it, so a line costs the loop its text and a deque
append, never a write. On a roboRIO a write to the console wakes the tee that
copies the robot program's output, on the writer's core: on 2026-11-12 a robot
thread at normal priority that printed one line inside its first disabled loop
then waited 9 to 14 ms for a core. The thread (``TempoConsole``) runs below
the loop (``tempo_run_below_the_loop``: ``SCHED_BATCH`` at nice 19) and looks
for lines every :data:`POLL_S` instead of being woken, since waking a thread
takes a lock a thread at nice 19 can hold for milliseconds. Lines print in the
order they were handed over, each with one write, and the write releases the
GIL. Lines still waiting as the interpreter exits print then. Where the thread
could not start, and once the interpreter is exiting, a line prints as it is
said. Lines said as Tempo is configured print where they are said
(:func:`say_here`).

A forked child has none of its parent's threads, so it starts with no console
thread, fresh locks and none of the lines its parent had waiting, which are the
parent's to print. Its lines print where they are said, since a worker process
commonly ends through ``os._exit``, until it starts a thread of its own
(:func:`prepare`, as Tempo is configured in it)."""

from __future__ import annotations

import atexit
import collections
import os
import sys
import threading
import time
from typing import Any, Deque, Set, Tuple

#: how often the idle console thread looks for lines: 20 ms, as Java's
#: ``TempoConsole.POLL_NS``.
POLL_S = 0.02

_lock = threading.Lock()
_local = threading.local()
_quiet = False
_silenced: Set[str] = {"planWait"}
_core_answer: Any = None

# the standard streams, named when a line is handed over and found when it is
# written, so a line prints to the stream in place at that time
_OUT = object()
_ERR = object()

# the lines handed over, oldest first, as (stream, text). A loop appends
# without a lock.
_lines: Deque[Tuple[Any, str]] = collections.deque()
# held while lines are taken and written, so two threads printing keep the
# order the lines were handed over in. A handoff never takes it.
_printing = threading.RLock()
_starting = threading.Lock()
_started = False
# whether the console thread is there to print what is handed over. False
# where it could not start, and again once the interpreter is exiting.
_prints_later = False
# which start the running console thread belongs to; one from an earlier
# start ends itself
_generation = 0
_thread: Any = None
# whether this process is a forked child that has started no console thread of
# its own: its lines print where they are said
_forked = False


def quiet() -> bool:
    """whether every console line but a fatal one is dropped."""
    return _quiet


def silenced(code: str) -> bool:
    """whether the console lines of warnings named ``code`` are dropped."""
    with _lock:
        return code in _silenced


def say(*args: Any, **kwargs: Any) -> None:
    """``print(*args, **kwargs)`` from the console thread, unless the console
    is quiet. For every line a robot loop can say. A line a step ahead of a
    pick prints waits for robot code's first use of what printed it
    (``_ahead``)."""
    from . import _ahead
    if _ahead.hold(args, kwargs):
        return
    if not _quiet and not getattr(_local, "private", False):
        _hand_over(args, kwargs)


def say_here(*args: Any, **kwargs: Any) -> None:
    """``print(*args, **kwargs)`` on the calling thread, unless the console is
    quiet. For the lines said as Tempo is configured, never for one a robot
    loop can say."""
    from . import _ahead
    if _ahead.hold(args, kwargs):
        return
    if not _quiet and not getattr(_local, "private", False):
        print(*args, **kwargs)


def fatal(line: str) -> None:
    """print ``line``, about a failure that ends a route or the auto, to
    standard error from the console thread whatever the console settings."""
    _hand_over((line,), {"file": sys.stderr})


def prepare() -> None:
    """start the console thread from the calling thread, so the first line of
    a robot loop finds it running: Tempo calls this as it is configured."""
    global _started, _prints_later, _generation, _thread, _forked
    if _started:
        return
    with _starting:
        if _started:
            return
        _started = True
        _forked = False
        if sys.is_finalizing():
            return
        # a program that returns from its main module prints what its last
        # loop said.
        atexit.register(_exiting)
        # imported here, not by the thread as it starts below the loop
        from ._background import below_the_loop
        _generation += 1
        _prints_later = True
        try:
            thread = threading.Thread(target=_poll, args=(_generation, below_the_loop),
                                      name="TempoConsole", daemon=True)
            thread.start()
            _thread = thread
        except RuntimeError:
            # with no thread each line prints as it is said.
            _prints_later = False
    if not _prints_later:
        flush()


def flush() -> None:
    """print every line handed over so far on the calling thread before
    returning. For tests and for an interpreter about to exit, which calls it
    by itself; a loop never calls it."""
    with _printing:
        _write_waiting()


def _hand_over(args: tuple, kwargs: dict) -> None:
    file = kwargs.get("file")
    if file is None or file is sys.stdout:
        file = _OUT
    elif file is sys.stderr:
        file = _ERR
    text = kwargs.get("sep", " ").join(map(str, args)) + kwargs.get("end", "\n")
    _lines.append((file, text))
    if not _started and not _forked:
        prepare()
    if not _prints_later:
        flush()


def _write_waiting() -> None:
    while True:
        try:
            file, text = _lines.popleft()
        except IndexError:
            return
        stream = sys.stderr if file is _ERR else sys.stdout if file is _OUT else file
        try:
            stream.write(text)
            stream.flush()
        except Exception:  # noqa: BLE001 - a line that cannot be written is dropped
            pass


def _poll(generation: int, below_the_loop: Any) -> None:
    below_the_loop()
    while _prints_later and generation == _generation:
        if _lines:
            with _printing:
                if _prints_later and generation == _generation:
                    _write_waiting()
        time.sleep(POLL_S)


def _exiting() -> None:
    global _prints_later
    _prints_later = False
    flush()


def _after_fork_in_child() -> None:
    """the state of a process with no console thread. The locks are made anew:
    a thread of the parent may have held one as the process forked, and that
    thread is not in the child to release it."""
    global _lock, _printing, _starting, _started, _prints_later, _generation, _thread, _forked
    _lock = threading.Lock()
    _printing = threading.RLock()
    _starting = threading.Lock()
    _lines.clear()
    _prints_later = False
    _generation += 1
    _started = False
    _thread = None
    _forked = True
    atexit.unregister(_exiting)


if hasattr(os, "register_at_fork"):
    os.register_at_fork(after_in_child=_after_fork_in_child)


def _reset_for_testing() -> None:
    """print what waits, end the console thread and forget that it started."""
    global _started, _prints_later, _generation, _thread, _forked
    with _starting:
        _prints_later = False
        _generation += 1
        _started = False
        _thread = None
        _forked = False
    flush()
    atexit.unregister(_exiting)


def in_private() -> bool:
    """whether the calling thread is inside a throwaway run of Tempo's own."""
    return getattr(_local, "private", False)


class private:
    """the span of a throwaway run of Tempo's own on the calling thread
    (``tempo._route_warmup``): the lines it says are dropped."""

    def __enter__(self) -> "private":
        self._outer = getattr(_local, "private", False)
        _local.private = True
        return self

    def __exit__(self, *exc: Any) -> None:
        _local.private = self._outer


def set_quiet(silence: bool) -> None:
    """drop, or print again, every console line but a fatal one."""
    global _quiet
    with _lock:
        _quiet = bool(silence)
        _tell_core()


def set_silenced(code: str, silence: bool) -> None:
    """drop, or print again, the console lines of warnings named ``code``."""
    with _lock:
        if silence:
            _silenced.add(code)
        else:
            _silenced.discard(code)
        _tell_core()


def core_settings() -> Any:
    """the settings the core answered it holds after the last change; None
    before one."""
    return _core_answer


def _tell_core() -> None:
    global _core_answer
    from ._authoring import query
    _core_answer = query({"op": "console", "quiet": _quiet, "silenced": sorted(_silenced)})
