"""the helper threads route builds, warm-up plans and cleanup run on, so a robot
loop only ever swaps in an object that is ready, the twin of Java's
``Background``.

They come in two classes, as the core's planning workers do, and no thread
moves between them. The urgent helper (``TempoUrgent``) builds what a loop is
about to start; it runs beside the loop (``tempo_run_beside_the_loop``:
``SCHED_BATCH`` at nice 0), so a busy thread at normal priority never starves
it. The background helper (``TempoBuild``) runs what nothing waits for, builds
ahead of a run and closing what a run left behind; it runs below the loop
(``tempo_run_below_the_loop``: ``SCHED_BATCH`` at nice 19) and looks for work
every :data:`BELOW_POLL_S` instead of being woken. Raising a thread's
priority needs a privilege robot code lacks, so work a loop comes to need
moves to the urgent helper instead (:meth:`Task.promote`).

A build handed over between loops (:func:`submit_between_loops`) waits at the
head of the background queue until a robot loop has ended with room for it
before the next: on a roboRIO a build's Python holds the GIL for milliseconds,
and begun at a random point it lands inside the next loop's
``scheduler.run``. The loop thread counts as ended once its CPU clock holds
still, and the room is the build's expected CPU time against the time left to
the next loop, timed from the loops' starts (:func:`loop_started`). Only on
robot hardware with a per-thread CPU clock; elsewhere the build starts as any
other task does. Work queued behind a held build runs meanwhile, and a build
held for :data:`GAP_HOLD_MAX_S` starts anyway.

A task runs once. A loop that no longer wants one discards it
(:meth:`Task.discard`): a queued task never runs, and one already running
hands its result to a cleanup on the thread that ran it, so a loop never waits
on a helper to cancel. :meth:`Task.join` waits, and takes over a queued task on
the calling thread; a loop calls it only where it waits for what it needs
(:func:`loop_waits`): a start's build and a warm-up's build and plans. The native calls a task makes (building a
runtime, asking for a plan) release the GIL, so the loop runs while the core
works.
"""

from __future__ import annotations

import collections
import threading
import time
from typing import Any, Callable, Deque, Optional

#: how often the idle background helper looks for work: 10 ms.
BELOW_POLL_S = 0.01

#: how often a build held for room between loops looks again while the loop
#: thread still runs: 2 ms.
GAP_POLL_S = 0.002

#: how long the loop thread's CPU clock must hold still for its loop to count
#: as ended: 0.5 ms.
GAP_PROBE_S = 0.0005

#: room kept beside a held build's expected CPU time: 2 ms, for the start of a
#: loop running before its first Tempo call times it.
GAP_MARGIN_S = 0.002

#: the CPU time a held build is expected to take before one has run: 8 ms,
#: above the 6.2 ms the slowest route build after boot took on a roboRIO
#: (2026-10-29, 3.7 ms median). A held build that runs replaces it with what it
#: measured.
GAP_FIRST_CPU_S = 0.008

#: the loop period assumed before two loop starts have been seen: 20 ms.
GAP_FIRST_PERIOD_S = 0.02

#: the longest a build waits for room between loops before it starts as any
#: task does: 0.5 s, 25 loops of 20 ms. Loops that leave no room for it, or a
#: build longer than any room, never hold it longer.
GAP_HOLD_MAX_S = 0.5

#: how long the background helper holds a release (:func:`release`) on robot
#: hardware: 0.5 s. Freeing a runtime a start set aside ran 0.6 ms on the
#: helper inside the enable loop on a roboRIO and stretched that loop's core
#: tick from 0.8 to 1.8 ms (2026-11-04); nothing waits for the memory.
RELEASE_DELAY_S = 0.5

_NEW, _RUNNING, _RUNNING_URGENT, _DONE, _ABANDONED, _DISCARDED = range(6)


class Task:
    """a unit of helper work and, once it has run, its result or failure."""

    def __init__(self, work: Callable[[], Any]) -> None:
        self._work = work
        self._lock = threading.Lock()
        self._state = _NEW
        self._finished = threading.Event()
        self._value: Any = None
        self._failure: Optional[BaseException] = None
        self._cleanup: Optional[Callable[[Any], None]] = None
        # while it answers True the background helper starts the task only in
        # room between robot loops (submit_between_loops); None for any task.
        self._between: Optional[Callable[[], bool]] = None
        # when the background helper first held the task for room
        self._held_since: Optional[float] = None
        # the earliest the background helper starts a release, or None
        self._not_before: Optional[float] = None

    def done(self) -> bool:
        """whether the result, or the failure, is ready."""
        return self._state == _DONE

    def running(self) -> bool:
        """whether a thread is running the work now."""
        return self._state in (_RUNNING, _RUNNING_URGENT)

    def running_below(self) -> bool:
        """whether a thread other than the urgent helper is running the work."""
        return self._state == _RUNNING

    def promote(self) -> bool:
        """Queue an unstarted task on the urgent helper. The background helper
        may still start it first. Returns True if the task was queued; a
        running task continues on its current thread."""
        if self._state != _NEW:
            return False
        _URGENT.add(self)
        return True

    def discard(self, cleanup: Optional[Callable[[Any], None]] = None) -> bool:
        """the work is no longer wanted. A task no thread has started never
        runs. One running hands its result to ``cleanup`` on the thread running
        it, once it ends. One that has finished hands its result to ``cleanup``
        on the background helper. Repeated discards leave the first cleanup
        in place. Never waits. Returns whether this call kept the work from
        ever running."""
        with self._lock:
            state = self._state
            if state == _NEW:
                self._state = _DISCARDED
                return True
            if state in (_RUNNING, _RUNNING_URGENT):
                self._cleanup = cleanup
                self._state = _ABANDONED
                return False
            if state != _DONE:
                return False
            self._state = _DISCARDED
            value = self._value
        if value is not None and cleanup is not None:
            submit(lambda: cleanup(value))
        return False

    def _run(self, urgent: bool = False) -> bool:
        """run the work on the calling thread, unless a thread already took
        it. Returns whether this call ran it."""
        with self._lock:
            if self._state != _NEW:
                return False
            self._state = _RUNNING_URGENT if urgent else _RUNNING
        value: Any = None
        failure: Optional[BaseException] = None
        try:
            value = self._work()
        except BaseException as error:  # noqa: BLE001 - handed to the joiner
            failure = error
        with self._lock:
            self._value = value
            self._failure = failure
            abandoned = self._state == _ABANDONED
            self._state = _DISCARDED if abandoned else _DONE
            release = self._cleanup
        self._finished.set()
        if abandoned and value is not None and release is not None:
            try:
                release(value)
            except Exception:  # noqa: BLE001 - nothing more to do with the result
                pass
        return True

    def join(self) -> Any:
        """the result: waits for a task a helper is running, runs one no
        helper has started on the calling thread. A failure of the work is
        raised here. For tests, and for a loop that waits for the work it
        needs (:func:`loop_waits`); a loop whose plans run in the background
        never calls it."""
        self._run()
        # Only a task that started can signal completion.
        if self.running():
            self._finished.wait()
        if self._state != _DONE:
            raise RuntimeError("the task was discarded")
        return self.result()

    def result(self) -> Any:
        """the result of a task that is :meth:`done`; its failure is raised
        here."""
        if self._state != _DONE:
            raise RuntimeError("the task has not finished")
        if self._failure is not None:
            raise self._failure
        return self._value


class _Lane:
    """one helper thread and its queue, started on first use and kept for the
    process's life."""

    def __init__(self, name: str, urgent: bool) -> None:
        self._name = name
        self._urgent = urgent
        self._queue: Deque[Task] = collections.deque()
        self._wake = threading.Condition()
        self._thread: Optional[threading.Thread] = None
        # whether the helper is running a task now: read without a lock, by
        # a loop deciding whether to hand it more.
        self._busy = False
        # how many tasks were handed to this helper, counted without a lock so
        # a loop handing one over never waits on a helper. Two threads adding
        # at once can lose a count; the loop reading it then hands over work
        # it would have kept for the next loop, which is never wrong, only
        # sooner.
        self._added = 0

    def start(self) -> None:
        """start the helper thread from the calling thread, once."""
        with self._wake:
            self._start()

    def add(self, task: Task) -> Task:
        self._added += 1
        if not self._urgent:
            # the background helper looks for work every BELOW_POLL_S and is
            # never woken: waking a waiting thread takes a lock it may hold,
            # and a thread at nice 19 beside a busy core can hold it for
            # milliseconds, which a loop handing it work would wait out.
            self._queue.append(task)
            if self._thread is None:
                with self._wake:
                    self._start()
            return task
        with self._wake:
            self._queue.append(task)
            self._start()
            self._wake.notify()
        return task

    def _start(self) -> None:
        if self._thread is None:
            self._thread = threading.Thread(
                target=self._drain, name=self._name, daemon=True)
            self._thread.start()

    def _drain(self) -> None:
        if self._urgent:
            beside_the_loop()
        else:
            below_the_loop()
        while True:
            if not self._urgent:
                # busy before the task leaves the queue, so idle() never
                # sees neither
                self._busy = True
                try:
                    task = self._queue[0]
                except IndexError:
                    self._busy = False
                    time.sleep(BELOW_POLL_S)
                    continue
                wait = _wait_for_release(task) or _wait_for_room(task)
                if wait > 0.0:
                    # work queued behind the held task, such as a plan
                    # request or a cleanup, runs meanwhile
                    behind = next((t for t in list(self._queue)[1:]
                                   if t._between is None and not _wait_for_release(t)), None)
                    if behind is not None:
                        self._queue.remove(behind)
                        try:
                            behind._run(False)
                        finally:
                            self._busy = False
                        continue
                    # still queued, so idle() stays False while it waits
                    self._busy = False
                    time.sleep(wait)
                    continue
                self._queue.popleft()
                held = task._between is not None
                started = time.thread_time() if held else 0.0
                try:
                    ran = task._run(False)
                finally:
                    self._busy = False
                if held and ran:
                    _measured(time.thread_time() - started)
                continue
            with self._wake:
                while not self._queue:
                    self._wake.wait()
                self._busy = True
                task = self._queue.popleft()
            try:
                task._run(self._urgent)
            finally:
                self._busy = False


_URGENT = _Lane("TempoUrgent", True)
_BELOW = _Lane("TempoBuild", False)


def start() -> None:
    """start both helpers from the calling thread, whose scheduling a new
    thread takes: Tempo starts them on the robot program's main thread as it is
    configured, after the core's planning workers. A helper started later
    starts on first use. An urgent helper a lowered thread started could never
    return to nice 0, since raising a thread needs a privilege robot code
    lacks."""
    _URGENT.start()
    _BELOW.start()


def idle() -> bool:
    """whether neither helper has work queued or running: a loop with
    optional work to hand over waits for this, so that work never takes the
    GIL from the loop alongside work handed over before."""
    return not (_BELOW._queue or _BELOW._busy or _URGENT._queue or _URGENT._busy)


def handed() -> int:
    """how many tasks the helpers have been handed: a loop reads it before
    and after its own work to tell whether that work handed one over."""
    return _BELOW._added + _URGENT._added


def submit(work: Callable[[], Any]) -> Task:
    """run ``work`` on the background helper."""
    return _BELOW.add(Task(work))


def release(work: Callable[[], Any]) -> Task:
    """run ``work``, freeing what a run or a warm-up is done with, on the
    background helper, no sooner than :data:`RELEASE_DELAY_S` from now on
    robot hardware, so it never runs beside the loops a start makes. Work
    queued behind it runs meanwhile."""
    task = Task(work)
    if _keeping_room():
        task._not_before = time.perf_counter() + RELEASE_DELAY_S
    return _BELOW.add(task)


def _wait_for_release(task: Task) -> float:
    """how long the background helper waits before it starts ``task``, a
    release held until its time; 0 for any other task."""
    due = task._not_before
    if due is None:
        return 0.0
    left = due - time.perf_counter()
    return min(left, BELOW_POLL_S) if left > 0.0 else 0.0


def submit_between_loops(work: Callable[[], Any], deferrable: Callable[[], bool]) -> Task:
    """run ``work`` on the background helper, starting it only once a robot
    loop has ended with room for it before the next, for as long as
    ``deferrable`` answers True. Work nothing waits for: a route built again
    ahead of a pick. Promoted or joined, it runs at once as any task does."""
    task = Task(work)
    task._between = deferrable
    return _BELOW.add(task)


# the robot loop held builds stay clear of: when its last loop started, the
# CPU clock of its thread, the gaps between its last loop starts, and the CPU
# time a held build is expected to take. Written by the loop and the
# background helper without a lock; each is one value read whole.
_loop_start: Optional[float] = None
_loop_ident: Optional[int] = None
_loop_clock: Optional[int] = None
_loop_gaps: Deque[float] = collections.deque(maxlen=9)
_build_cpu_s = GAP_FIRST_CPU_S
# whether held builds wait for room: on robot hardware, decided on first use;
# a test sets it.
_keeps_room: Optional[bool] = None


def loop_started() -> None:
    """a robot loop's pre-planning starts on the calling thread: the start
    that times the room a held build waits for. Called once a loop."""
    global _loop_start, _loop_ident, _loop_clock
    now = time.perf_counter()
    last = _loop_start
    if last is not None and 0.002 < now - last < 0.2:
        _loop_gaps.append(now - last)
    _loop_start = now
    ident = threading.get_ident()
    if ident != _loop_ident:
        try:
            _loop_clock = time.pthread_getcpuclockid(ident)
        except (AttributeError, OSError):
            _loop_clock = None
        _loop_ident = ident


def _measured(cpu_s: float) -> None:
    """a held build ran in ``cpu_s`` of CPU time: the next one expects that,
    or more while a longer one is recent."""
    global _build_cpu_s
    _build_cpu_s = cpu_s if cpu_s > _build_cpu_s else 0.75 * _build_cpu_s + 0.25 * cpu_s


def _keeping_room() -> bool:
    global _keeps_room
    if _keeps_room is None:
        try:
            from ._planning_mode import on_real_robot
            _keeps_room = on_real_robot()
        except Exception:  # noqa: BLE001 - without robotpy's HAL there is no robot loop
            _keeps_room = False
    return _keeps_room


def _wait_for_room(task: Task) -> float:
    """how long the background helper waits before it looks again at
    ``task``, the head of its queue: 0 to start it now. A held build waits
    while the loop thread still runs, or while the time left to the next loop
    is shorter than the build's expected CPU time and :data:`GAP_MARGIN_S`."""
    deferrable = task._between
    if deferrable is None or task._state != _NEW or not _keeping_room():
        return 0.0
    try:
        if not deferrable():
            return 0.0
    except Exception:  # noqa: BLE001 - a build that cannot say runs as any task
        return 0.0
    start, clock = _loop_start, _loop_clock
    if start is None or clock is None:
        return 0.0
    now = time.perf_counter()
    if task._held_since is None:
        task._held_since = now
    elif now - task._held_since > GAP_HOLD_MAX_S:
        return 0.0
    gaps = sorted(_loop_gaps)
    period = gaps[len(gaps) // 2] if gaps else GAP_FIRST_PERIOD_S
    since = now - start
    if since > 10 * period:
        # no loop has started for ten periods: there is none to stay clear of
        return 0.0
    room = _build_cpu_s + GAP_MARGIN_S
    left = period - since % period
    if left < room:
        # look again just after the next loop starts
        return min(left + GAP_POLL_S, BELOW_POLL_S)
    try:
        before = time.clock_gettime(clock)
        time.sleep(GAP_PROBE_S)
        ran = time.clock_gettime(clock) - before
    except OSError:
        return 0.0
    if ran > GAP_PROBE_S / 4:
        return GAP_POLL_S
    since = time.perf_counter() - start
    if period - since % period < room:
        return min(period - since % period + GAP_POLL_S, BELOW_POLL_S)
    return 0.0


def submit_urgent(work: Callable[[], Any]) -> Task:
    """run ``work`` on the urgent helper: a loop is about to need its result."""
    return _URGENT.add(Task(work))


def below_the_loop() -> None:
    """put the calling helper thread below the loops it serves. A build of the
    library without the symbol keeps the scheduling the thread started with."""
    try:
        from ._native import _lib
        _lib.tempo_run_below_the_loop()
    except (AttributeError, OSError):
        pass


def beside_the_loop() -> None:
    """put the calling helper thread beside the loops it serves, at the normal
    policy and nice 0. A build of the library without the symbol keeps the
    scheduling the thread started with."""
    try:
        from ._native import _lib
        _lib.tempo_run_beside_the_loop()
    except (AttributeError, OSError):
        pass


def loop_waits() -> bool:
    """whether a robot loop waits for the helper work it needs, so a run
    repeats tick for tick: where the active config turns background planning
    off (``PlanningConfigs.in_background(False)``), on a real robot too,
    and where it leaves it unstated, in the replay planning mode
    (``TEMPO_PLANNING_MODE=replay``) off a robot
    (:func:`tempo._planning_mode.decide`)."""
    from ._planning_mode import (
        _active_config, _environment_replays, decide, on_real_robot, stated)
    background = stated(_active_config())
    if background is not None:
        return not background
    if not _environment_replays():
        return False
    return decide(None, True, on_real_robot()).loop_waits
