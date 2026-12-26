"""the helper threads route builds and warm-up plans run on, and what a loop
sees of them. Mirrors the Java ``BackgroundWorkTest``."""

from __future__ import annotations

import collections
import os
import subprocess
import sys
import threading
import time

import pytest

from tempo import _background

from .conftest import requires_native


def test_a_task_runs_on_the_build_thread_and_its_result_is_joined():
    ran_on = []
    task = _background.submit(lambda: ran_on.append(threading.current_thread().name) or 42)
    # wait for the thread itself: a join would take a task it has not started.
    for _ in range(10_000):
        if task.done():
            break
        threading.Event().wait(0.001)
    assert task.join() == 42
    assert ran_on == ["TempoBuild"]


def test_a_caller_takes_over_a_task_the_thread_has_not_started():
    release = threading.Event()
    busy = threading.Event()

    def occupy():
        busy.set()
        release.wait(10)

    _background.submit(occupy)
    assert busy.wait(10)
    ran_on = []
    queued = _background.submit(lambda: ran_on.append(threading.current_thread()) or True)
    assert queued.join() is True, "the loop's join ran the queued task itself"
    assert ran_on == [threading.current_thread()]
    release.set()


def test_a_failure_is_raised_to_the_joiner():
    def fail():
        raise ValueError("no route")

    task = _background.submit(fail)
    with pytest.raises(ValueError, match="no route"):
        task.join()


class _BusyHelper:
    """holds the background helper busy until released."""

    def __init__(self) -> None:
        self._release = threading.Event()
        busy = threading.Event()

        def occupy():
            busy.set()
            self._release.wait(10)

        _background.submit(occupy)
        assert busy.wait(10)

    def drain(self) -> None:
        self._release.set()
        after = _background.submit(lambda: True)
        _await(after.done)


def _await(condition) -> None:
    for _ in range(10_000):
        if condition():
            return
        threading.Event().wait(0.001)
    assert condition()


def test_a_discarded_queued_task_never_runs():
    busy = _BusyHelper()
    ran_on = []
    cleaned = []
    queued = _background.submit(lambda: ran_on.append(threading.current_thread()) or True)
    queued.discard(cleaned.append)
    busy.drain()
    assert ran_on == [], "a discarded queued task ran"
    assert cleaned == [], "a task that never ran has no result to clean up"
    assert not queued.done()


def test_join_reports_a_discard_without_waiting_for_work_that_cannot_run():
    queued = _background.Task(lambda: None)
    assert queued.discard()
    errors = []

    def join():
        try:
            queued.join()
        except RuntimeError as error:
            errors.append(str(error))

    waiter = threading.Thread(target=join, daemon=True)
    waiter.start()
    waiter.join(5)
    assert not waiter.is_alive(), "join waited for a discarded task"
    assert errors == ["the task was discarded"]


def test_discarding_a_running_task_twice_preserves_its_cleanup():
    cleaned = []

    def work():
        task.discard(cleaned.append)
        task.discard()
        return "built"

    task = _background.Task(work)
    with pytest.raises(RuntimeError, match="the task was discarded"):
        task.join()
    assert cleaned == ["built"]


def test_a_task_discarded_while_it_runs_hands_its_result_to_the_cleanup_on_its_own_thread():
    started = threading.Event()
    release = threading.Event()

    def work():
        started.set()
        release.wait(10)
        return "built"

    running = _background.submit(work)
    assert started.wait(10)
    cleaned = []
    cleaned_up = threading.Event()

    def cleanup(result):
        cleaned.append((result, threading.current_thread().name))
        cleaned_up.set()

    running.discard(cleanup)
    try:
        with pytest.raises(RuntimeError, match="the task was discarded"):
            running.join()
        assert cleaned == [], "the cleanup ran before the work ended"
    finally:
        release.set()
    assert cleaned_up.wait(10)
    assert cleaned == [("built", "TempoBuild")]


def test_a_promoted_task_runs_on_the_urgent_helper():
    busy = _BusyHelper()
    ran_on = []
    queued = _background.submit(lambda: ran_on.append(threading.current_thread().name) or True)
    assert queued.promote(), "a queued task was not promoted"
    _await(queued.done)
    busy.drain()
    assert ran_on == ["TempoUrgent"]
    assert not queued.promote(), "a finished task was promoted again"


def _scheduling():
    """the calling thread's scheduling policy and nice value, from /proc."""
    with open("/proc/thread-self/stat") as stat:
        text = stat.read()
    fields = text[text.rindex(")") + 2:].split()
    return int(fields[38]), int(fields[16])


@pytest.mark.skipif(not os.path.exists("/proc/thread-self/stat"), reason="Linux only")
def test_the_helpers_run_in_their_own_scheduling_classes():
    """the urgent helper runs under SCHED_BATCH at nice 0 and the
    background helper under SCHED_BATCH at nice 19, read from the kernel's own
    record of each thread."""
    below = _background.submit(_scheduling)
    urgent = _background.submit_urgent(_scheduling)
    _await(below.done)
    _await(urgent.done)
    assert below.result() == (3, 19)
    assert urgent.result() == (3, 0)


# configure, then build the process's first runtime on the background helper,
# and hand the urgent helper its first work from a thread at nice 19; prints
# what it read.
_FIRST_RUNTIME_PROBE = r'''
import os
import threading
import time

from tempo import Alliance, Composer, GamePack, Tempo, _background
from tempo._geometry import _Point, _Pose
from tempo.config import RobotFootprint, _ResolvedConfig
from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints

OPEN_PACK = """
[meta]
name = "Open"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 10.0]
[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"""


def fields(text):
    values = text[text.rindex(")") + 2:].split()
    return int(values[38]), int(values[16])


def scheduling():
    with open("/proc/thread-self/stat") as stat:
        return fields(stat.read())


def nice_of(name):
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        for task in os.listdir("/proc/self/task"):
            try:
                with open(f"/proc/self/task/{task}/comm") as comm:
                    if comm.read().strip() != name:
                        continue
                with open(f"/proc/self/task/{task}/stat") as stat:
                    return fields(stat.read())[1]
            except OSError:
                continue
        time.sleep(0.001)
    raise RuntimeError(f"no thread named {name}")


def await_done(task):
    deadline = time.monotonic() + 30.0
    while not task.done() and time.monotonic() < deadline:
        time.sleep(0.001)
    assert task.done(), "a helper never ran its task"


Tempo.use_game_pack_for_testing(GamePack.from_toml(OPEN_PACK))
Tempo.configure(_ResolvedConfig(
    replan_settings=ReplanSettings.defaults(),
    constraints=TrajectoryConstraints(4.8, 7.0, 8.1, 0.0, 0.0),
    gains=FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1),
    robot_radius_m=0.2, footprint=RobotFootprint.circle(0.2)))
own = max(os.getpriority(os.PRIO_PROCESS, 0), 0)
route = (Composer.start_at(_Pose(2, 2, 0)).origin_alliance(Alliance.BLUE)
         .reset_odometry(True).to(_Point(6.0, 2.0)))
built_on = []


def build():
    # what a route build does: the runtime, its alliance, and its native build
    built_on.append(threading.current_thread().name)
    auto = route._new_runtime_for_testing()
    auto._preset_runtime_alliance(Alliance.BLUE)
    auto._runtime_start_pose()
    return auto


built = _background.submit(build)
await_done(built)
below = _background.submit(scheduling)
await_done(below)
urgent = []


def lowered():
    _background.below_the_loop()
    task = _background.submit_urgent(scheduling)
    await_done(task)
    urgent.append(task.result())


thread = threading.Thread(target=lowered)
thread.start()
thread.join()
print("nice", own, nice_of("tempo-urgent"), urgent[0][1], below.result()[1], built_on[0])
built.result().close()
'''


@requires_native
@pytest.mark.skipif(not os.path.exists("/proc/thread-self/stat"), reason="Linux only")
def test_the_first_runtime_built_on_a_helper_leaves_the_urgent_workers_at_the_configuring_nice():
    """the first runtime of a process, built on the background helper after
    ``Tempo.configure``, leaves the core's urgent planning worker at the
    configuring thread's nice, and the urgent helper too though a thread at nice
    19 hands it its first work: configure starts the core's workers and then
    both helpers from its own thread. The probe runs in a fresh interpreter,
    where nothing has started either yet. Mirrors the C++ ``Background`` probe
    and the Java ``UrgentWorkersTest``."""
    env = dict(os.environ, PYTHONPATH=os.pathsep.join(sys.path))
    probe = subprocess.run([sys.executable, "-c", _FIRST_RUNTIME_PROBE], env=env,
                           capture_output=True, text=True, timeout=60)
    assert probe.returncode == 0, probe.stdout + probe.stderr
    line = next(text for text in probe.stdout.splitlines() if text.startswith("nice "))
    own, worker, urgent, below, built_on = line.split()[1:]
    assert int(worker) == int(own), f"the core's urgent worker: {line}"
    assert int(urgent) == int(own), f"the urgent helper: {line}"
    assert int(below) == max(int(own), 19), f"the background helper: {line}"
    assert built_on == "TempoBuild", f"the first runtime was built on {built_on}"


def test_idle_is_false_while_either_helper_has_work_queued_or_running():
    release = threading.Event()
    started = threading.Event()

    def held():
        started.set()
        release.wait(5)

    for submit in (_background.submit, _background.submit_urgent):
        assert _wait_for(_background.idle)
        task = submit(held)
        assert not _background.idle(), "queued"
        assert started.wait(5)
        assert not _background.idle(), "running"
        release.set()
        task.join()
        assert _wait_for(_background.idle)
        release.clear()
        started.clear()


def _wait_for(condition, seconds=5.0):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.005)
    return condition()


class _Loop:
    """a robot loop on its own thread: starts every ``period``, runs Python
    for ``busy`` seconds, then waits for its next start, timing each start as
    a robot loop's pre-planning does (``loop_started``)."""

    def __init__(self, period=0.02, busy=0.006) -> None:
        self.period = period
        self.busy = busy
        self.starts = []
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def __enter__(self):
        self._thread.start()
        return self

    def __exit__(self, *exc):
        self._stop.set()
        self._thread.join(5)

    def _run(self):
        start = time.perf_counter()
        while not self._stop.is_set():
            _background.loop_started()
            self.starts.append(time.perf_counter())
            while time.perf_counter() - self.starts[-1] < self.busy:
                pass
            start += self.period
            time.sleep(max(0.0, start - time.perf_counter()))


@pytest.fixture
def keeps_room(monkeypatch):
    """the background helper keeps held builds clear of a loop, as on a
    robot, with no loop timed yet."""
    monkeypatch.setattr(_background, "_keeps_room", True)
    monkeypatch.setattr(_background, "_loop_start", None)
    monkeypatch.setattr(_background, "_loop_ident", None)
    monkeypatch.setattr(_background, "_loop_clock", None)
    monkeypatch.setattr(_background, "_loop_gaps", collections.deque(maxlen=9))
    monkeypatch.setattr(_background, "_build_cpu_s", 0.004)


@pytest.fixture
def holds_builds(keeps_room, monkeypatch):
    """held builds stay held until the returned event is set. A loop thread
    a shared machine has descheduled reads as resting, so a real loop cannot
    keep a build held on one."""
    release = threading.Event()
    room = _background._wait_for_room

    def wait(task):
        if task._between is not None and task._state == _background._NEW \
                and not release.is_set():
            return 0.001
        return room(task)

    monkeypatch.setattr(_background, "_wait_for_room", wait)
    yield release
    release.set()


requires_cpu_clock = pytest.mark.skipif(
    not hasattr(time, "pthread_getcpuclockid"), reason="no per-thread CPU clock")


@requires_cpu_clock
def test_a_held_build_starts_after_a_loop_ends_with_room_before_the_next(keeps_room):
    with _Loop() as loop:
        assert _wait_for(lambda: len(loop.starts) > 3)
        started = []
        task = _background.submit_between_loops(
            lambda: started.append(time.perf_counter()), lambda: True)
        assert _wait_for(task.done)
    began = started[0]
    last = max(s for s in loop.starts if s <= began)
    into = began - last
    assert into >= loop.busy, "it started while the loop still ran"
    assert loop.period - into >= 0.004, "it started without room for its CPU time"


@requires_cpu_clock
def test_a_held_build_waits_while_the_loop_thread_never_rests(keeps_room):
    task = _background.Task(lambda: None)
    task._between = lambda: True
    with _Loop(busy=0.019) as loop:
        assert _wait_for(lambda: len(loop.starts) > 3)
        # one look can land while a shared machine has the loop descheduled
        assert any(_background._wait_for_room(task) > 0.0 for _ in range(5))


@requires_cpu_clock
def test_a_build_something_waits_for_is_never_held(keeps_room):
    task = _background.Task(lambda: None)
    task._between = lambda: False
    with _Loop(busy=0.019) as loop:
        assert _wait_for(lambda: len(loop.starts) > 3)
        assert _background._wait_for_room(task) == 0.0


def test_a_promoted_held_build_runs_on_the_urgent_helper_at_once(holds_builds):
    ran_on = []
    task = _background.submit_between_loops(
        lambda: ran_on.append(threading.current_thread().name), lambda: True)
    assert task.promote()
    assert _wait_for(task.done)
    assert ran_on == ["TempoUrgent"]


def test_a_held_build_starts_at_once_off_a_robot_or_with_no_loop(monkeypatch):
    task = _background.Task(lambda: None)
    task._between = lambda: True
    monkeypatch.setattr(_background, "_keeps_room", False)
    assert _background._wait_for_room(task) == 0.0
    monkeypatch.setattr(_background, "_keeps_room", True)
    monkeypatch.setattr(_background, "_loop_start", None)
    assert _background._wait_for_room(task) == 0.0
    # a loop that last started ten periods ago has stopped. The period comes from
    # recent loops, so leave out those an earlier test ran.
    monkeypatch.setattr(_background, "_loop_gaps", collections.deque(maxlen=9))
    monkeypatch.setattr(_background, "_loop_start", time.perf_counter() - 1.0)
    monkeypatch.setattr(_background, "_loop_clock", 0)
    assert _background._wait_for_room(task) == 0.0


def test_work_queued_behind_a_held_build_runs_while_it_waits(holds_builds):
    held = _background.submit_between_loops(lambda: None, lambda: True)
    behind = _background.submit(lambda: 7)
    assert _wait_for(behind.done)
    assert not held.done()
    assert behind.join() == 7
    holds_builds.set()
    assert _wait_for(held.done)


@requires_cpu_clock
def test_a_build_held_too_long_starts_anyway(keeps_room, monkeypatch):
    monkeypatch.setattr(_background, "GAP_HOLD_MAX_S", 0.05)
    with _Loop(busy=0.019) as loop:
        assert _wait_for(lambda: len(loop.starts) > 3)
        held = _background.submit_between_loops(lambda: 3, lambda: True)
        assert _wait_for(held.done)
    assert held.join() == 3


def test_a_held_build_a_caller_already_ran_leaves_the_queue(keeps_room, monkeypatch):
    monkeypatch.setattr(_background, "_loop_start", time.perf_counter())
    monkeypatch.setattr(_background, "_loop_clock", 0)
    task = _background.Task(lambda: None)
    task._between = lambda: True
    task.join()
    assert _background._wait_for_room(task) == 0.0
