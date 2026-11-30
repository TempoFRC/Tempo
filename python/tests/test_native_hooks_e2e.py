"""an auto with no command anywhere, run by a plain robot loop with no
scheduler: ``start()`` once, then ``Tempo.update()`` every loop. The same auto
written with commands and run as a command makes the same decisions on every
loop. Mirrors the Java ``NativeHooksE2ETest`` and the C++
``test_native_hooks_e2e.cpp``."""

from __future__ import annotations

import pytest

pytest.importorskip("commands2")

import commands2  # type: ignore[import]  # noqa: E402

from tempo import Arrival, Composer, Condition, Setlist, Tempo, TempoAutos  # noqa: E402
from tempo._geometry import _Point, _Pose
from tempo.tempo_facade import _Drivetrain  # noqa: E402
from tempo.wpi.setlist import _connected_for_testing, _connecting_for_testing  # noqa: E402
from tempo._geometry import out_pose  # noqa: E402

from ._setlist_harness import DT, distance, harness  # noqa: F401,E402  (fixture)
from ._robotpy import UserCommand, cmd  # noqa: E402


@pytest.fixture(autouse=True)
def _unregistered(harness):
    # these tests make several Setlists under one name; none is meant as a chooser entry.
    TempoAutos.auto_register(False)

# the gate a run_after waits on opens this many loops after it is first asked.
_GATE_LOOPS = 25
_START = _Pose(0.5, 0.5, 0.0)


class _Script:
    """the hooks' log and the gate, counted in robot loops."""

    def __init__(self) -> None:
        self.log: list = []
        self.loop = 0
        self.first_poll = None

    def note(self, name: str):
        return lambda: self.log.append(name)

    def gate(self) -> bool:
        if self.first_poll is None:
            self.first_poll = self.loop
        return self.loop >= self.first_poll + _GATE_LOOPS


def _auto(script: _Script, wrap=lambda f: f, until=None) -> Setlist:
    """the two-route auto: ``wrap`` turns each do-once callable into the hook
    passed, and ``until`` the gate into a run_after hook (None passes it as
    ``wait_until=``)."""
    first = (Composer.start_at(_Pose(2.0, 2.0, 0.0)).reset_odometry(True).to(_Point(4.0, 2.0))
             .run_before(wrap(script.note("aBefore")))
             .run(0, 1, wrap(script.note("aDuring")))
             .run(Condition.progress(0.5), wrap(script.note("aHalf"))))
    if until is None:
        first.run_after(wait_until=script.gate)
    else:
        first.run_after(until(script.gate))
    second = (Composer.start_at(_Pose(4.5, 2.5, 0.0)).to(_Point(6.0, 2.5))
              .run_before(wrap(script.note("bBefore")))
              .run_after(wrap(script.note("bAfter"))))
    return (Setlist.named("native").drive(first).drive(second)
            .run_after(wrap(script.note("runAfter"))))


def _wire_without_a_subsystem(harness) -> None:
    Setlist.configure(_Drivetrain(), lambda: out_pose(harness.pose()), harness._reset,
                      harness._command)


def _run_direct(harness, auto, script: _Script, max_loops: int = 2000) -> list:
    """start ``auto`` and run Tempo.update() each loop until it finishes:
    ``(speeds, pose, connecting, gate_open)`` per loop."""
    loops = []
    auto.start()
    steps = auto._direct_root._current._members
    while not auto.is_finished() and len(loops) < max_loops:
        script.loop += 1
        Tempo.update()
        speeds = harness._speeds
        loops.append(((speeds.vx, speeds.vy, speeds.omega), harness.pose(),
                      _connecting_for_testing(steps[1]),
                      script.first_poll is not None
                      and script.loop >= script.first_poll + _GATE_LOOPS))
        harness.advance()
    assert auto.is_finished(), "the auto did not finish"
    return loops, steps


def test_a_native_auto_runs_in_order_holds_on_its_gate_and_connects(harness):
    _wire_without_a_subsystem(harness)
    harness.place(_START)
    script = _Script()
    auto = _auto(script)
    loops, steps = _run_direct(harness, auto, script)

    assert script.log == ["aBefore", "aDuring", "aHalf", "bBefore", "bAfter", "runAfter"]
    first_poll = script.first_poll
    assert first_poll is not None
    held = loops[first_poll - 1:first_poll - 1 + _GATE_LOOPS]
    anchor = held[0][1]
    for speeds, pose, connecting, _ in held:
        assert speeds == (0.0, 0.0, 0.0), "the robot moved while its gate was closed"
        assert distance(pose, anchor.x_m, anchor.y_m) < 0.02
        assert not connecting, "the next route started before the gate opened"
    assert any(connecting for _, _, connecting, _ in loops[first_poll - 1 + _GATE_LOOPS:])
    assert _connected_for_testing(steps[1])
    assert len(harness.resets) == 1, "only the first route resets odometry"
    final = loops[-1][1]
    assert distance(final, 6.0, 2.5) < 0.1


def test_the_same_auto_as_commands_makes_the_same_decisions_every_loop(harness):
    _wire_without_a_subsystem(harness)
    harness.place(_START)
    direct_script = _Script()
    direct, _ = _run_direct(harness, _auto(direct_script), direct_script)

    Setlist.configure(harness.drive, lambda: out_pose(harness.pose()), harness._reset,
                      harness._command)
    harness.t = 100.0
    harness.place(_START)
    harness.resets.clear()
    harness.ticks.clear()
    command_script = _Script()
    root = _auto(command_script, wrap=cmd("runOnce"),
                 until=cmd("waitUntil")).command()

    def count_loop():
        command_script.loop += 1

    # the loop counter moves before the root's execute, as it does before
    # Tempo.update().
    original_execute = root.execute

    def execute():
        count_loop()
        original_execute()
    root.execute = execute
    connecting = []

    def watch():
        # the second route step of the commands2 sequence the root compiled.
        connecting.append(_connecting_for_testing(root._current._commands[1]))
    assert harness.run(root, 0, 60.0, watch)

    assert command_script.log == direct_script.log
    commanded = [(t.speeds.vx, t.speeds.vy, t.speeds.omega) for t in harness.ticks]
    assert commanded == [speeds for speeds, _, _, _ in direct]
    assert connecting == [c for _, _, c, _ in direct]
    assert any(connecting)


def _one_route(script: _Script, before=None) -> Composer:
    route = Composer.start_at(_Pose(2.0, 2.0, 0.0)).reset_odometry(True).to(_Point(4.0, 2.0))
    return route.run_before(before or script.note("before"))


def test_a_composer_starts_on_its_own_and_finishes(harness):
    _wire_without_a_subsystem(harness)
    script = _Script()
    route = _one_route(script)
    assert not route.is_finished()
    route.start()
    for _ in range(1000):
        if route.is_finished():
            break
        Tempo.update()
        harness.advance()
    assert route.is_finished()
    assert script.log == ["before"]
    assert distance(harness.pose(), 4.0, 2.0) < 0.1


def test_cancel_and_stop_end_the_auto_at_rest(harness):
    _wire_without_a_subsystem(harness)
    script = _Script()
    auto = Setlist.named("cancelled").drive(_one_route(script))
    auto.start()
    for _ in range(20):
        Tempo.update()
        harness.advance()
    assert not auto.is_finished()
    auto.cancel()
    assert auto.is_finished()
    assert (harness._speeds.vx, harness._speeds.vy, harness._speeds.omega) == (0.0, 0.0, 0.0)
    Tempo.update()

    auto.start()
    assert not auto.is_finished()
    for _ in range(5):
        Tempo.update()
        harness.advance()
    Tempo.stop()
    assert auto.is_finished()


def test_a_start_ends_the_auto_already_running(harness):
    _wire_without_a_subsystem(harness)
    first = Setlist.named("first").drive(_one_route(_Script()))
    second = Setlist.named("second").drive(_one_route(_Script()))
    first.start()
    Tempo.update()
    second.start()
    assert first.is_finished() and not second.is_finished()


def test_a_hook_that_raises_ends_the_auto_and_the_error_stays_out_of_update(harness, capsys):
    _wire_without_a_subsystem(harness)

    def fail():
        raise RuntimeError("intake jammed")
    auto = Setlist.named("raises").drive(_one_route(_Script(), before=fail))
    auto.start()
    for _ in range(10):
        Tempo.update()
        harness.advance()
    assert auto.is_finished()
    Tempo.update()
    printed = capsys.readouterr().err
    assert printed.count('[Tempo] the auto "raises" ended: ') == 1, printed
    assert "threw RuntimeError: intake jammed. The drivetrain is stopped" in printed


def _speeds(harness) -> tuple:
    return (harness._speeds.vx, harness._speeds.vy, harness._speeds.omega)


def _run_until_finished(harness, auto, loops: int = 1000) -> None:
    for _ in range(loops):
        if auto.is_finished():
            return
        Tempo.update()
        harness.advance()


@pytest.mark.parametrize("ending", ["stop", "cancel"])
def test_a_hook_that_ends_its_own_auto_ends_it_after_the_loop(harness, ending):
    """a hook that calls ``Tempo.stop()`` or the auto's ``cancel()`` from
    inside ``Tempo.update()`` ends the auto once the loop is over, at rest."""
    _wire_without_a_subsystem(harness)
    holder: dict = {}

    def end_it():
        if ending == "stop":
            Tempo.stop()
        else:
            holder["auto"].cancel()
    route = (Composer.start_at(_Pose(2.0, 2.0, 0.0)).reset_odometry(True).to(_Point(4.0, 2.0))
             .run(Condition.progress(0.3), end_it))
    auto = Setlist.named(ending).drive(route)
    holder["auto"] = auto
    auto.start()
    for _ in range(500):
        if auto.is_finished():
            break
        Tempo.update()
        harness.advance()
    assert auto.is_finished()
    assert _speeds(harness) == (0.0, 0.0, 0.0)
    assert distance(harness.pose(), 4.0, 2.0) > 0.3, "the auto ended before it arrived"
    Tempo.update()


def test_a_hook_that_starts_another_auto_switches_after_the_loop(harness):
    _wire_without_a_subsystem(harness)
    script = _Script()
    later = Setlist.named("later").drive(_one_route(script))
    first = Setlist.named("first").drive(_one_route(_Script(), before=later.start))
    first.start()
    Tempo.update()
    assert first.is_finished() and not later.is_finished()
    _run_until_finished(harness, later)
    assert later.is_finished()
    assert script.log == ["before"]


def test_a_disabled_robot_ends_the_auto_at_rest(harness):
    _wire_without_a_subsystem(harness)
    auto = Setlist.named("disabled").drive(_one_route(_Script()))
    auto.start()
    for _ in range(20):
        Tempo.update()
        harness.advance()
    assert _speeds(harness) != (0.0, 0.0, 0.0)
    harness.disabled = True
    Tempo.update()
    assert auto.is_finished()
    assert _speeds(harness) == (0.0, 0.0, 0.0)


def _wire_with_a_subsystem(harness) -> None:
    from tempo.wpi.setlist import Setlist as _Setlist
    Setlist.configure(harness.drive, lambda: out_pose(harness.pose()), harness._reset,
                      harness._command)
    _Setlist._set_scheduler_for_testing(harness.scheduler.schedule)


def test_start_schedules_the_auto_when_the_drivetrain_is_a_subsystem(harness):
    """with a commands2 drivetrain, ``start()`` schedules the auto's command,
    which the scheduler runs; ``Tempo.update()`` has nothing to run."""
    _wire_with_a_subsystem(harness)
    script = _Script()
    auto = Setlist.named("scheduled").drive(_one_route(script))
    auto.start()
    root = auto._scheduled_root
    assert harness.scheduler.is_scheduled(root)
    assert not auto.is_finished()
    for _ in range(1000):
        if auto.is_finished():
            break
        Tempo.update()
        harness.scheduler.begin_loop()
        harness.scheduler.loop()
        harness.advance()
    assert auto.is_finished()
    assert script.log == ["before"]
    assert distance(harness.pose(), 4.0, 2.0) < 0.1

    auto.start()
    for _ in range(10):
        harness.scheduler.begin_loop()
        harness.scheduler.loop()
        harness.advance()
    assert not auto.is_finished()
    auto.cancel()
    assert auto.is_finished()
    assert not harness.scheduler.is_scheduled(root)


def test_is_finished_and_cancel_follow_a_run_schedule_began(harness):
    """``is_finished()`` and ``cancel()`` report on the run ``schedule()``
    began, as they do for one ``start()`` began, for a Setlist and for a
    route scheduled on its own."""
    _wire_with_a_subsystem(harness)
    auto = Setlist.named("scheduled").drive(_one_route(_Script()))
    assert not auto.is_finished()
    auto.schedule()
    root = auto._scheduled_root
    for _ in range(10):
        harness.scheduler.begin_loop()
        harness.scheduler.loop()
        harness.advance()
    assert harness.scheduler.is_scheduled(root)
    assert not auto.is_finished()
    auto.cancel()
    assert auto.is_finished()
    assert not harness.scheduler.is_scheduled(root)

    # start() while the run schedule() began is going reports on that run
    auto.schedule()
    harness.scheduler.begin_loop()
    harness.scheduler.loop()
    auto.start()
    assert not auto.is_finished()
    auto.cancel()
    assert auto.is_finished()

    harness.place(_Pose(2.0, 2.0, 0.0))
    route = Composer.start_at(_Pose(2.0, 2.0, 0.0)).reset_odometry(True).to(_Point(3.0, 2.0))
    assert not route.is_finished()
    route.schedule()
    assert not route.is_finished()
    for _ in range(1000):
        if route.is_finished():
            break
        harness.scheduler.begin_loop()
        harness.scheduler.loop()
        harness.advance()
    assert route.is_finished()
    assert distance(harness.pose(), 3.0, 2.0) < 0.1


def test_a_schedule_the_scheduler_refuses_ends_the_run(harness):
    import time
    from tempo.wpi.setlist import Setlist as _Setlist
    _wire_with_a_subsystem(harness)
    # a scheduler that takes nothing, as one refuses a command while disabled
    _Setlist._set_scheduler_for_testing(lambda command: None)
    auto = Setlist.named("refused").drive(_one_route(_Script()))
    auto.schedule()
    assert not auto.is_finished(), "a schedule may start on the scheduler's next loop"
    time.sleep(0.15)
    assert auto.is_finished(), "a root never started nor held has ended"
    auto.schedule()
    auto.cancel()
    assert auto.is_finished(), "cancel() ends a run the scheduler never started"


@pytest.mark.parametrize("subsystem", [False, True])
def test_warmup_builds_what_the_next_start_runs(harness, subsystem):
    import time
    if subsystem:
        _wire_with_a_subsystem(harness)
    else:
        _wire_without_a_subsystem(harness)
    harness.place(_Pose(2.0, 2.0, 0.0))
    auto = Setlist.named("warmed").drive(_one_route(_Script()))
    deadline = time.monotonic() + 20.0
    auto.warmup()
    root = auto._start_root()
    while not root.warm_progress().ready and time.monotonic() < deadline:
        time.sleep(0.01)
        auto.warmup()
    assert root.warm_progress().ready
    auto.start()
    assert auto._start_root() is root
    route = root._routes[0]
    if subsystem:
        harness.scheduler.begin_loop()
        harness.scheduler.loop()
    else:
        Tempo.update()
    assert route._adopted_warm, "the start ran what the warm-up built"
    auto.cancel()



class _Handoff(UserCommand):
    """An arriveWith command that notes handoff as it starts and finishes after five executes."""

    def __init__(self, log: list) -> None:
        super().__init__()
        self._log = log
        self._executes = 0

    def initialize(self) -> None:
        self._executes = 0
        self._log.append("handoff")

    def execute(self) -> None:
        self._executes += 1

    def isFinished(self) -> bool:
        return self._executes >= 5


def test_shared_run_window_decisions(harness):
    import json
    from pathlib import Path

    fixture = json.loads((Path(__file__).parents[2] / "tests/fixtures/sequencing/runWindows.json").read_text())
    _wire_without_a_subsystem(harness)
    for case in fixture["cases"]:
        log = []
        harness.place(_Pose(2, 2, 0))
        started = harness.t
        shape = case.get("shape", "leg")
        start = lambda: log.append("start")  # noqa: E731
        end = lambda: log.append("end")  # noqa: E731
        if shape in ("merged", "setlist"):
            path = (Composer.start_at(_Pose(2, 2, 0)).to(_Point(4, 2))
                    .arrival(Arrival.through(1.0)))
            if shape == "merged":
                path.run(case["from"], case["to"], start, end)
            path.to(_Point(6, 2))
            if shape == "merged":
                route = (path.run(case["point"], lambda: log.append("point"))
                         .run_after(lambda: log.append("after")))
            else:
                route = (Setlist.named("whole drive").drive(path)
                         .run(case["from"], case["to"], start, end)
                         .run(case["point"], lambda: log.append("point"))
                         .run_after(lambda: log.append("after")))
        else:
            route = (Composer.start_at(_Pose(2, 2, 0)).to(_Point(6, 2))
                     .run(case["from"], case["to"], start, end)
                     .run(case["point"], lambda: log.append("point"))
                     .run_after(lambda: log.append("after")))
            if shape == "arriveWith":
                route.arrive_with(_Handoff(log))
            if case["finish"] == "giveUp":
                route.give_up_after(0.2)
            if case["finish"] == "deadline":
                route.give_up_after(0.5)
            if case["finish"] == "endWhen":
                route.end_when(lambda: harness.t - started >= 0.2)
        route.start()
        for _ in range(2000):
            if route.is_finished():
                break
            Tempo.update()
            harness.advance()
            if case["finish"] in ("giveUp", "endWhen"):
                harness.place(_Pose(2, 2, 0))
        assert route.is_finished(), case["name"]
        assert log == case["events"], case["name"]
