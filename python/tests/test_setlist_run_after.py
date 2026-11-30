"""a step's run_after commands belong to a drive that reached its end. A route
whose build failed, whose start failed, that faulted or whose last leg failed
skips them and starts its run_on_failure once; a run that arrives runs them and
starts no recovery."""

from __future__ import annotations

import time

import pytest

pytest.importorskip("commands2")

from tempo import (Arrival, Composer, Control, PathFollower, Setlist, Tempo,  # noqa: E402
                   TempoAutos)
from tempo.tempo_auto import TempoAuto  # noqa: E402
from tempo.types import TempoException  # noqa: E402
from tempo import _console  # noqa: E402
from tempo._geometry import _Point, _Pose, as_pose, out_pose  # noqa: E402
from tempo.wpi.setlist import _connector_for_testing, _route_for_testing  # noqa: E402
from tempo.wpi.tempo_command import TempoCommand  # noqa: E402

from ._robotpy import UserCommand  # noqa: E402
from ._setlist_harness import harness  # noqa: E402,F401  (fixture)

START = _Pose(2.0, 2.0, 0.0)
TARGET = _Point(4.0, 2.0)
NEXT_START = _Pose(4.0, 2.0, 0.0)
NEXT_TARGET = _Point(6.0, 2.0)


@pytest.fixture(autouse=True)
def _unregistered(harness):
    TempoAutos.auto_register(False)


class _Probe(UserCommand):
    """a command that counts its starts."""

    def __init__(self) -> None:
        super().__init__()
        self.starts = 0

    def initialize(self):
        self.starts += 1

    def isFinished(self):
        return True


def _path(start=START, target=TARGET) -> Composer:
    return Composer.start_at(start).reset_odometry(True).to(target)


def _refuse_build(auto) -> None:
    def refuse():
        raise RuntimeError("no route here")

    auto._runtime_start_pose = refuse


def _fault_on_tick(after: int):
    def arm(auto) -> None:
        real, ticks = auto._tick, [0]

        def tick(pose, now):
            ticks[0] += 1
            if ticks[0] > after:
                raise TempoException("the core refused this tick")
            return real(pose, now)

        auto._tick = tick
        auto._is_tick_fault = lambda error: True
    return arm


def _with_runtimes(route, change) -> None:
    """every runtime ``route`` makes from here on goes through ``change``."""
    factory = route._runtime_factory

    def changed(*args):
        auto = factory(*args)
        change(auto)
        return auto

    route._runtime_factory = changed
    route._waits_for_builds = False


def _run_step(harness, compiled, index: int) -> None:
    run, steps, _ = compiled
    def every_loop():
        run.execute()
        time.sleep(0.0005)
    assert harness.run(steps[index], index, 20.0, every_loop, direct=False), "the step never ended"
    for _ in range(5):
        run.execute()


def _first_step(harness, change, after, recover):
    harness.place(START)
    compiled = (Setlist.named("first").drive(_path()).run_on_failure(recover).run_after(after)
                ._compiled_steps_for_testing())
    compiled[0].mark_start(harness.t)
    _with_runtimes(_route_for_testing(compiled[1][0]), change)
    return compiled


FAILED_DRIVES = {"a build that fails": _refuse_build,
                 "a fault on the first tick": _fault_on_tick(0),
                 "a fault partway": _fault_on_tick(10)}


@pytest.mark.parametrize("failure", FAILED_DRIVES)
def test_a_first_route_that_failed_recovers_once_and_runs_no_run_after(failure, harness):
    after, recover = _Probe(), _Probe()
    compiled = _first_step(harness, FAILED_DRIVES[failure], after, recover)
    _run_step(harness, compiled, 0)
    assert after.starts == 0
    assert recover.starts == 1


@pytest.mark.parametrize("failure", FAILED_DRIVES)
def test_a_later_route_that_failed_recovers_once_and_runs_no_run_after(failure, harness):
    harness.place(START)
    first_after, first_recover, second_after, second_recover = (
        _Probe(), _Probe(), _Probe(), _Probe())
    compiled = (Setlist.named("second")
                .drive(_path()).run_on_failure(first_recover).run_after(first_after)
                .drive(_path(NEXT_START, NEXT_TARGET))
                .run_on_failure(second_recover).run_after(second_after)
                ._compiled_steps_for_testing())
    compiled[0].mark_start(harness.t)
    _with_runtimes(_route_for_testing(compiled[1][1]), FAILED_DRIVES[failure])
    _run_step(harness, compiled, 0)
    assert (first_after.starts, first_recover.starts) == (1, 0), "the route before it arrived"
    _run_step(harness, compiled, 1)
    assert second_after.starts == 0
    assert second_recover.starts == 1


def test_a_start_whose_builds_cannot_be_adopted_recovers_once(harness):
    after, recover = _Probe(), _Probe()
    compiled = _first_step(harness, lambda auto: None, after, recover)
    route = _route_for_testing(compiled[1][0])
    route._adoptable = lambda warmed, starting=False: False
    _run_step(harness, compiled, 0)
    assert route._route_done
    assert after.starts == 0
    assert recover.starts == 1


@pytest.mark.parametrize("answer", ("no target", "raises"))
def test_a_start_whose_supplied_target_fails_recovers_once(answer, harness):
    def target():
        if answer == "raises":
            raise RuntimeError("no target to read")
        return None

    harness.place(START)
    after, recover = _Probe(), _Probe()
    compiled = (Setlist.named("supplied").drive(Tempo.to(target))
                .run_on_failure(recover).run_after(after)._compiled_steps_for_testing())
    compiled[0].mark_start(harness.t)
    _run_step(harness, compiled, 0)
    assert after.starts == 0
    assert recover.starts == 1


class _Follower(PathFollower):
    """a custom controller that raises from compute or from end."""

    def __init__(self, raises_in: str) -> None:
        self.raises_in = raises_in
        self.ticks = 0

    def compute(self, ctx):
        self.ticks += 1
        if self.raises_in == "compute" and self.ticks > 5:
            raise ValueError("compute failure")
        return ctx.suggested

    def end(self, interrupted):
        if self.raises_in == "end":
            raise ValueError("cleanup failure")


def _custom_route(raises_in: str) -> Composer:
    return (Composer.start_at(START).reset_odometry(True)
            .control(Control.custom(_Follower(raises_in))).to(TARGET))


def test_a_controller_that_raises_from_compute_fails_the_run(harness):
    harness.place(START)
    after, recover = _Probe(), _Probe()
    compiled = (Setlist.named("controller").drive(_custom_route("compute"))
                .run_on_failure(recover).run_after(after)._compiled_steps_for_testing())
    compiled[0].mark_start(harness.t)
    _run_step(harness, compiled, 0)
    assert (after.starts, recover.starts) == (0, 1)


def test_a_controller_end_that_raises_before_the_last_leg_fails_the_run(harness):
    harness.place(START)
    after, recover = _Probe(), _Probe()
    route = _custom_route("end").to(NEXT_TARGET)
    compiled = (Setlist.named("controller").drive(route).run_on_failure(recover)
                .run_after(after)._compiled_steps_for_testing())
    compiled[0].mark_start(harness.t)
    _run_step(harness, compiled, 0)
    assert (after.starts, recover.starts) == (0, 1)


def test_a_controller_end_that_raises_after_the_last_leg_arrived_fails_nothing(harness, capfd):
    """the robot got there: the leg's and the run's run_after commands run, no
    recovery starts, and the console says what raised, once."""
    harness.place(START)
    leg_after, after, leg_recover, recover = _Probe(), _Probe(), _Probe(), _Probe()
    route = _custom_route("end").run_after(leg_after).run_on_failure(leg_recover)
    compiled = (Setlist.named("controller").drive(route).run_on_failure(recover)
                .run_after(after)._compiled_steps_for_testing())
    compiled[0].mark_start(harness.t)
    _run_step(harness, compiled, 0)
    assert (leg_after.starts, after.starts) == (1, 1)
    assert (leg_recover.starts, recover.starts) == (0, 0)
    _console.flush()
    err = capfd.readouterr().err
    line = ("[Tempo] custom controller cleanup failed: ValueError: cleanup failure; "
            "the route's last leg had already ended")
    assert err.count(line) == 1, err
    assert "auto tick failed" not in err


def test_a_controller_end_that_raises_ahead_of_a_wait_fails_the_run(harness, capfd):
    """the leg before the last gives up ahead of a pause and its controller's
    end() raises: the last leg never drives, so the run has failed."""
    harness.place(START)
    after, recover = _Probe(), _Probe()
    route = (_custom_route("end").give_up_after(0.2).arrival(Arrival.pause(1.0)).to(NEXT_TARGET))
    compiled = (Setlist.named("ahead of a wait").drive(route).run_on_failure(recover)
                .run_after(after)._compiled_steps_for_testing())
    compiled[0].mark_start(harness.t)
    _run_step(harness, compiled, 0)
    assert (after.starts, recover.starts) == (0, 1)
    assert harness.pose().x_m < TARGET.x_m, "the last leg never drove"
    _console.flush()
    err = capfd.readouterr().err
    line = "[Tempo] auto tick failed: custom controller failed: ValueError: cleanup failure"
    assert err.count(line) == 1, err
    assert "last leg had already ended" not in err


@pytest.mark.parametrize("ending, pause", (("gives up", True), ("arrives", True),
                                           ("gives up", False)))
def test_a_controller_end_that_raises_starts_no_recovery_for_the_next_leg(
        ending, pause, harness):
    """the core's index can already be on the next leg when the controller's
    end() raises. That leg never drove and the leg that ended is over, so
    neither starts a recovery for the fault. A leg that gave up has started
    its own, once, and the run recovers once."""
    harness.place(START)
    ended, unstarted, whole, after = _Probe(), _Probe(), _Probe(), _Probe()
    route = _custom_route("end")
    if ending == "gives up":
        route.give_up_after(0.2)
    route.run_on_failure(ended)
    if pause:
        route.arrival(Arrival.pause(1.0))
    route.to(NEXT_TARGET).run_on_failure(unstarted)
    compiled = (Setlist.named(f"{ending} {pause}").drive(route).run_on_failure(whole)
                .run_after(after)._compiled_steps_for_testing())
    compiled[0].mark_start(harness.t)
    _run_step(harness, compiled, 0)
    assert (ended.starts, unstarted.starts) == (1 if ending == "gives up" else 0, 0)
    assert (whole.starts, after.starts) == (1, 0)


def test_a_fault_while_waiting_starts_no_recovery_for_the_leg_after_it(harness):
    """the first leg arrives and the tick refused during the pause lands with
    the core's index on the second leg."""
    harness.place(START)
    arrived, unstarted, whole, after, seen = _Probe(), _Probe(), _Probe(), _Probe(), []
    route = (_path().run_on_failure(arrived).arrival(Arrival.pause(1.0))
             .to(NEXT_TARGET).run_on_failure(unstarted))
    compiled = (Setlist.named("while waiting").drive(route).run_on_failure(whole)
                .run_after(after)._compiled_steps_for_testing())
    compiled[0].mark_start(harness.t)

    def refuse_while_waiting(auto) -> None:
        real = auto._tick

        def tick(pose, now):
            if auto.phase is TempoAuto.Phase.WAITING:
                seen.append(auto._current_segment)
                raise TempoException("the core refused this tick")
            return real(pose, now)

        auto._tick = tick
        auto._is_tick_fault = lambda error: True

    _with_runtimes(_route_for_testing(compiled[1][0]), refuse_while_waiting)
    _run_step(harness, compiled, 0)
    assert seen == [1]
    assert (arrived.starts, unstarted.starts) == (0, 0)
    assert (whole.starts, after.starts) == (1, 0)


class _Held(_Probe):
    """a command that runs until it is ended."""

    def isFinished(self):
        return False


def _refuse_in(phase):
    """the first tick that finds the core in ``phase`` is refused; returns the
    arming call and the legs it was refused on."""
    seen = []

    def arm(auto) -> None:
        real = auto._tick

        def tick(pose, now):
            if auto.phase is phase:
                seen.append(auto._current_segment)
                raise TempoException("the core refused this tick")
            return real(pose, now)

        auto._tick = tick
        auto._is_tick_fault = lambda error: True
    return arm, seen


def test_a_fault_in_a_first_legs_run_before_starts_only_the_runs_recovery(harness):
    harness.place(START)
    leg, whole, after = _Probe(), _Probe(), _Probe()
    route = _path().run_before(_Held()).run_on_failure(leg)
    compiled = (Setlist.named("before driving").drive(route).run_on_failure(whole)
                .run_after(after)._compiled_steps_for_testing())
    compiled[0].mark_start(harness.t)
    arm, seen = _refuse_in(TempoAuto.Phase.PRE_BLOCKING)
    _with_runtimes(_route_for_testing(compiled[1][0]), arm)
    _run_step(harness, compiled, 0)
    assert seen == [0]
    assert (leg.starts, whole.starts, after.starts) == (0, 1, 0)


def test_a_fault_in_a_later_legs_run_before_starts_only_the_runs_recovery(harness):
    harness.place(START)
    first, second, whole, after = _Probe(), _Probe(), _Probe(), _Probe()
    route = (_path().run_on_failure(first)
             .to(NEXT_TARGET).run_before(_Held()).run_on_failure(second))
    compiled = (Setlist.named("before leg two").drive(route).run_on_failure(whole)
                .run_after(after)._compiled_steps_for_testing())
    compiled[0].mark_start(harness.t)
    arm, seen = _refuse_in(TempoAuto.Phase.PRE_BLOCKING)
    _with_runtimes(_route_for_testing(compiled[1][0]), arm)
    _run_step(harness, compiled, 0)
    assert seen == [1]
    assert (first.starts, second.starts) == (0, 0)
    assert (whole.starts, after.starts) == (1, 0)


def test_a_fault_after_a_leg_arrived_starts_only_the_runs_recovery(harness):
    """the leg has arrived and holds in its run_after when the tick is
    refused."""
    harness.place(START)
    leg, whole, after = _Probe(), _Probe(), _Probe()
    route = _path().run_after(_Held()).run_on_failure(leg).to(NEXT_TARGET)
    compiled = (Setlist.named("arrived").drive(route).run_on_failure(whole)
                .run_after(after)._compiled_steps_for_testing())
    compiled[0].mark_start(harness.t)
    arm, seen = _refuse_in(TempoAuto.Phase.POST_BLOCKING)
    _with_runtimes(_route_for_testing(compiled[1][0]), arm)
    _run_step(harness, compiled, 0)
    assert seen == [0]
    assert (leg.starts, whole.starts, after.starts) == (0, 1, 0)


@pytest.mark.parametrize("fault", ("the first tick is refused", "the first compute raises"))
def test_a_first_leg_faulted_before_any_tick_starts_only_the_runs_recovery(fault, harness):
    harness.place(START)
    leg, whole, after = _Probe(), _Probe(), _Probe()
    if fault == "the first compute raises":
        follower = _Follower("compute")
        follower.ticks = 5
        route = (Composer.start_at(START).reset_odometry(True)
                 .control(Control.custom(follower)).to(TARGET).run_on_failure(leg))
    else:
        route = _path().run_on_failure(leg)
    compiled = (Setlist.named("no tick").drive(route).run_on_failure(whole)
                .run_after(after)._compiled_steps_for_testing())
    compiled[0].mark_start(harness.t)
    if fault == "the first tick is refused":
        _with_runtimes(_route_for_testing(compiled[1][0]), _fault_on_tick(0))
    _run_step(harness, compiled, 0)
    assert (leg.starts, whole.starts, after.starts) == (0, 1, 0)


def test_a_leg_driving_when_its_controller_raises_starts_its_recovery_once(harness):
    harness.place(START)
    leg, whole, after = _Probe(), _Probe(), _Probe()
    route = _custom_route("compute").run_on_failure(leg)
    compiled = (Setlist.named("driving").drive(route).run_on_failure(whole)
                .run_after(after)._compiled_steps_for_testing())
    compiled[0].mark_start(harness.t)
    _run_step(harness, compiled, 0)
    assert (leg.starts, whole.starts, after.starts) == (1, 1, 0)


def _miss_the_last_leg(auto) -> None:
    """the core reports the last leg as missed once it has ended, with no
    failure recorded."""
    real_tick = auto._tick

    def tick(pose, now):
        native = auto._native_rt
        if not hasattr(native, "_reports_a_miss"):
            native._reports_a_miss = True
            real_missed = native.missed_segments
            native.missed_segments = lambda: (
                real_missed() if native.phase_code() == 2 else [len(native._segments) - 1])
            auto.missed_segments = lambda: len(native.missed_segments())
        return real_tick(pose, now)

    auto._tick = tick


@pytest.mark.parametrize("raises", (False, True))
def test_a_controller_end_on_a_missed_last_leg_changes_nothing(raises, harness, capfd):
    """a last leg that was only missed runs the leg's and the run's run_after
    and starts the run's recovery for the miss, whether or not its controller's
    end() raises. The leg's own recovery stays for a leg that failed."""
    harness.place(START)
    leg_after, after, leg_recover, recover = _Probe(), _Probe(), _Probe(), _Probe()
    route = (_custom_route("end" if raises else "nothing")
             .run_after(leg_after).run_on_failure(leg_recover))
    compiled = (Setlist.named("missed").drive(route).run_on_failure(recover)
                .run_after(after)._compiled_steps_for_testing())
    compiled[0].mark_start(harness.t)
    _with_runtimes(_route_for_testing(compiled[1][0]), _miss_the_last_leg)
    _run_step(harness, compiled, 0)
    assert (leg_after.starts, after.starts) == (1, 1)
    assert (leg_recover.starts, recover.starts) == (0, 1)
    _console.flush()
    err = capfd.readouterr().err
    line = ("[Tempo] custom controller cleanup failed: ValueError: cleanup failure; "
            "the route's last leg had already ended")
    assert err.count(line) == (1 if raises else 0), err
    assert "auto tick failed" not in err


def test_a_faulted_drive_ends_its_route_and_the_next_step_runs(harness, capfd):
    harness.place(START)
    first_after, second_after = _Probe(), _Probe()
    compiled = (Setlist.named("next step").drive(_path()).run_after(first_after)
                .drive(_path(NEXT_START, NEXT_TARGET)).run_after(second_after)
                ._compiled_steps_for_testing())
    compiled[0].mark_start(harness.t)
    _with_runtimes(_route_for_testing(compiled[1][0]), _fault_on_tick(3))
    _run_step(harness, compiled, 0)
    _run_step(harness, compiled, 1)
    assert (first_after.starts, second_after.starts) == (0, 1)
    _console.flush()
    err = capfd.readouterr().err
    line = ("[Tempo] auto tick failed: the core refused this tick; "
            "commanding zero and ending this route")
    assert err.count(line) == 1, err
    assert "ending the auto" not in err


def _fault_after_a_failed_leg(faulted_on: list):
    """the tick five loops after a leg failed raises, on whichever leg drives."""
    def arm(auto) -> None:
        real, since = auto._tick, [0]

        def tick(pose, now):
            if auto._failed_segment_indices():
                since[0] += 1
                if since[0] > 5:
                    faulted_on.append(auto._current_segment)
                    raise TempoException("the core refused this tick")
            return real(pose, now)

        auto._tick = tick
        auto._is_tick_fault = lambda error: True
    return arm


def test_a_fault_on_a_later_leg_starts_no_recovery_again(harness):
    """leg 1 gives up and starts its own and the run's recovery, both of which
    finish. A fault on leg 2 starts neither again."""
    harness.place(START)
    leg, whole, after, faulted_on = _Probe(), _Probe(), _Probe(), []
    route = (Composer.start_at(START).reset_odometry(True).limits(0.2, 0.5, 1.0)
             .to(_Point(6.0, 2.0)).give_up_after(0.4).run_on_failure(leg)
             .to(_Point(6.0, 2.5)))
    compiled = (Setlist.named("leg then fault").drive(route).run_on_failure(whole)
                .run_after(after)._compiled_steps_for_testing())
    compiled[0].mark_start(harness.t)
    _with_runtimes(_route_for_testing(compiled[1][0]), _fault_after_a_failed_leg(faulted_on))
    _run_step(harness, compiled, 0)
    assert faulted_on == [1]
    assert (leg.starts, whole.starts, after.starts) == (1, 1, 0)


def test_a_fault_as_a_leg_fails_starts_its_recovery_once(harness):
    """the leg's give-up time ends a custom controller whose end() raises, so
    the leg's failure and the fault land on the same leg."""
    harness.place(START)
    leg, whole, after = _Probe(), _Probe(), _Probe()
    route = (Composer.start_at(START).reset_odometry(True).limits(0.2, 0.5, 1.0)
             .control(Control.custom(_Follower("end")))
             .to(_Point(6.0, 2.0)).give_up_after(0.4).run_on_failure(leg))
    compiled = (Setlist.named("leg and fault").drive(route).run_on_failure(whole)
                .run_after(after)._compiled_steps_for_testing())
    compiled[0].mark_start(harness.t)
    _run_step(harness, compiled, 0)
    assert (leg.starts, whole.starts, after.starts) == (1, 1, 0)


def test_a_fault_starts_the_recovery_of_the_leg_it_stopped_on(harness):
    harness.place(START)
    first, second, after = _Probe(), _Probe(), _Probe()
    route = (Composer.start_at(START).reset_odometry(True)
             .to(TARGET).run_on_failure(first)
             .to(NEXT_TARGET).run_on_failure(second))
    compiled = Setlist.named("legs").drive(route).run_after(after)._compiled_steps_for_testing()
    compiled[0].mark_start(harness.t)

    def fault_on_leg_two(auto) -> None:
        real = auto._tick

        def tick(pose, now):
            if auto._current_segment == 1:
                raise TempoException("the core refused this tick")
            return real(pose, now)

        auto._tick = tick
        auto._is_tick_fault = lambda error: True

    _with_runtimes(_route_for_testing(compiled[1][0]), fault_on_leg_two)
    _run_step(harness, compiled, 0)
    assert (first.starts, second.starts, after.starts) == (0, 1, 0)


def test_a_route_command_that_faults_starts_its_legs_recovery_once(harness):
    harness.place(START)
    recover = _Probe()
    route = _path().run_on_failure(recover)
    arm = _fault_on_tick(3)

    def factory():
        auto = route._new_runtime_for_testing()
        arm(auto)
        return auto

    command = TempoCommand(
        harness.drive, lambda: out_pose(harness.pose()),
        lambda pose: harness.place(as_pose(pose)), harness._command,
        factory, "authored", _clock=lambda: harness.t, _scheduler=harness.scheduler)
    command._waits_for_builds = False
    assert harness.run(command, every_loop=lambda: time.sleep(0.0005))
    harness.run_scheduled(0.5)
    assert recover.starts == 1


def test_a_connecting_drive_that_faults_fails_its_run(harness):
    harness.place(START)
    first_after, recover, after = _Probe(), _Probe(), _Probe()
    compiled = (Setlist.named("join fault").drive(_path()).run_after(first_after)
                .drive(_path(_Pose(4.0, 4.0, 0.0), _Point(6.0, 4.0)))
                .run_on_failure(recover).run_after(after)._compiled_steps_for_testing())
    run, steps, _ = compiled
    run.mark_start(harness.t)
    _run_step(harness, compiled, 0)
    armed = []

    def every_loop():
        run.execute()
        connector = _connector_for_testing(steps[1])
        if not armed and connector is not None and connector._auto is not None:
            armed.append(connector)
            _fault_on_tick(0)(connector._auto)
        time.sleep(0.0005)

    assert harness.run(steps[1], 1, 20.0, every_loop, direct=False)
    for _ in range(5):
        run.execute()
    assert armed, "the step drove no connecting drive"
    assert _route_for_testing(steps[1])._auto is None, "the route never drives"
    assert (recover.starts, after.starts) == (1, 0)


def test_a_route_interrupted_after_a_fault_starts_no_recovery(harness):
    after, recover = _Probe(), _Probe()
    compiled = _first_step(harness, _fault_on_tick(0), after, recover)
    run, steps, _ = compiled
    route = _route_for_testing(steps[0])
    steps[0].initialize()
    deadline = time.monotonic() + 10.0
    while not route._faulted and time.monotonic() < deadline:
        route.execute()
        time.sleep(0.0005)
    assert route._faulted
    steps[0].end(True)
    run.execute()
    assert (recover.starts, after.starts) == (0, 0)


def test_a_run_that_arrives_runs_run_after_and_no_recovery(harness):
    after, recover = _Probe(), _Probe()
    compiled = _first_step(harness, lambda auto: None, after, recover)
    _run_step(harness, compiled, 0)
    assert (after.starts, recover.starts) == (1, 0)


def test_a_run_that_arrives_after_one_that_failed_runs_run_after(harness):
    after, recover = _Probe(), _Probe()
    arms = [_refuse_build]
    compiled = _first_step(harness, lambda auto: arms and arms[0](auto), after, recover)
    _run_step(harness, compiled, 0)
    assert (after.starts, recover.starts) == (0, 1)
    arms.clear()
    harness.place(START)
    compiled[0].mark_start(harness.t)
    _run_step(harness, compiled, 0)
    assert after.starts == 1, "a failure is the run's own, and the next run owes nothing to it"
    assert recover.starts == 1
