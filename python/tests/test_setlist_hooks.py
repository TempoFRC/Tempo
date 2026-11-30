"""route hooks run as part of their route: their subsystems belong to the auto,
a conflict with a concurrent step fails the freeze, and no hook reaches the
scheduler, so none can interrupt the auto that runs it. Mirrors the Java
``SetlistHookTest``; the tests after ``enabled_scheduler`` run through the real
commands2 scheduler."""

import pytest

# the robotpy stack is optional; CI installs pytest only. These tests import it at
# module scope, so collection must skip rather than error when it is absent.
pytest.importorskip("commands2")

import math

import commands2

from tempo import Composer, Condition, Setlist
from tempo._geometry import _Point, _Pose

from ._setlist_harness import DT, harness  # noqa: F401  (fixture)
from ._robotpy import (CANCEL_INCOMING, CANCEL_SELF, UserCommand, UserSubsystem, call, cmd,
                       interruption_of, name_of, requirements_of, runs_disabled, scheduler,
                       set_autonomous, set_enabled)  # noqa: E402


class Intake(UserSubsystem):
    pass


class Arm(UserSubsystem):
    pass


class Leds(UserSubsystem):
    pass


class _Named(UserSubsystem):
    """a subsystem whose name is given, not taken from its class."""

    def __init__(self, name):
        super().__init__()
        self._name = name

    def getName(self):
        return self._name


class _Probe(UserCommand):
    """a command that records its lifecycle against the harness clock."""

    def __init__(self, harness, name, finish_after, *requirements):
        super().__init__()
        self._harness = harness
        self.events = []
        self.started_at = math.nan
        self.executes = 0
        self.finish_after = finish_after
        self.setName(name)
        self.addRequirements(*requirements)

    def initialize(self):
        self.events.append("initialize")
        self.executes = 0
        self.started_at = self._harness.t

    def execute(self):
        self.executes += 1

    def isFinished(self):
        return self.finish_after >= 0 and self.executes >= self.finish_after

    def end(self, interrupted):
        self.events.append("interrupted" if interrupted else "finished")

    def getInterruptionBehavior(self):
        return (CANCEL_INCOMING
                if getattr(self, "cancel_incoming", False)
                else CANCEL_SELF)

    def runsWhenDisabled(self):
        return getattr(self, "disabled", False)


@pytest.fixture
def intake(harness):
    return Intake()


def _route():
    return Composer.start_at(_Pose(2, 2, 0)).reset_odometry(True)


def test_hook_subsystems_belong_to_the_route_and_the_auto(harness, intake):
    spin = _Probe(harness, "spin", -1, intake)
    path = _route().to(_Point(6, 2)).run(0, 1, spin)
    auto = Setlist.named("owned").drive(path)
    assert intake in auto._requirements_for_testing()
    assert harness.drive in auto._requirements_for_testing()
    command = auto._compiled_routes_for_testing()[0]
    assert intake in requirements_of(command)
    assert harness.drive in requirements_of(command)


def test_a_hook_that_shares_a_subsystem_with_a_concurrent_step_fails_the_freeze_naming_both(
        harness, intake):
    spin = _Probe(harness, "spin", -1, intake)
    stow = _Probe(harness, "stow", 1, intake)
    path = _route().to(_Point(6, 2)).to(_Point(6, 4)).run(0, 1, spin)
    auto = Setlist.named("conflict").parallel(path, stow)
    with pytest.raises(ValueError) as error:
        auto._freeze()
    assert str(error.value) == (
        "concurrent Setlist steps share a requirement: run command 'spin'"
        " on the way to waypoint 2 of the route from (2.00, 2.00) and the command 'stow'"
        " both require"
        " Intake")
    assert not path.is_frozen(), "a failed freeze leaves the route authorable"


def test_a_recovery_is_checked_against_concurrent_steps_too(harness, intake):
    recover = _Probe(harness, "recover", 1, intake)
    path = _route().to(_Point(6, 2)).run_on_failure(recover)
    auto = Setlist.named("recovery conflict").deadline(path, _Probe(harness, "hold", -1, intake))
    with pytest.raises(ValueError, match="run_on_failure command 'recover' on the way to"
                                         " waypoint 1"):
        auto._freeze()


def test_a_hook_that_requires_the_drivetrain_fails_the_freeze(harness):
    path = _route().to(_Point(6, 2)).run_before(_Probe(harness, "scoot", 1, harness.drive))
    with pytest.raises(ValueError) as error:
        Setlist.named("drive hook").drive(path)._freeze()
    assert str(error.value) == (
        "[Tempo] run_before command 'scoot' on the way to waypoint 1 of the route from (2.00, 2.00)"
        " requires the drivetrain, which its route already drives")
    direct = _route().to(_Point(6, 2)).run_after(_Probe(harness, "scoot", 1, harness.drive))
    scheduled = []
    Setlist._set_scheduler_for_testing(scheduled.append)
    with pytest.raises(ValueError, match="requires the drivetrain"):
        direct.schedule()
    assert scheduled == []


def test_a_route_hook_and_a_later_step_on_the_same_subsystem_both_run(harness, intake):
    """a route whose run hook needs the intake, followed by a step that
    needs it too: a hook scheduled on its own would cancel the auto that
    requires the intake, so both have to run inside it."""
    spin = _Probe(harness, "spin", -1, intake)
    stow = _Probe(harness, "stow", 3, intake)
    path = _route().to(_Point(5, 2)).run(0, 1, spin)
    auto = Setlist.named("intake then stow").drive(path).then(stow)
    auto._freeze()
    assert intake in auto._requirements_for_testing()

    compiled = harness.run_steps(auto)
    assert len(compiled[1]) == 2
    assert spin.events == ["initialize", "interrupted"], "the run hook lasts until its route ends"
    assert spin.executes > 10
    assert stow.events == ["initialize", "finished"]
    assert stow.started_at > spin.started_at


def test_run_before_and_run_after_block_the_route(harness, intake):
    before = _Probe(harness, "before", 25, intake)
    after = _Probe(harness, "after", 25)
    path = _route().to(_Point(4, 2)).run_before(before).run_after(after)
    command = Setlist.named("blocking").drive(path).command()
    assert harness.run(command)

    assert before.events == ["initialize", "finished"]
    assert after.events == ["initialize", "finished"]
    before_ends = before.started_at + 25 * DT
    for tick in harness.ticks:
        if tick.t < before_ends - 1e-9:
            assert tick.pose.x_m == pytest.approx(2.0, abs=1e-6), "the robot moved during run_before"
    assert harness.t >= after.started_at + 25 * DT, "the route finished before its run_after"


def test_run_fires_on_its_trigger(harness):
    halfway = _Probe(harness, "halfway", 1)
    path = _route().to(_Point(6, 2)).run(Condition.progress(0.5), halfway)
    command = Setlist.named("progress").drive(path).command()
    x_at_fire = []

    def watch():
        if not x_at_fire and halfway.events:
            x_at_fire.append(harness.pose().x_m)

    assert harness.run(command, 0, 20.0, watch)
    assert halfway.events == ["initialize", "finished"]
    assert x_at_fire[0] == pytest.approx(4.0, abs=0.3)


def _run_to_the_end(harness, required):
    """x where the trigger fired (NaN if it never did) and how long the route
    ran."""
    late = _Probe(harness, "late", 1)
    path = _route()
    leg = path.to(_Point(6, 2)).run(Condition.progress(0.995), late)
    if required:
        leg
    leg.give_up_after(10.0)
    harness.place(_Pose(2, 2, 0))
    command = Setlist.named("held" if required else "free").drive(path).command()
    start = harness.t
    x_at_fire = []

    def watch():
        if not x_at_fire and late.events:
            x_at_fire.append(harness.pose().x_m)

    assert harness.run(command, 0, 20.0, watch)
    return (x_at_fire[0] if x_at_fire else math.nan), harness.t - start


def test_a_progress_trigger_fires_on_an_arrival_within_tolerance(harness):
    """a trigger at 99.5% of a 4 m leg needs the robot within 2 cm, closer than
    the 5 cm arrival tolerance. An arrival within the tolerance reaches the end
    of the path, so the trigger fires on arriving, required or not."""
    for required in (False, True):
        x, _ = _run_to_the_end(harness, required)
        assert not math.isnan(x), f"required={required}: the trigger never fired"
        assert x >= 6 - 0.05 - 1e-6, f"required={required}: fired at x = {x}"


def test_a_recovery_outlives_its_route_in_a_tail_that_releases_the_drivetrain(harness, intake):
    """the auto's steps finish while a recovery runs: the auto ends, releasing
    the drivetrain, and a tail holding only the recovery's subsystem carries it
    on without starting it again."""
    spin = _Probe(harness, "spin", -1, intake)
    recover = _Probe(harness, "recover", 50, intake)
    path = (_route().limits(0.15, 0.5, 1.0).to(_Point(6, 2)).run(0, 1, spin)
            .give_up_after(0.4).run_on_failure(recover))
    command = Setlist.named("recovering").drive(path).command()
    assert harness.run(command)
    auto_ended = harness.t

    assert spin.events == ["initialize", "interrupted"], (
        "the recovery takes the intake from the run hook")
    assert recover.events == ["initialize"], "the recovery is still running"
    assert len(harness.scheduler.scheduled) == 1
    tail = harness.scheduler.scheduled[0]
    assert set(requirements_of(tail)) == {intake}, (
        "the tail holds the recovery's subsystem and not the drivetrain")

    harness.run_scheduled(5.0)
    assert recover.events == ["initialize", "finished"], (
        "the tail carries the recovery on without starting it again")
    assert recover.executes >= 50
    assert harness.t > auto_ended, "the recovery finished after the auto"


def test_a_recovery_that_never_ends_leaves_the_drivetrain_free_when_the_steps_finish(harness):
    leds = Leds()
    blink = _Probe(harness, "blink", -1, leds)
    path = (_route().limits(0.15, 0.5, 1.0).to(_Point(6, 2))
            .give_up_after(0.4).run_on_failure(blink))
    command = Setlist.named("blinking").drive(path).command()
    assert harness.run(command), "the auto finished with its steps"
    tail = harness.scheduler.scheduled[0]
    assert harness.drive not in requirements_of(tail)
    harness.run_scheduled(2.0)
    assert harness.scheduler.is_scheduled(tail), "the recovery still runs"
    assert blink.events == ["initialize"]
    harness.scheduler.cancel(tail)
    assert blink.events == ["initialize", "interrupted"]


def _two_recoveries(first, second):
    """a route whose two legs both give up, starting ``first`` and then
    ``second``."""
    return (_route().limits(0.15, 0.5, 1.0)
            .to(_Point(6, 2)).give_up_after(0.4).run_on_failure(first)
            .to(_Point(6, 4)).give_up_after(0.4).run_on_failure(second))


def test_each_recovery_goes_on_in_its_own_tail(harness, intake):
    """two recoveries still running when the steps finish go on in a tail
    each, holding only that recovery's subsystems and answering for its name,
    its interruption behavior and whether it runs disabled."""
    leds = Leds()
    recover = _Probe(harness, "recover", -1, intake)
    blink = _Probe(harness, "blink", -1, leds)
    blink.cancel_incoming = True
    blink.disabled = True
    command = Setlist.named("two recoveries").drive(_two_recoveries(recover, blink)).command()
    assert harness.run(command)

    assert len(harness.scheduler.scheduled) == 2
    intake_tail, leds_tail = harness.scheduler.scheduled
    assert name_of(intake_tail) == "recover"
    assert set(requirements_of(intake_tail)) == {intake}
    assert (interruption_of(intake_tail)
            == CANCEL_SELF)
    assert not runs_disabled(intake_tail)
    assert name_of(leds_tail) == "blink"
    assert set(requirements_of(leds_tail)) == {leds}
    assert (interruption_of(leds_tail)
            == CANCEL_INCOMING)
    assert runs_disabled(leds_tail)
    assert recover.events == ["initialize"]
    assert blink.events == ["initialize"]


def test_a_driver_command_ends_only_the_recovery_on_its_subsystem(harness, intake):
    """after the auto, a driver command on the intake ends the intake's
    recovery and leaves the other running; an operator command on the
    subsystem of a recovery that refuses interruption does not start."""
    leds = Leds()
    recover = _Probe(harness, "recover", -1, intake)
    blink = _Probe(harness, "blink", -1, leds)
    blink.cancel_incoming = True
    command = Setlist.named("two recoveries").drive(_two_recoveries(recover, blink)).command()
    assert harness.run(command)
    leds_tail = harness.scheduler.scheduled[1]

    driver = _Probe(harness, "driver", -1, intake)
    harness.scheduler.schedule(driver)
    harness.scheduler.loop()
    assert recover.events == ["initialize", "interrupted"]
    assert driver.events == ["initialize"]
    assert blink.events == ["initialize"]
    assert harness.scheduler.is_scheduled(leds_tail)

    operator = _Probe(harness, "operator", -1, leds)
    harness.scheduler.schedule(operator)
    harness.scheduler.loop()
    assert harness.scheduler.refused == [operator]
    assert operator.events == []
    assert blink.events == ["initialize"]


def test_the_auto_command_carries_the_setlists_name(harness):
    path = _route().to(_Point(4, 2))
    assert name_of(Setlist.named("Left two piece").drive(path).command()) == "Left two piece"


def test_an_auto_inside_a_larger_command_runs_its_recoveries_to_the_end(harness, intake):
    recover = _Probe(harness, "recover", 50, intake)
    path = (_route().limits(0.15, 0.5, 1.0).to(_Point(6, 2))
            .give_up_after(0.4).run_on_failure(recover))
    command = Setlist.named("inside").drive(path).command()
    assert harness.run(command, 0, 20.0, None, direct=False)
    assert harness.scheduler.scheduled == [], "nothing was handed to the scheduler"
    assert recover.events == ["initialize", "finished"]


def test_a_recovery_keeps_running_into_the_next_route_until_a_hook_needs_its_subsystem(
        harness, intake):
    recover = _Probe(harness, "recover", -1, intake)
    grab = _Probe(harness, "grab", -1, intake)
    stuck = (_route().limits(0.15, 0.5, 1.0).to(_Point(3, 2))
             .give_up_after(0.4).run_on_failure(recover))
    following = (Composer.start_at(_Pose(3, 2, 0)).to(_Point(3, 4))
                 .to(_Point(3, 6)).run(0, 1, grab))
    auto = Setlist.named("recovery then grab").drive(stuck).drive(following)

    compiled = harness.run_steps(auto)
    assert recover.events == ["initialize", "interrupted"], "the second route's hook takes the intake"
    assert grab.started_at > harness.ticks[harness.route_start(1)].t, (
        "the recovery ran on into the second route")
    assert grab.events == ["initialize", "interrupted"]
    assert compiled[0].idle()


def test_interrupting_the_auto_ends_its_hooks_and_recoveries(harness, intake):
    spin = _Probe(harness, "spin", -1, intake)
    recover = _Probe(harness, "recover", -1, commands2.Subsystem())
    path = (_route().limits(0.15, 0.5, 1.0).to(_Point(3, 2))
            .give_up_after(0.3).run_on_failure(recover)
            .to(_Point(3, 4)).run(0, 1, spin))
    command = Setlist.named("interrupted").drive(path).command()
    assert not harness.run(command, 0, 1.5)
    assert recover.events == ["initialize", "interrupted"]
    assert spin.events == ["initialize", "interrupted"]


def test_a_recovery_used_again_as_a_step_is_taken_over_not_run_twice(harness):
    recover = _Probe(harness, "recover", 30)
    stuck = (_route().limits(0.15, 0.5, 1.0).to(_Point(3, 2))
             .give_up_after(0.3).run_on_failure(recover))
    auto = Setlist.named("recover then again").drive(stuck).then(recover)
    compiled = harness.run_steps(auto)
    assert recover.events == ["initialize", "interrupted", "initialize", "finished"]
    assert compiled[0].idle()


def test_a_recovery_used_again_as_a_hook_is_taken_over_not_run_twice(harness):
    recover = _Probe(harness, "recover", -1)
    stuck = (_route().limits(0.15, 0.5, 1.0).to(_Point(3, 2))
             .give_up_after(0.3).run_on_failure(recover))
    following = Composer.start_at(_Pose(3, 2, 0)).to(_Point(3, 4)).run(0, 1, recover)
    harness.run_steps(Setlist.named("recover then hook").drive(stuck).drive(following))
    assert recover.events == ["initialize", "interrupted", "initialize", "interrupted"]


def test_a_recovery_that_refuses_interruption_refuses_a_later_step(harness, intake, capsys):
    hold = _Probe(harness, "hold", -1, intake)
    hold.cancel_incoming = True
    stow = _Probe(harness, "stow", 1, intake)
    stuck = (_route().limits(0.15, 0.5, 1.0).to(_Point(3, 2))
             .give_up_after(0.3).run_on_failure(hold))
    harness.run_steps(Setlist.named("held").drive(stuck).then(stow))
    assert stow.events == [], f"the refused step ran: {stow.events}"
    assert hold.events == ["initialize"]
    assert ("[Tempo] command 'stow' did not start: 'hold' is running and cannot be"
            " interrupted") in capsys.readouterr().err


def test_a_hook_that_refuses_interruption_refuses_a_later_hook(harness, intake, capsys):
    hold = _Probe(harness, "hold", -1, intake)
    hold.cancel_incoming = True
    grab = _Probe(harness, "grab", -1, intake)
    path = _route().to(_Point(4, 2)).run(0.0, hold).to(_Point(4, 4)).run(0.0, grab)
    command = Setlist.named("hooks").drive(path).command()
    assert harness.run(command)
    assert grab.events == [], f"the refused hook ran: {grab.events}"
    assert hold.events == ["initialize", "interrupted"]
    assert ("[Tempo] command 'grab' did not start: 'hold' is running and cannot be"
            " interrupted") in capsys.readouterr().err


def test_a_conflict_on_several_subsystems_names_them_in_order(harness):
    """six shared subsystems, made in the reverse of their name order and
    required in a scrambled one: however the requirement sets iterate, the
    message names them sorted."""
    made = [_Named(name) for name in ("Wrist", "Shooter", "Pivot", "Hood", "Feeder", "Arm")]
    scrambled = [made[i] for i in (2, 5, 0, 3, 1, 4)]
    both = _Probe(harness, "both", -1, *scrambled)
    other = _Probe(harness, "other", 1, *reversed(scrambled))
    path = _route().to(_Point(6, 2)).run(0, 1, both)
    with pytest.raises(ValueError) as error:
        Setlist.named("six shared").parallel(path, other)._freeze()
    assert str(error.value) == (
        "concurrent Setlist steps share a requirement: run command 'both'"
        " on the way to waypoint 1 of the route from (2.00, 2.00) and the command 'other'"
        " both require"
        " Arm, Feeder, Hood, Pivot, Shooter, Wrist")


def _hand_built(harness, path):
    from tempo.wpi.tempo_command import TempoCommand
    from tempo._geometry import as_pose, out_pose

    return TempoCommand(
        harness.drive, lambda: out_pose(harness.pose()),
        lambda pose: harness.place(as_pose(pose)), harness._command,
        lambda: path._new_runtime_for_testing(), "authored",
        _clock=lambda: harness.t, _scheduler=harness.scheduler)


def test_a_hand_built_route_command_schedules_its_hooks(harness, intake, capsys):
    """a command built through the public constructor cannot see its hooks
    when it is built, so it requires the drivetrain alone and schedules its
    hooks on their own; one that needs the drivetrain is skipped."""
    spin = _Probe(harness, "spin", -1, intake)
    scoot = _Probe(harness, "scoot", 1, harness.drive)
    path = _route().to(_Point(4, 2)).run_before(scoot).run(0, 1, spin)
    command = _hand_built(harness, path)
    assert set(requirements_of(command)) == {harness.drive}
    assert harness.run(command)
    assert any(c is spin for c in harness.scheduler.scheduled), "the hook was not scheduled"
    assert spin.events == ["initialize", "interrupted"], "a scheduled hook ends with its route"
    assert scoot.events == []
    assert ("[Tempo] hook command 'scoot' requires Drive, which its route command holds;"
            " skipped") in capsys.readouterr().err


def test_a_hand_built_hook_on_a_subsystem_another_command_holds_is_skipped(
        harness, intake, capsys):
    """a hand-built route command in an auto: a hook on a subsystem the auto
    holds would interrupt the auto, so it is skipped with a line naming the
    holder."""
    holder = _Probe(harness, "Left two piece", -1, intake)
    harness.scheduler.active.append(holder)
    spin = _Probe(harness, "spin", -1, intake)
    path = _route().to(_Point(4, 2)).run(0, 1, spin)
    assert harness.run(_hand_built(harness, path))
    assert spin.events == [], f"the hook ran: {spin.events}"
    assert not any(c is spin for c in harness.scheduler.scheduled)
    assert harness.scheduler.is_scheduled(holder), "the holder was interrupted"
    assert ("[Tempo] hook command 'spin' requires Intake, which 'Left two piece' holds;"
            " skipped") in capsys.readouterr().err


def test_a_hand_built_hook_may_displace_a_default_command(harness, intake):
    idle = _Probe(harness, "idle", -1, intake)
    harness.scheduler.start_default(idle)
    spin = _Probe(harness, "spin", -1, intake)
    path = _route().to(_Point(4, 2)).run(0, 1, spin)
    assert harness.run(_hand_built(harness, path))
    assert idle.events == ["initialize", "interrupted"]
    assert spin.events == ["initialize", "interrupted"]


def test_a_hook_fired_on_a_hand_built_routes_last_loop_starts_and_ends_with_it(
        harness, intake):
    """a leg that ends on the same loop its trigger fires ends the route on
    that loop. The hooks fired on it still start and end with the route: a
    one-shot hook's action runs, and a long hook is initialized and then
    interrupted."""
    spin = _Probe(harness, "spin", -1, intake)
    ran = []
    once = commands2.InstantCommand(lambda: ran.append(True))
    path = (_route().to(_Point(5, 2))
            .run(Condition.when(lambda: len(harness.ticks) >= 3), spin)
            .run(Condition.when(lambda: len(harness.ticks) >= 3), once)
            .end_when(lambda: len(harness.ticks) >= 3))
    assert harness.run(_hand_built(harness, path))
    # the leg ends on the trigger's loop; the route then slows the robot, three loops
    # into its start, to rest within its acceleration limit before it ends
    assert 4 <= len(harness.ticks) <= 6, (
        f"the route did not end on the trigger's loop: {len(harness.ticks)}")
    assert ran, "the one-shot hook's action never ran"
    assert spin.events == ["initialize", "interrupted"]
    assert harness.scheduler.active == [], f"left running: {harness.scheduler.active}"


def test_a_race_ending_a_hand_built_route_on_its_hooks_loop_leaves_nothing_scheduled(
        harness, intake):
    """a race that ends a hand-built route on the loop its hook fires: the hook
    starts and ends with the route, and nothing is left scheduled."""
    spin = _Probe(harness, "spin", -1, intake)
    path = (_route().to(_Point(5, 2))
            .run(Condition.when(lambda: len(harness.ticks) >= 3), spin))
    assert harness.race(_hand_built(harness, path), lambda: len(harness.ticks) >= 3)
    assert len(harness.ticks) == 4
    assert spin.events == ["initialize", "interrupted"]
    assert harness.scheduler.active == [], f"left running: {harness.scheduler.active}"


def test_a_hand_built_routes_recovery_takes_over_from_its_hook(harness, intake, capsys):
    """a hand-built route's recovery takes over from its own run
    hook."""
    spin = _Probe(harness, "spin", -1, intake)
    recover = _Probe(harness, "recover", 20, intake)
    path = (_route().limits(0.15, 0.5, 1.0).to(_Point(6, 2)).run(0, 1, spin)
            .give_up_after(0.4).run_on_failure(recover))
    assert harness.run(_hand_built(harness, path))
    harness.run_scheduled(2.0)
    assert spin.events == ["initialize", "interrupted"]
    assert recover.events == ["initialize", "finished"]
    assert "skipped" not in capsys.readouterr().err


def test_a_hand_built_routes_blocking_hook_takes_over_from_its_run_hook(
        harness, intake, capsys):
    """a hand-built route's run_before takes over from an earlier leg's
    run hook and blocks the route."""
    spin = _Probe(harness, "spin", -1, intake)
    stow = _Probe(harness, "stow", 25, intake)
    path = (_route().to(_Point(4, 2)).run(0, 1, spin)
            .to(_Point(4, 4)).run_before(stow))
    at_stow_start = []
    stow_ended = []
    moved_during_stow = []

    def every_loop():
        if stow.events and not at_stow_start:
            at_stow_start.append(harness.pose())
        if at_stow_start and not stow_ended:
            if len(stow.events) > 1:
                stow_ended.append(harness.t)
            elif math.hypot(harness.pose().x_m - at_stow_start[0].x_m,
                            harness.pose().y_m - at_stow_start[0].y_m) > 0.02:
                moved_during_stow.append(True)

    assert harness.run(_hand_built(harness, path), every_loop=every_loop)
    assert spin.events == ["initialize", "interrupted"]
    assert stow.events == ["initialize", "finished"]
    assert not moved_during_stow, "the route drove on while its run_before ran"
    assert "skipped" not in capsys.readouterr().err


def test_a_hand_built_routes_run_after_waits_on_the_same_running_hook(
        harness, intake, capsys):
    """the same command as a run and then a run_after runs once, and the
    route waits on it."""
    hold = _Probe(harness, "hold", 60, intake)
    path = _route().to(_Point(3, 2)).run(0.0, hold).run_after(hold)
    start = harness.t
    assert harness.run(_hand_built(harness, path))
    assert hold.events == ["initialize", "finished"]
    assert harness.t >= start + 60 * DT, "the route ended before the hook it waited on"
    assert "skipped" not in capsys.readouterr().err


def test_a_hand_built_hook_takes_over_from_an_earlier_hand_built_routes_recovery(
        harness, intake, capsys):
    """a hand-built route's hook takes over from a recovery an earlier
    hand-built route left."""
    recover = _Probe(harness, "recover", -1, intake)
    spin = _Probe(harness, "spin", -1, intake)
    stuck = (_route().limits(0.15, 0.5, 1.0).to(_Point(6, 2))
             .give_up_after(0.4).run_on_failure(recover))
    after = _route().to(_Point(4, 2)).run(0, 1, spin)
    assert harness.run(_hand_built(harness, stuck))
    assert recover.events == ["initialize"]
    assert harness.run(_hand_built(harness, after))
    assert recover.events == ["initialize", "interrupted"]
    assert spin.events == ["initialize", "interrupted"]
    assert "skipped" not in capsys.readouterr().err


def test_a_hook_run_again_by_an_operator_is_held_like_any_other_command(
        harness, intake, capsys):
    """a hook a hand-built route scheduled gives way to later route hooks only
    while that schedule runs: once it has ended and an operator runs the same
    command, a later hand-built hook does not take its subsystem."""
    spin = _Probe(harness, "spin", 5, intake)
    grab = _Probe(harness, "grab", -1, intake)
    first = _route().to(_Point(4, 2)).run(0, 1, spin)
    second = _route().to(_Point(4, 2)).run(0, 1, grab)
    assert harness.run(_hand_built(harness, first))
    assert spin.events == ["initialize", "finished"]
    spin.finish_after = -1
    harness.scheduler.schedule(spin)
    assert harness.run(_hand_built(harness, second))
    assert grab.events == [], f"the hook took the operator's subsystem: {grab.events}"
    assert spin.events == ["initialize", "finished", "initialize"]
    assert ("[Tempo] hook command 'grab' requires Intake, which 'spin' holds; skipped"
            in capsys.readouterr().err)


def test_a_hand_built_route_waits_on_a_run_before_an_operator_already_started(
        harness, intake, capsys):
    """a command an operator binding started before the route uses it as a
    run_before is running already: the route waits on it rather than skipping
    it."""
    stow = _Probe(harness, "stow", 25, intake)
    harness.scheduler.schedule(stow)
    path = _route().to(_Point(4, 2)).run_before(stow)
    start = harness.t
    moved_during_stow = []

    def every_loop():
        if len(stow.events) == 1 and math.hypot(harness.pose().x_m - 2.0,
                                                harness.pose().y_m - 2.0) > 0.02:
            moved_during_stow.append(True)

    assert harness.run(_hand_built(harness, path), every_loop=every_loop)
    assert stow.events == ["initialize", "finished"]
    assert not moved_during_stow, "the route drove on while its run_before ran"
    assert harness.t >= start + 24 * DT, "the route ended before the run_before it waited on"
    assert "skipped" not in capsys.readouterr().err


def test_a_hook_the_scheduler_refused_is_never_the_routes(harness, intake, capsys):
    """two hooks fired on one loop on the same subsystem, the first refusing
    interruption: the scheduler starts the first and refuses the second, so
    only the first counts as the route's, and the second, run later by an
    operator, is held like any other command."""
    from tempo.wpi.tempo_command import TempoCommand

    hold = _Probe(harness, "hold", -1, intake)
    hold.cancel_incoming = True
    spin = _Probe(harness, "spin", -1, intake)
    grab = _Probe(harness, "grab", -1, intake)
    first = (_route().to(_Point(4, 2))
             .run(Condition.when(lambda: len(harness.ticks) >= 3), hold)
             .run(Condition.when(lambda: len(harness.ticks) >= 3), spin))
    counted = {"hold": False, "spin": False}

    def every_loop():
        counted["hold"] |= TempoCommand._scheduled_by_route_for_testing(hold)
        counted["spin"] |= TempoCommand._scheduled_by_route_for_testing(spin)

    assert harness.run(_hand_built(harness, first), every_loop=every_loop)
    assert any(c is spin for c in harness.scheduler.refused)
    assert counted["hold"], "the started hook never counted as the route's"
    assert not counted["spin"], "the refused hook counted as the route's"
    harness.scheduler.schedule(spin)
    assert not TempoCommand._scheduled_by_route_for_testing(spin)
    second = _route().to(_Point(4, 2)).run(0, 1, grab)
    assert harness.run(_hand_built(harness, second))
    assert hold.events == ["initialize", "interrupted"]
    assert spin.events == ["initialize"]
    assert grab.events == [], f"the hook took the operator's subsystem: {grab.events}"
    assert ("[Tempo] hook command 'grab' requires Intake, which 'spin' holds; skipped"
            in capsys.readouterr().err)


def test_a_hook_the_scheduler_refused_after_subsystems_were_unregistered_is_never_the_routes(
        harness, intake, capsys):
    """robot code unregisters every subsystem after the route has scheduled a
    hook, which drops the loop-start marker: a later schedule registers it
    again, so a hook the scheduler refuses still never counts as the
    route's."""
    from tempo.wpi.tempo_command import TempoCommand

    tap = _Probe(harness, "tap", 1)
    hold = _Probe(harness, "hold", -1, intake)
    hold.cancel_incoming = True
    spin = _Probe(harness, "spin", -1, intake)
    grab = _Probe(harness, "grab", -1, intake)
    first = (_route().to(_Point(4, 2))
             .run(Condition.when(lambda: len(harness.ticks) >= 1), tap)
             .run(Condition.when(lambda: len(harness.ticks) >= 3), hold)
             .run(Condition.when(lambda: len(harness.ticks) >= 3), spin))

    def every_loop():
        if len(harness.ticks) == 2:
            harness.scheduler.unregister_all_subsystems()

    assert harness.run(_hand_built(harness, first), every_loop=every_loop)
    assert tap.events == ["initialize", "finished"]
    assert any(c is spin for c in harness.scheduler.refused)
    harness.scheduler.schedule(spin)
    assert not TempoCommand._scheduled_by_route_for_testing(spin)
    second = _route().to(_Point(4, 2)).run(0, 1, grab)
    assert harness.run(_hand_built(harness, second))
    assert grab.events == [], f"the hook took the operator's subsystem: {grab.events}"
    assert ("[Tempo] hook command 'grab' requires Intake, which 'spin' holds; skipped"
            in capsys.readouterr().err)


def test_a_parallel_hand_built_routes_hook_counts_as_a_routes(harness, intake, capsys):
    """two hand-built routes run side by side: a hook the first schedules on a
    loop still counts as a route's although the second route ticks after it on
    that loop, so the second route's hook takes over from it."""
    from tempo.wpi.tempo_command import TempoCommand
    from tempo._geometry import as_pose, out_pose

    from ._setlist_harness import Drive

    spin = _Probe(harness, "spin", -1, intake)
    grab = _Probe(harness, "grab", -1, intake)
    first = _route().to(_Point(4, 2)).run(0, 1, spin)
    second = (_route().to(_Point(4, 2))
              .run(Condition.when(lambda: len(harness.ticks) >= 5), grab))
    beside = TempoCommand(
        Drive(), lambda: out_pose(_Pose(2, 2, 0)), lambda pose: None,
        lambda speeds: None, lambda: second._new_runtime_for_testing(), "authored",
        _clock=lambda: harness.t, _scheduler=harness.scheduler)
    assert harness.parallel(_hand_built(harness, first), beside)
    assert spin.events == ["initialize", "interrupted"]
    assert grab.events == ["initialize", "interrupted"]
    assert "skipped" not in capsys.readouterr().err


@pytest.fixture
def enabled_scheduler():
    """the real commands2 scheduler with the robot enabled in autonomous."""
    commands = scheduler()
    set_autonomous()
    set_enabled(True)
    try:
        yield commands
    finally:
        call(commands, "cancelAll")
        set_enabled(False)


def test_the_reported_conflict_runs_to_completion_under_the_real_scheduler(
        harness, intake, enabled_scheduler):
    spin = _Probe(harness, "spin", -1, intake)
    stow = _Probe(harness, "stow", 3, intake)
    path = _route().to(_Point(5, 2)).run(0, 1, spin)
    root = Setlist.named("intake then stow").drive(path).then(stow).command()
    assert intake in requirements_of(root)

    enabled_scheduler.schedule(root)
    assert call(enabled_scheduler, "isScheduled", root)
    for _ in range(int(20.0 / DT)):
        enabled_scheduler.run()
        harness.advance()
        if not call(enabled_scheduler, "isScheduled", root):
            break
    assert not call(enabled_scheduler, "isScheduled", root)
    assert spin.events == ["initialize", "interrupted"], "the hook ended with its route"
    assert spin.executes > 10
    assert stow.events == ["initialize", "finished"], "the auto ran on to its stow step"
    assert not call(enabled_scheduler, "isScheduled", spin)


class _Default(UserCommand):
    """a subsystem's default command, counting its starts."""

    def __init__(self, requirement):
        super().__init__()
        self.initializes = 0
        self.addRequirements(requirement)

    def initialize(self):
        self.initializes += 1


def test_the_tail_takes_its_subsystems_before_their_default_commands(
        harness, intake, enabled_scheduler):
    """under the real scheduler: the auto's steps finish with a recovery
    running, the drivetrain is free at once, and the tail holds the
    recovery's subsystem before its default command could return."""
    from tempo.wpi._scheduler_port import REAL

    Setlist._set_scheduler_port_for_testing(REAL)
    default = _Default(intake)
    call(enabled_scheduler, "registerSubsystem", intake)
    call(enabled_scheduler, "setDefaultCommand", intake, default)
    try:
        recover = _Probe(harness, "recover", 40, intake)
        path = (_route().limits(0.15, 0.5, 1.0).to(_Point(6, 2))
                .give_up_after(0.4).run_on_failure(recover))
        root = Setlist.named("recovering").drive(path).command()
        enabled_scheduler.schedule(root)
        for _ in range(int(20.0 / DT)):
            enabled_scheduler.run()
            harness.advance()
            if not call(enabled_scheduler, "isScheduled", root):
                break
        assert not call(enabled_scheduler, "isScheduled", root)
        assert recover.events == ["initialize"], "the recovery outlived the auto"
        tail = call(enabled_scheduler, "requiring", intake)
        assert tail is not None and tail is not default, "the default took the intake"
        assert call(enabled_scheduler, "requiring", harness.drive) is None, "the drivetrain is still held"
        assert default.initializes == 0
        for _ in range(60):
            enabled_scheduler.run()
            harness.advance()
        assert recover.events == ["initialize", "finished"]
        assert call(enabled_scheduler, "requiring", intake) is default, "the default returned after the tail"
    finally:
        call(enabled_scheduler, "cancelAll")
        call(enabled_scheduler, "unregisterSubsystem", intake)


def test_a_decorated_auto_keeps_its_recoveries_inside_it_until_they_finish(
        harness, intake, enabled_scheduler):
    """under the real scheduler: a decorated auto is a command around the
    auto, so the auto runs its recoveries to the end instead of handing them
    to tails."""
    from tempo.wpi._scheduler_port import REAL

    Setlist._set_scheduler_port_for_testing(REAL)
    recover = _Probe(harness, "recover", 40, intake)
    path = (_route().limits(0.15, 0.5, 1.0).to(_Point(6, 2))
            .give_up_after(0.4).run_on_failure(recover))
    root = Setlist.named("decorated").drive(path).command()
    assert name_of(root) == "decorated"
    auto = call(root, "withName", "decorated auto")
    enabled_scheduler.schedule(auto)
    held_by_auto = []
    for _ in range(int(20.0 / DT)):
        enabled_scheduler.run()
        harness.advance()
        if recover.events == ["initialize"]:
            held_by_auto.append(call(enabled_scheduler, "requiring", intake) is auto)
        if not call(enabled_scheduler, "isScheduled", auto):
            break
    assert not call(enabled_scheduler, "isScheduled", auto)
    assert recover.events == ["initialize", "finished"], "the recovery outlived the auto"
    assert held_by_auto and all(held_by_auto), "a tail took the intake from the auto"
    assert call(enabled_scheduler, "requiring", intake) is None


def test_a_race_ending_a_hand_built_route_on_its_hooks_loop_under_the_real_scheduler(
        harness, intake, enabled_scheduler):
    """under the real scheduler: a race that ends a hand-built route on the
    loop its hook fires leaves the hook started, ended with the route, and
    nothing holding its subsystem. A commands2 race executes every member on
    the loop it finishes, so the route fires the hook on that loop whatever
    order the race runs its members in."""
    from tempo.wpi._scheduler_port import REAL
    from tempo.wpi.tempo_command import TempoCommand
    from tempo._geometry import as_pose, out_pose

    loops = [0]
    spin = _Probe(harness, "spin", -1, intake)
    path = (_route().to(_Point(5, 2))
            .run(Condition.when(lambda: loops[0] >= 3), spin))
    hand_built = TempoCommand(
        harness.drive, lambda: out_pose(harness.pose()),
        lambda pose: harness.place(as_pose(pose)), harness._command,
        lambda: path._new_runtime_for_testing(), "authored",
        _clock=lambda: harness.t, _scheduler=REAL)
    race = commands2.cmd.race(hand_built, cmd("waitUntil")(lambda: loops[0] >= 3))
    enabled_scheduler.schedule(race)
    for _ in range(int(20.0 / DT)):
        enabled_scheduler.run()
        harness.advance()
        loops[0] += 1
        if not call(enabled_scheduler, "isScheduled", race):
            break
    assert not call(enabled_scheduler, "isScheduled", race)
    assert spin.events == ["initialize", "interrupted"]
    assert not call(enabled_scheduler, "isScheduled", spin)
    assert call(enabled_scheduler, "requiring", intake) is None


def test_a_hook_run_again_by_an_operator_is_held_under_the_real_scheduler(
        harness, intake, enabled_scheduler, capsys):
    """under the real scheduler: once a hook a hand-built route scheduled has
    ended, the same command run by an operator holds its subsystem against a
    later hand-built route's hook."""
    from tempo.wpi._scheduler_port import REAL
    from tempo.wpi.tempo_command import TempoCommand
    from tempo._geometry import as_pose, out_pose

    def hand_built(path):
        return TempoCommand(
            harness.drive, lambda: out_pose(harness.pose()),
            lambda pose: harness.place(as_pose(pose)), harness._command,
            lambda: path._new_runtime_for_testing(), "authored",
            _clock=lambda: harness.t, _scheduler=REAL)

    def run(command):
        enabled_scheduler.schedule(command)
        for _ in range(int(20.0 / DT)):
            enabled_scheduler.run()
            harness.advance()
            if not call(enabled_scheduler, "isScheduled", command):
                break
        assert not call(enabled_scheduler, "isScheduled", command)

    spin = _Probe(harness, "spin", 5, intake)
    grab = _Probe(harness, "grab", -1, intake)
    run(hand_built(_route().to(_Point(4, 2)).run(0, 1, spin)))
    enabled_scheduler.run()
    assert spin.events == ["initialize", "finished"]
    spin.finish_after = -1
    enabled_scheduler.schedule(spin)
    run(hand_built(_route().to(_Point(4, 2)).run(0, 1, grab)))
    assert grab.events == [], f"the hook took the operator's subsystem: {grab.events}"
    assert call(enabled_scheduler, "requiring", intake) is spin
    assert ("[Tempo] hook command 'grab' requires Intake, which 'spin' holds; skipped"
            in capsys.readouterr().err)


def test_a_hook_the_scheduler_refused_is_never_the_routes_under_the_real_scheduler(
        harness, intake, enabled_scheduler, capsys):
    """under the real scheduler: of two hooks fired on one loop on the same
    subsystem, the first refusing interruption, the refused second never counts
    as the route's, so run later by an operator it holds its subsystem against a
    later hand-built route's hook."""
    from tempo.wpi._scheduler_port import REAL
    from tempo.wpi.tempo_command import TempoCommand
    from tempo._geometry import as_pose, out_pose

    loops = [0]

    def hand_built(path):
        return TempoCommand(
            harness.drive, lambda: out_pose(harness.pose()),
            lambda pose: harness.place(as_pose(pose)), harness._command,
            lambda: path._new_runtime_for_testing(), "authored",
            _clock=lambda: harness.t, _scheduler=REAL)

    def run(command):
        enabled_scheduler.schedule(command)
        for _ in range(int(20.0 / DT)):
            enabled_scheduler.run()
            harness.advance()
            loops[0] += 1
            if not call(enabled_scheduler, "isScheduled", command):
                break
        assert not call(enabled_scheduler, "isScheduled", command)

    hold = _Probe(harness, "hold", -1, intake)
    hold.cancel_incoming = True
    spin = _Probe(harness, "spin", -1, intake)
    grab = _Probe(harness, "grab", -1, intake)
    run(hand_built(_route().to(_Point(4, 2))
                   .run(Condition.when(lambda: loops[0] >= 3), hold)
                   .run(Condition.when(lambda: loops[0] >= 3), spin)))
    assert hold.events == ["initialize", "interrupted"]
    assert spin.events == [], "the scheduler started the hook it should refuse"
    assert not TempoCommand._scheduled_by_route_for_testing(spin)
    enabled_scheduler.schedule(spin)
    assert not TempoCommand._scheduled_by_route_for_testing(spin)
    run(hand_built(_route().to(_Point(4, 2)).run(0, 1, grab)))
    assert grab.events == [], f"the hook took the operator's subsystem: {grab.events}"
    assert call(enabled_scheduler, "requiring", intake) is spin
    assert ("[Tempo] hook command 'grab' requires Intake, which 'spin' holds; skipped"
            in capsys.readouterr().err)


def _real_hand_built(harness, path):
    from tempo.wpi._scheduler_port import REAL
    from tempo.wpi.tempo_command import TempoCommand
    from tempo._geometry import as_pose, out_pose

    return TempoCommand(
        harness.drive, lambda: out_pose(harness.pose()),
        lambda pose: harness.place(as_pose(pose)), harness._command,
        lambda: path._new_runtime_for_testing(), "authored",
        _clock=lambda: harness.t, _scheduler=REAL)


def test_a_hook_on_a_subsystem_the_scheduler_does_not_know_is_held_under_the_real_scheduler(
        harness, intake, enabled_scheduler, capsys):
    """under the real scheduler, after every subsystem was unregistered: an
    operator command holding the intake is not a default command, so a
    hand-built route's hook on the intake is skipped naming it, as in Java,
    rather than failing the route on the unknown subsystem."""
    operator = _Probe(harness, "operator", -1, intake)
    spin = _Probe(harness, "spin", -1, intake)
    try:
        call(enabled_scheduler, "unregisterAllSubsystems")
        enabled_scheduler.schedule(operator)
        route = _real_hand_built(harness, _route().to(_Point(4, 2)).run(0, 1, spin))
        enabled_scheduler.schedule(route)
        for _ in range(int(20.0 / DT)):
            enabled_scheduler.run()
            harness.advance()
            if not call(enabled_scheduler, "isScheduled", route):
                break
        assert not call(enabled_scheduler, "isScheduled", route)
        assert spin.events == [], f"the hook took the operator's subsystem: {spin.events}"
        assert call(enabled_scheduler, "requiring", intake) is operator
        assert ("[Tempo] hook command 'spin' requires Intake, which 'operator' holds;"
                " skipped" in capsys.readouterr().err)
    finally:
        call(enabled_scheduler, "registerSubsystem", intake, harness.drive)


def test_a_hook_the_scheduler_refused_after_subsystems_were_unregistered_under_the_real_scheduler(
        harness, intake, enabled_scheduler, capsys):
    """under the real scheduler: robot code unregisters every subsystem after
    the route has scheduled a hook, dropping the loop-start marker. The route's
    next schedule registers it again, so of two hooks fired on one loop on the
    intake, the first refusing interruption, the refused second never counts
    as the route's, and run later by an operator it holds the intake against a
    later hand-built route's hook."""
    from tempo.wpi.tempo_command import TempoCommand

    loops = [0]

    def run(command, every_loop=None):
        enabled_scheduler.schedule(command)
        for _ in range(int(20.0 / DT)):
            enabled_scheduler.run()
            harness.advance()
            loops[0] += 1
            if every_loop is not None:
                every_loop()
            if not call(enabled_scheduler, "isScheduled", command):
                break
        assert not call(enabled_scheduler, "isScheduled", command)

    def unregister_once():
        if loops[0] == 2:
            call(enabled_scheduler, "unregisterAllSubsystems")

    tap = _Probe(harness, "tap", 1)
    hold = _Probe(harness, "hold", -1, intake)
    hold.cancel_incoming = True
    spin = _Probe(harness, "spin", -1, intake)
    grab = _Probe(harness, "grab", -1, intake)
    try:
        run(_real_hand_built(harness, _route().to(_Point(4, 2))
                             .run(Condition.when(lambda: loops[0] >= 1), tap)
                             .run(Condition.when(lambda: loops[0] >= 4), hold)
                             .run(Condition.when(lambda: loops[0] >= 4), spin)),
            every_loop=unregister_once)
        assert tap.events == ["initialize", "finished"]
        assert hold.events == ["initialize", "interrupted"]
        assert spin.events == [], "the scheduler started the hook it should refuse"
        enabled_scheduler.schedule(spin)
        assert not TempoCommand._scheduled_by_route_for_testing(spin)
        run(_real_hand_built(harness, _route().to(_Point(4, 2)).run(0, 1, grab)))
        assert grab.events == [], f"the hook took the operator's subsystem: {grab.events}"
        assert call(enabled_scheduler, "requiring", intake) is spin
        assert ("[Tempo] hook command 'grab' requires Intake, which 'spin' holds; skipped"
                in capsys.readouterr().err)
    finally:
        call(enabled_scheduler, "registerSubsystem", intake, harness.drive)


def test_the_loop_start_marker_stays_off_live_window(harness, enabled_scheduler):
    """the real port's loop-start marker is a commands2 subsystem, which
    commands2 adds to LiveWindow; it is taken off again, so no dashboard lists
    it. RobotPy 2027.0.0a7 has no LiveWindow to keep it off."""
    SendableRegistry = getattr(pytest.importorskip("wpiutil"), "SendableRegistry", None)
    if SendableRegistry is None:
        pytest.skip("this RobotPy has no LiveWindow")

    from tempo.wpi._scheduler_port import REAL

    def action():
        pass

    REAL.on_loop_start(action)
    marker = REAL._markers[action]
    assert not SendableRegistry.contains(marker)
    call(enabled_scheduler, "unregisterSubsystem", marker)
