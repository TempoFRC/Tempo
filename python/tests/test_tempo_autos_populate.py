"""``TempoAutos.populate`` puts every named auto on a team's own chooser of
commands: each option is a lazy command that freezes nothing until it is
scheduled or composed, runs the root ``schedule()`` runs, and leaves the
chooser's one change listener to robot code. Run on the real commands2
scheduler and the stock chooser of the installed RobotPy."""

from __future__ import annotations

import dataclasses
import json
from pathlib import Path

import pytest

commands2 = pytest.importorskip("commands2")

from tempo import (Alliance, Arrival, Auto, Composer, Setlist, Tempo,  # noqa: E402
                   TempoAutos, TempoCalibration)
from tempo import _ahead, _auto_registry, _direct_runs, _wpi_compat  # noqa: E402
from tempo import auto as _auto_module  # noqa: E402
from tempo import calibration  # noqa: E402
from tempo._native import _lib  # noqa: E402
from tempo.tempo_facade import _Drivetrain  # noqa: E402
from tempo._geometry import _Point, _Pose, out_pose  # noqa: E402
from tempo.wpi import _warm_selection  # noqa: E402
from tempo.wpi._auto_option import AutoOption  # noqa: E402
from tempo.wpi._scheduler_port import REAL  # noqa: E402

from ._robotpy import (ChassisSpeeds, UserCommand, UserSubsystem, call,  # noqa: E402
                       native, scheduler, set_autonomous, set_enabled)
from ._setlist_harness import harness  # noqa: F401,E402  (fixture)
from .test_tempo_autos_chooser import _two_legs, pick, robot, selected_of  # noqa: F401,E402

_MESSAGES = json.loads((Path(__file__).resolve().parents[2] / "tests" / "fixtures" / "api"
                        / "autoRegistry.json").read_text(encoding="utf-8"))["messages"]


class _Probe(UserCommand):
    """a team's command that counts its lifecycle and ends after ``loops``."""

    def __init__(self, name="Drive forward", loops=1, *requirements):
        super().__init__()
        self.events = []
        self.loops = loops
        self.executes = 0
        self.setName(name)
        if requirements:
            self.addRequirements(*requirements)

    def initialize(self):
        self.events.append("initialize")
        self.executes = 0

    def execute(self):
        self.executes += 1

    def isFinished(self):
        return self.executes >= self.loops

    def end(self, interrupted):
        self.events.append("interrupted" if interrupted else "finished")


class _Intake(UserSubsystem):
    pass


class _OwnAuto(Auto):
    """an auto a team wrote, which is not a command."""


@pytest.fixture
def commands(robot, harness):
    """the real scheduler; the robot stays disabled until ``_enable``."""
    real = scheduler()
    Setlist._set_scheduler_port_for_testing(REAL)
    set_autonomous()
    try:
        yield real
    finally:
        call(real, "cancelAll")
        call(real, "unregisterAllSubsystems")
        set_enabled(False)


def _enable(robot):
    robot.disabled = False
    set_enabled(True)


def _disable(robot):
    robot.disabled = True
    set_enabled(False)


def _chooser():
    return _wpi_compat.sendable_chooser()


def _add(chooser, name, command):
    _wpi_compat.chooser_ops(chooser).add_option(name, command)


def _with_default(chooser, name):
    """fill ``chooser`` after robot code made the auto ``name`` its default."""
    _wpi_compat.chooser_ops(chooser).set_default_option(name, _Probe("Placeholder"))
    TempoAutos.populate(chooser)


def _option(chooser, name):
    option = next(known for known in _auto_registry._choosers
                  if known.chooser is chooser).commands[name]
    assert isinstance(option, AutoOption)
    return option


def _scheduled(commands, command):
    return call(commands, "isScheduled", command)


def _run_out(harness, commands, command, max_s=20.0):
    """schedule ``command`` and run the scheduler until it ends."""
    commands.schedule(command)
    assert _scheduled(commands, command)
    for _ in range(int(max_s / 0.02)):
        commands.run()
        harness.advance()
        if not _scheduled(commands, command):
            return
    pytest.fail("the command did not finish")


def _warm_on_scheduler(root, commands):
    for _ in range(500):
        if root.warm_progress().ready:
            return
        commands.run()
    pytest.fail("the pick did not pre-plan")


def test_options_list_in_order_beside_a_teams_own_command(commands):
    Setlist.named("Left").drive(_two_legs(2))
    _two_legs(4, "Taxi")
    TempoCalibration.top_speed()
    TempoAutos.register("Own", _OwnAuto())
    chooser = _chooser()
    TempoAutos.populate(chooser)
    own = _Probe()
    _add(chooser, "Drive forward", own)
    assert _auto_registry.options_for_testing(chooser) == [
        "Left", "Taxi", "Tempo Calibration: Top Speed"]
    assert call(_option(chooser, "Taxi"), "getName") == "Taxi"
    pick(chooser, "Drive forward")
    assert selected_of(chooser) is own


def test_populate_freezes_nothing_and_a_route_stays_editable(commands):
    route = (Composer.named("Taxi").start_at(_Pose(2, 2, 0)).reset_odometry(True)
             .to(_Point(4.0, 2.0)))
    setlist = Setlist.named("Left").drive(_two_legs(2))
    routine = TempoCalibration.top_speed()
    chooser = _chooser()
    _with_default(chooser, "Left")
    assert call(_option(chooser, "Left"), "getName") == "Left"
    assert not route.is_frozen()
    assert not setlist._is_frozen()
    assert setlist._scheduled_root is None and routine._scheduled_root is None
    assert route._one_route_auto is None
    route.to(_Point(6.0, 2.0))
    assert not route.is_frozen()


def test_scheduling_an_option_runs_the_auto_and_holds_the_drivetrain(commands, harness, robot):
    left = Setlist.named("Left").drive(_two_legs(2))
    chooser = _chooser()
    TempoAutos.populate(chooser)
    option = _option(chooser, "Left")
    _enable(robot)
    commands.schedule(option)
    assert call(commands, "requiring", harness.drive) is option
    root = left._scheduled_root
    assert root is not None and root._running
    for _ in range(1000):
        commands.run()
        harness.advance()
        if not _scheduled(commands, option):
            break
    assert not _scheduled(commands, option)
    assert not root._running
    assert call(commands, "requiring", harness.drive) is None
    assert harness.pose().y_m == pytest.approx(5.0, abs=0.2)
    assert not left._scheduled_root._through


def test_every_kind_of_auto_runs_the_root_schedule_runs(commands, robot):
    left = Setlist.named("Left").drive(_two_legs(2))
    taxi = _two_legs(4, "Taxi")
    routine = TempoCalibration.top_speed()
    chooser = _chooser()
    TempoAutos.populate(chooser)
    call(_option(chooser, "Left"), "getRequirements")
    call(_option(chooser, "Taxi"), "getRequirements")
    call(_option(chooser, routine.name()), "getRequirements")
    assert _option(chooser, "Left")._root_now() is left._scheduled_root_now()
    assert _option(chooser, "Taxi")._root_now() is taxi._direct_auto()._scheduled_root_now()
    assert _option(chooser, routine.name())._root_now() is routine._scheduled_root_now()


def test_an_option_in_a_group_that_requires_the_drivetrain_runs(commands, harness, robot):
    Setlist.named("Left").drive(_two_legs(2))
    chooser = _chooser()
    TempoAutos.populate(chooser)
    after = _Probe("after")
    group = commands2.SequentialCommandGroup(_option(chooser, "Left"), after)
    call(group, "addRequirements", harness.drive)
    assert harness.drive in call(group, "getRequirements")
    _enable(robot)
    _run_out(harness, commands, group, 30.0)
    assert after.events == ["initialize", "finished"]
    assert harness.pose().y_m == pytest.approx(5.0, abs=0.2)


def test_a_pick_pre_plans_and_the_run_adopts_the_warmed_plan(commands, harness, robot):
    left = Setlist.named("Left").drive(_two_legs(2))
    Setlist.named("Right").drive(_two_legs(8))
    chooser = _chooser()
    TempoAutos.populate(chooser)
    pick(chooser, "Left")
    assert TempoAutos.selected() is left
    commands.run()
    assert _auto_registry.pinned_for_testing() is left
    root = left._scheduled_root
    _warm_on_scheduler(root, commands)
    assert _warm_selection.pinned_for_testing(root)
    warmed = root._routes[0]._ready_auto
    assert warmed is not None
    _enable(robot)
    commands.schedule(_option(chooser, "Left"))
    assert left._scheduled_root is root
    commands.run()
    assert root._routes[0]._auto is warmed


def test_a_non_tempo_pick_plans_nothing(commands, robot):
    left = Setlist.named("Left").drive(_two_legs(2))
    chooser = _chooser()
    TempoAutos.populate(chooser)
    _add(chooser, "Drive forward", _Probe())
    pick(chooser, "Drive forward")
    assert TempoAutos.selected() is None
    for _ in range(5):
        commands.run()
    assert _auto_registry.pinned_for_testing() is None
    assert not left._is_frozen()


def test_the_teams_own_change_listener_still_fires(commands):
    Setlist.named("Left").drive(_two_legs(2))
    chooser = _chooser()
    heard = []
    getattr(chooser, native("onChange"))(lambda *change: heard.append(change[-1]))
    TempoAutos.populate(chooser)
    pick(chooser, "Left")
    assert heard == [_option(chooser, "Left")]


def test_a_tempo_choosers_change_ignores_a_populated_chooser(commands):
    left = Setlist.named("Left").drive(_two_legs(2))
    right = Setlist.named("Right").drive(_two_legs(8))
    tempo_chooser = TempoAutos.chooser()
    populated = _chooser()
    TempoAutos.populate(populated)
    pick(populated, "Left")
    assert TempoAutos.selected() is left
    pick(tempo_chooser, "Right")
    assert TempoAutos.selected() is right


def test_the_choosers_own_default_stays_and_can_name_an_auto(commands):
    left = Setlist.named("Left").drive(_two_legs(2))
    right = Setlist.named("Right").drive(_two_legs(8))
    chooser = _chooser()
    _with_default(chooser, "Right")
    assert selected_of(chooser) is _option(chooser, "Right")
    assert TempoAutos.selected() is right
    assert _auto_registry.options_for_testing(chooser) == ["Left", "Right"]
    assert left is TempoAutos.get("Left")

    own = _chooser()
    do_nothing = _Probe("Do nothing")
    _wpi_compat.chooser_ops(own).set_default_option("Do nothing", do_nothing)
    TempoAutos.populate(own)
    assert selected_of(own) is do_nothing
    assert TempoAutos.selected() is None


def test_populating_twice_adds_nothing_twice(commands):
    Setlist.named("Left").drive(_two_legs(2))
    chooser = _chooser()
    TempoAutos.populate(chooser)
    first = _option(chooser, "Left")
    TempoAutos.populate(chooser)
    assert _auto_registry.options_for_testing(chooser) == ["Left"]
    assert _option(chooser, "Left") is first
    assert sum(known.chooser is chooser for known in _auto_registry._choosers) == 1


def test_an_auto_registered_later_joins(commands):
    chooser = _chooser()
    TempoAutos.populate(chooser)
    later = Setlist.named("Later").drive(_two_legs(2))
    assert _auto_registry.options_for_testing(chooser) == ["Later"]
    pick(chooser, "Later")
    assert TempoAutos.selected() is later
    assert not later._is_frozen()


def test_a_listed_name_counts_for_auto_register_and_renames(commands):
    left = Setlist.named("Left").drive(_two_legs(2))
    TempoAutos.populate(_chooser())
    with pytest.raises(RuntimeError) as turned_off:
        TempoAutos.auto_register(False)
    assert str(turned_off.value) == _MESSAGES["autoRegisterAfterChooser"]["message"]
    with pytest.raises(RuntimeError) as renamed:
        TempoAutos.register("Other", left)
    assert str(renamed.value) == _MESSAGES["renamedAfterChooser"]["message"].format(name="Left")


def test_a_tempo_chooser_is_not_a_chooser_of_commands(commands):
    Setlist.named("Left").drive(_two_legs(2))
    with pytest.raises(TypeError):
        TempoAutos.populate(TempoAutos.chooser())


def _unfinished_setlist():
    broken = Setlist.named("Broken")
    return broken, lambda: broken.drive(_two_legs(2))


def _unfinished_route():
    broken = (Composer.named("Broken").start_at(_Pose(2, 2, 0)).origin_alliance(Alliance.BLUE)
              .reset_odometry(True).arrival(Arrival.STOP))
    return broken, lambda: broken.to(_Point(6.0, 2.0)).to(_Point(6.0, 5.0))


@pytest.mark.parametrize("unfinished", [_unfinished_setlist, _unfinished_route])
def test_an_auto_that_cannot_freeze_stays_out_of_the_robot_loop(
        commands, harness, robot, capsys, unfinished):
    broken, finish = unfinished()
    chooser = _chooser()
    TempoAutos.populate(chooser)
    option = _option(chooser, "Broken")
    other = _Probe("Holds the drivetrain", 1000, harness.drive)
    _enable(robot)
    commands.schedule(other)
    capsys.readouterr()
    harness.writes.clear()

    commands.schedule(option)
    assert _scheduled(commands, other), "a refused auto requires nothing"
    commands.run()
    assert not _scheduled(commands, option)
    console = capsys.readouterr().err
    assert console.count('[Tempo] the auto "Broken" ended:') == 1
    assert harness.writes, "the drivetrain was sent zero"

    commands.schedule(option)
    commands.run()
    assert not _scheduled(commands, option)
    assert 'the auto "Broken" ended' not in capsys.readouterr().err

    call(commands, "cancel", other)
    finish()
    _run_out(harness, commands, option, 30.0)
    assert harness.pose().y_m == pytest.approx(5.0, abs=0.2)


def test_an_auto_fixed_during_its_refused_run_releases_only_what_it_held(
        commands, harness, robot):
    broken = Setlist.named("Broken")
    chooser = _chooser()
    TempoAutos.populate(chooser)
    option = _option(chooser, "Broken")
    _enable(robot)
    commands.schedule(option)
    broken.drive(_two_legs(2))
    commands.run()
    assert not _scheduled(commands, option)
    assert call(commands, "requiring", harness.drive) is None


def test_a_composition_made_before_the_auto_could_freeze_stays_out_of_the_robot_loop(
        commands, harness, robot, capsys):
    broken = Setlist.named("Broken")
    chooser = _chooser()
    TempoAutos.populate(chooser)
    group = commands2.SequentialCommandGroup(_option(chooser, "Broken"), _Probe("after"))
    broken.drive(_two_legs(2))
    _enable(robot)
    capsys.readouterr()
    _run_out(harness, commands, group)
    assert ('the auto "Broken" ended: the command around this auto was made before the auto'
            " could freeze, so it does not hold the auto's subsystems; make it once the auto"
            " is complete") in capsys.readouterr().err
    assert harness.pose().x_m == pytest.approx(0.0, abs=1e-6)


def test_a_routine_with_no_drivetrain_stays_out_of_the_robot_loop(commands, robot, capsys):
    routine = TempoCalibration.top_speed()
    chooser = _chooser()
    TempoAutos.populate(chooser)
    option = _option(chooser, routine.name())
    Setlist._bindings = None
    _enable(robot)
    capsys.readouterr()
    commands.schedule(option)
    commands.run()
    assert not _scheduled(commands, option)
    assert f'the auto "{routine.name()}" ended' in capsys.readouterr().err


def test_a_default_is_readied_ahead_and_an_edit_still_takes_effect(
        commands, harness, robot, monkeypatch):
    monkeypatch.setattr(_auto_registry, "_ready_anywhere", True)
    route = _two_legs(2, "Taxi")
    other = Setlist.named("Other").drive(_two_legs(8))
    chooser = _chooser()
    _with_default(chooser, "Taxi")
    assert route.is_frozen() and _ahead.is_ahead(route), "a step's freeze readies the pick"
    readied = route._direct_auto()._scheduled_root
    assert readied is not None and readied._warms()
    assert not other._is_frozen(), "only the pick is readied"

    route.to(_Point(8.0, 5.0))
    assert not route.is_frozen()
    _enable(robot)
    _run_out(harness, commands, _option(chooser, "Taxi"), 30.0)
    assert harness.pose().x_m == pytest.approx(8.0, abs=0.2)
    assert harness.pose().y_m == pytest.approx(5.0, abs=0.2)


def test_a_non_tempo_default_readies_nothing(commands, monkeypatch):
    monkeypatch.setattr(_auto_registry, "_ready_anywhere", True)
    left = Setlist.named("Left").drive(_two_legs(2))
    chooser = _chooser()
    own = _Probe()
    _wpi_compat.chooser_ops(chooser).set_default_option("Drive forward", own)
    TempoAutos.populate(chooser)
    assert selected_of(chooser) is own
    assert not left._is_frozen()


def test_the_pick_follows_warm_while_disabled(commands, monkeypatch):
    config = dataclasses.replace(Tempo.config(), warm_while_disabled=False)
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: config))
    left = Setlist.named("Left").drive(_two_legs(2))
    chooser = _chooser()
    _with_default(chooser, "Left")
    for _ in range(5):
        commands.run()
    assert TempoAutos.selected() is left
    assert _auto_registry.pinned_for_testing() is None
    assert not left._is_frozen()


def _giving_up(harness, recover):
    slow = (Composer.start_at(_Pose(2, 2, 0)).origin_alliance(Alliance.BLUE)
            .reset_odometry(True).limits(0.2, 0.5, 1.0).to(_Point(8.0, 2.0)))
    return Setlist.named("Give up").drive(slow).give_up_after(0.5).run_on_failure(recover)


def test_a_recovery_hands_off_to_its_tail_from_a_scheduled_option(commands, harness, robot):
    intake = _Intake()
    recover = _Probe("recover", 60, intake)
    _giving_up(harness, recover)
    chooser = _chooser()
    TempoAutos.populate(chooser)
    option = _option(chooser, "Give up")
    _enable(robot)
    _run_out(harness, commands, option)
    assert recover.events == ["initialize"], "the option ended with the recovery still running"
    assert call(commands, "requiring", harness.drive) is None
    assert call(commands, "requiring", intake) is not None
    for _ in range(80):
        commands.run()
        harness.advance()
    assert recover.events == ["initialize", "finished"]


def test_a_recovery_runs_to_its_end_inside_a_composition(commands, harness, robot):
    intake = _Intake()
    recover = _Probe("recover", 60, intake)
    _giving_up(harness, recover)
    chooser = _chooser()
    TempoAutos.populate(chooser)
    group = commands2.SequentialCommandGroup(_option(chooser, "Give up"))
    _enable(robot)
    _run_out(harness, commands, group)
    assert recover.events == ["initialize", "finished"]


def test_scheduling_the_auto_takes_over_from_its_option(commands, harness, robot):
    left = Setlist.named("Left").drive(_two_legs(2))
    chooser = _chooser()
    TempoAutos.populate(chooser)
    option = _option(chooser, "Left")
    _enable(robot)
    commands.schedule(option)
    commands.run()
    left.schedule()
    assert not _scheduled(commands, option)
    root = left._scheduled_root
    assert _scheduled(commands, root) and root._running and root._through is None


def _loops(harness, commands, count=1):
    for _ in range(count):
        commands.run()
        harness.advance()


def _run_until_ended(harness, commands, *running, max_loops=200):
    for _ in range(max_loops):
        if not any(_scheduled(commands, command) for command in running):
            return
        _loops(harness, commands)
    pytest.fail("a command never finished")


def _two_steps():
    """a named auto of two steps that require nothing and end by loop count:
    a commands2 wait reads the wall clock, which these loops barely move."""
    return Setlist.named("Waits").then(_Probe("one", 3)).then(_Probe("two", 3))


@pytest.mark.parametrize("take", ["schedule", "start"])
def test_a_new_run_takes_the_root_from_an_option_in_a_composition(
        commands, harness, robot, take):
    waits = _two_steps()
    chooser = _chooser()
    TempoAutos.populate(chooser)
    option = _option(chooser, "Waits")
    after = _Probe("after")
    group = commands2.SequentialCommandGroup(option, after)
    _enable(robot)
    commands.schedule(group)
    _loops(harness, commands)
    root = waits._scheduled_root
    assert root._through is option and root._running
    starts = root._starts

    getattr(waits, take)()
    assert root._through is None and root._starts == starts + 1
    assert _scheduled(commands, root) and _scheduled(commands, group)
    _run_until_ended(harness, commands, group, root)
    assert after.events == ["initialize", "finished"], "the group went on"
    assert not root._running


def test_cancelling_the_auto_ends_its_run_inside_a_composition(commands, harness, robot):
    waits = Setlist.named("Waits").wait(5.0)
    chooser = _chooser()
    TempoAutos.populate(chooser)
    after = _Probe("after")
    group = commands2.SequentialCommandGroup(_option(chooser, "Waits"), after)
    _enable(robot)
    commands.schedule(group)
    _loops(harness, commands)
    root = waits._scheduled_root
    waits._started_root = root
    waits.cancel()
    assert not root._running and root._through is None
    _run_until_ended(harness, commands, group, max_loops=5)
    assert after.events == ["initialize", "finished"]


def test_a_second_option_takes_the_root_from_one_in_a_composition(commands, harness, robot):
    waits = _two_steps()
    first, second = _chooser(), _chooser()
    TempoAutos.populate(first)
    TempoAutos.populate(second)
    inside, scheduled_option = _option(first, "Waits"), _option(second, "Waits")
    after = _Probe("after")
    group = commands2.SequentialCommandGroup(inside, after)
    _enable(robot)
    commands.schedule(group)
    _loops(harness, commands)
    root = waits._scheduled_root
    starts = root._starts

    commands.schedule(scheduled_option)
    assert root._through is scheduled_option and root._starts == starts + 1
    _run_until_ended(harness, commands, group, scheduled_option)
    assert after.events == ["initialize", "finished"]
    assert not root._running and root._through is None


def test_an_option_starting_inside_a_loop_waits_for_a_scheduled_root_to_end(
        commands, harness, robot):
    waits = _two_steps()
    chooser = _chooser()
    TempoAutos.populate(chooser)
    option = _option(chooser, "Waits")
    group = commands2.SequentialCommandGroup(_Probe("first"), option)
    _enable(robot)
    waits.schedule()
    root = waits._scheduled_root
    starts = root._starts
    commands.schedule(group)
    _loops(harness, commands)
    assert not _scheduled(commands, root), "its cancel landed as the loop ended"
    assert root._starts == starts and root._through is None
    _loops(harness, commands)
    assert root._through is option and root._starts == starts + 1
    _run_until_ended(harness, commands, group)
    assert not root._running and root._through is None


def _calibration_with_drive(harness, runner):
    Setlist.configure(harness.drive, lambda: out_pose(harness.pose()), harness._reset, runner)
    routine = TempoCalibration.top_speed()
    chooser = _chooser()
    TempoAutos.populate(chooser)
    return routine, _option(chooser, routine.name())


def _assert_contained(commands, option, root, routine, capsys):
    assert not _scheduled(commands, option)
    assert root._through is None and not root._running
    routine.result()
    assert capsys.readouterr().err.count(f'the auto "{routine.name()}" ended') == 1
    assert call(commands, "requiring", Setlist._bindings[0]) is None


def test_a_calibration_whose_drive_output_raises_stays_out_of_the_robot_loop(
        commands, harness, robot, capsys):
    def broken(speeds):
        raise ValueError("the drive output failed")

    routine, option = _calibration_with_drive(harness, broken)
    _enable(robot)
    capsys.readouterr()
    commands.schedule(option)
    root = routine._scheduled_root
    assert root._through is option
    commands.run()
    _assert_contained(commands, option, root, routine, capsys)


def test_a_calibration_whose_finish_check_raises_stays_out_of_the_robot_loop(
        commands, harness, robot, capsys):
    routine, option = _calibration_with_drive(harness, lambda speeds: None)
    _enable(robot)
    capsys.readouterr()
    commands.schedule(option)
    root = routine._scheduled_root

    def broken():
        raise ValueError("the finish check failed")

    root.isFinished = root.is_finished = broken
    try:
        commands.run()
    finally:
        del root.isFinished, root.is_finished
    _assert_contained(commands, option, root, routine, capsys)


def test_a_calibration_whose_end_raises_stays_out_of_the_robot_loop(
        commands, harness, robot, capsys):
    failing = []

    def runner(speeds):
        if failing:
            raise ValueError("the drive output failed")

    routine, option = _calibration_with_drive(harness, runner)
    _enable(robot)
    capsys.readouterr()
    commands.schedule(option)
    root = routine._scheduled_root
    commands.run()
    failing.append(True)
    call(commands, "cancel", option)
    _assert_contained(commands, option, root, routine, capsys)


def _pending_on_a_cancelled_root(harness, commands, robot):
    """an auto that requires nothing, its direct root's cancel landed, and
    option A inside a group waiting to start on that root. Returns
    ``(auto, root, A, B, group)``, with B an option on a second chooser."""
    steps = _two_steps()
    first, second = _chooser(), _chooser()
    TempoAutos.populate(first)
    TempoAutos.populate(second)
    pending, newer = _option(first, "Waits"), _option(second, "Waits")
    group = commands2.SequentialCommandGroup(_Probe("first"), pending)
    _enable(robot)
    steps.schedule()
    root = steps._scheduled_root
    commands.schedule(group)
    _loops(harness, commands)
    assert not _scheduled(commands, root) and not root._running
    assert pending._waiting_for is root
    return steps, root, pending, newer, group


def test_a_pending_option_gives_way_to_a_newer_option(commands, harness, robot):
    _, root, pending, newer, group = _pending_on_a_cancelled_root(harness, commands, robot)
    starts = root._starts
    commands.schedule(newer)
    assert root._through is newer and root._starts == starts + 1
    _loops(harness, commands)
    assert root._through is newer and root._starts == starts + 1, "the newer run keeps the root"
    assert _scheduled(commands, newer)
    assert pending._waiting_for is None and not _scheduled(commands, group)
    _run_until_ended(harness, commands, newer)
    assert root._starts == starts + 1 and not root._running


def test_a_pending_option_gives_way_to_a_newer_schedule(commands, harness, robot):
    steps, root, pending, _, group = _pending_on_a_cancelled_root(harness, commands, robot)
    starts = root._starts
    steps.schedule()
    assert _scheduled(commands, root) and root._starts == starts + 1
    _loops(harness, commands)
    assert _scheduled(commands, root) and root._through is None
    assert root._starts == starts + 1, "the newer run keeps the root"
    assert pending._waiting_for is None and not _scheduled(commands, group)
    _run_until_ended(harness, commands, root)
    assert root._starts == starts + 1 and not root._running


def test_a_pending_option_gives_way_to_a_run_that_already_ended(commands, harness, robot):
    steps, root, pending, newer, group = _pending_on_a_cancelled_root(harness, commands, robot)
    starts = root._starts
    commands.schedule(newer)
    call(commands, "cancel", newer)
    assert not root._running and root._starts == starts + 1
    _loops(harness, commands)
    assert not root._running and root._starts == starts + 1
    assert pending._waiting_for is None and not _scheduled(commands, group)


def _calibration_on_two_choosers(harness, subsystem):
    drive = harness.drive if subsystem else _Drivetrain()
    Setlist.configure(drive, lambda: out_pose(harness.pose()), harness._reset, lambda speeds: None)
    routine = TempoCalibration.top_speed()
    first, second = _chooser(), _chooser()
    TempoAutos.populate(first)
    TempoAutos.populate(second)
    return routine, _option(first, routine.name()), _option(second, routine.name())


def _runs(routine):
    return [root for root in (routine._scheduled_root, routine._direct_root)
            if root is not None and root._running]


@pytest.mark.parametrize("subsystem", [True, False])
def test_a_second_option_ends_the_calibration_the_first_holds(
        commands, harness, robot, subsystem):
    routine, first, second = _calibration_on_two_choosers(harness, subsystem)
    _enable(robot)
    commands.schedule(first)
    commands.schedule(second)
    assert not _scheduled(commands, first) and _scheduled(commands, second)
    assert len(_runs(routine)) == 1
    call(commands, "cancel", second)
    assert not _scheduled(commands, first) and not _scheduled(commands, second)
    assert _runs(routine) == []
    routine.result()


@pytest.mark.parametrize("subsystem", [True, False])
def test_scheduling_a_calibration_ends_the_run_an_option_holds(
        commands, harness, robot, subsystem):
    routine, option, _ = _calibration_on_two_choosers(harness, subsystem)
    _enable(robot)
    commands.schedule(option)
    routine.schedule()
    assert not _scheduled(commands, option)
    assert _scheduled(commands, routine._scheduled_root)
    assert len(_runs(routine)) == 1 and routine._scheduled_root._through is None
    routine.cancel()
    assert _runs(routine) == []
    routine.result()


@pytest.mark.parametrize("subsystem", [True, False])
def test_starting_a_calibration_ends_the_run_an_option_holds(
        commands, harness, robot, subsystem):
    routine, option, _ = _calibration_on_two_choosers(harness, subsystem)
    _enable(robot)
    commands.schedule(option)
    routine.start()
    assert not _scheduled(commands, option)
    assert len(_runs(routine)) == 1
    routine.cancel()
    assert _runs(routine) == []
    routine.result()


def test_an_option_ends_the_calibration_start_began(commands, harness, robot):
    routine, option, _ = _calibration_on_two_choosers(harness, False)
    _enable(robot)
    routine.start()
    direct = routine._direct_root
    assert direct._running
    commands.schedule(option)
    assert not direct._running and not _direct_runs.is_running(routine)
    assert _runs(routine) == [routine._scheduled_root]
    call(commands, "cancel", option)
    assert _runs(routine) == []
    routine.result()


def test_scheduling_a_calibration_ends_the_run_start_began(commands, harness, robot):
    routine, _, _ = _calibration_on_two_choosers(harness, False)
    _enable(robot)
    routine.start()
    direct = routine._direct_root
    routine.schedule()
    assert not direct._running and not _direct_runs.is_running(routine)
    assert _runs(routine) == [routine._scheduled_root]
    routine.cancel()
    assert _runs(routine) == []
    routine.result()


def test_a_pending_option_gives_way_to_a_calibration_start(commands, harness, robot):
    routine, pending, _ = _calibration_on_two_choosers(harness, False)
    group = commands2.SequentialCommandGroup(_Probe("first"), pending)
    _enable(robot)
    routine.schedule()
    scheduled = routine._scheduled_root
    commands.schedule(group)
    _loops(harness, commands)
    assert not scheduled._running and pending._waiting_for is scheduled
    starts = scheduled._starts
    routine.start()
    _loops(harness, commands)
    assert pending._waiting_for is None and not _scheduled(commands, group)
    assert scheduled._starts == starts and not scheduled._running
    assert _runs(routine) == [routine._direct_root]
    routine.cancel()
    routine.result()


@pytest.mark.parametrize("site", ["pose", "speeds", "wheels", "output", "holding still",
                                  "failed tick"])
def test_robot_code_that_takes_the_calibration_ends_the_old_runs_use_of_its_handle(
        commands, harness, robot, monkeypatch, capsys, site):
    """each callback a calibration loop makes starts the routine again, which
    ends this run and hands its native handle to the worker to free. The free
    is recorded and held back until the test ends, so a late use is seen
    instead of reading freed memory. The old run also reports nothing, since
    the drivetrain is the new run's."""
    freed, late, armed = [], [], [None]
    real_free, real_tick = _lib.tempo_calibration_free_v1, _lib.tempo_calibration_tick_v1
    real_text = calibration._text

    def tick(handle, *rest):
        if handle in freed:
            late.append("tick")
        return -1 if site == "failed tick" and armed[0] == site else real_tick(handle, *rest)

    def text(handle, what):
        if handle in freed:
            late.append("text")
        return real_text(handle, what)

    monkeypatch.setattr(_lib, "tempo_calibration_free_v1", freed.append)
    monkeypatch.setattr(_lib, "tempo_calibration_tick_v1", tick)
    monkeypatch.setattr(calibration, "_text", text)

    def take(at):
        if armed[0] == at:
            armed[0] = None
            routine.start()
            routine.result()

    def pose():
        take("pose")
        return out_pose(harness.pose())

    def speeds():
        take("speeds")
        return ChassisSpeeds()

    def wheels():
        take("wheels")
        return [0.0, 0.0, 0.0, 0.0]

    def output(_):
        take(site if site in ("holding still", "failed tick") else "output")

    Setlist.configure(_Drivetrain(), pose, harness._reset, output, speeds)
    routine = TempoCalibration.top_speed().wheel_distances(wheels)
    chooser = _chooser()
    TempoAutos.populate(chooser)
    option = _option(chooser, routine.name())
    _enable(robot)
    if site == "holding still":
        # a refused calibration holds no handle and holds the robot still
        def refuse(self):
            raise ValueError("refused settings")

        monkeypatch.setattr(type(routine), "_settings", refuse)
    try:
        commands.schedule(option)
        routine.result()
        capsys.readouterr()
        armed[0] = site
        commands.run()
        assert armed[0] is None, "the callback ran"
        assert late == []
        assert f'the auto "{routine.name()}" ended' not in capsys.readouterr().err
        assert not _scheduled(commands, option)
        assert _runs(routine) == [routine._direct_root]
    finally:
        armed[0] = None
        routine.cancel()
        routine.result()
        for handle in freed:
            real_free(handle)


def _without_a_subsystem(harness):
    Setlist.configure(_Drivetrain(), lambda: out_pose(harness.pose()), harness._reset,
                      harness._command)


def _overlap_auto(kind):
    return (Setlist.named("Left").drive(_two_legs(2)) if kind == "setlist"
            else _two_legs(2, "Left"))


def _owner(auto):
    return auto._direct_auto() if isinstance(auto, Composer) else auto


def _live(auto):
    owner = _owner(auto)
    return [root for root in (owner._direct_root, owner._scheduled_root)
            if root is not None and root._running]


def _update_to_the_end(harness, auto, max_loops=1000):
    for _ in range(max_loops):
        if auto.is_finished():
            return
        Tempo.update()
        harness.advance()
    pytest.fail("the auto never finished")


@pytest.mark.parametrize("kind", ["setlist", "route"])
def test_a_start_ends_the_run_an_option_holds(commands, harness, robot, kind):
    _without_a_subsystem(harness)
    auto = _overlap_auto(kind)
    chooser = _chooser()
    TempoAutos.populate(chooser)
    option = _option(chooser, "Left")
    _enable(robot)
    commands.schedule(option)
    _loops(harness, commands, 3)
    auto.start()
    assert not _scheduled(commands, option)
    assert _live(auto) == [_owner(auto)._direct_root]
    _update_to_the_end(harness, auto)
    assert _live(auto) == []
    assert harness.pose().y_m == pytest.approx(5.0, abs=0.2)


@pytest.mark.parametrize("kind", ["setlist", "route"])
def test_an_option_ends_the_run_a_start_began(commands, harness, robot, kind):
    _without_a_subsystem(harness)
    auto = _overlap_auto(kind)
    chooser = _chooser()
    TempoAutos.populate(chooser)
    option = _option(chooser, "Left")
    _enable(robot)
    auto.start()
    Tempo.update()
    harness.advance()
    commands.schedule(option)
    owner = _owner(auto)
    assert not _direct_runs.is_running(owner)
    assert _live(auto) == [owner._scheduled_root]
    _run_until_ended(harness, commands, option, max_loops=1000)
    assert _live(auto) == []
    assert harness.pose().y_m == pytest.approx(5.0, abs=0.2)


@pytest.mark.parametrize("kind", ["setlist", "route"])
def test_a_start_ends_the_run_of_an_option_in_a_group(commands, harness, robot, kind):
    _without_a_subsystem(harness)
    auto = _overlap_auto(kind)
    chooser = _chooser()
    TempoAutos.populate(chooser)
    after = _Probe("after")
    group = commands2.SequentialCommandGroup(_option(chooser, "Left"), after)
    _enable(robot)
    commands.schedule(group)
    _loops(harness, commands, 3)
    auto.start()
    assert _live(auto) == [_owner(auto)._direct_root]
    _run_until_ended(harness, commands, group, max_loops=5)
    assert after.events == ["initialize", "finished"]
    assert _live(auto) == [_owner(auto)._direct_root]
    auto.cancel()
    assert _live(auto) == []


@pytest.mark.parametrize("kind", ["setlist", "route"])
@pytest.mark.parametrize("first", ["schedule", "start"])
def test_schedule_and_start_leave_one_run(commands, harness, robot, kind, first):
    _without_a_subsystem(harness)
    auto = _overlap_auto(kind)
    _enable(robot)
    getattr(auto, first)()
    Tempo.update()
    commands.run()
    harness.advance()
    getattr(auto, "start" if first == "schedule" else "schedule")()
    owner = _owner(auto)
    expected = owner._direct_root if first == "schedule" else owner._scheduled_root
    assert _live(auto) == [expected]
    assert _scheduled(commands, owner._scheduled_root) == (first == "start")
    assert _direct_runs.is_running(owner) == (first == "schedule")
    auto.cancel()
    assert _live(auto) == []


class _Calls(UserCommand):
    """a command that calls ``action`` once, inside a scheduler loop."""

    def __init__(self, action):
        super().__init__()
        self.action = action

    def execute(self):
        self.action()

    def isFinished(self):
        return True


@pytest.mark.parametrize("kind", ["setlist", "route"])
def test_a_start_inside_a_scheduler_loop_leaves_one_run(commands, harness, robot, kind):
    _without_a_subsystem(harness)
    auto = _overlap_auto(kind)
    _enable(robot)
    auto.schedule()
    owner = _owner(auto)
    scheduled = owner._scheduled_root
    live_inside = []

    def start():
        auto.start()
        live_inside.append(_live(auto))

    commands.schedule(_Calls(start))
    _loops(harness, commands)
    assert live_inside == [[owner._direct_root]]
    assert not _scheduled(commands, scheduled)
    assert _live(auto) == [owner._direct_root]
    auto.cancel()
    assert _live(auto) == []


@pytest.mark.parametrize("kind", ["setlist", "calibration"])
def test_an_option_waits_for_a_root_given_up_inside_the_same_loop(
        commands, harness, robot, kind):
    """a scheduled root that lost its run to ``start()`` stays listed until the
    loop's end, when its cancel lands: an option starting on it in that loop
    would be ended by that cancel. An auto that drives requires the drivetrain,
    so the scheduler never holds its root beside a group running its option;
    these two require nothing."""
    if kind == "calibration":
        routine, option, _ = _calibration_on_two_choosers(harness, False)
        auto = routine
    else:
        _without_a_subsystem(harness)
        auto = _two_steps()
        chooser = _chooser()
        TempoAutos.populate(chooser)
        option = _option(chooser, "Waits")
    owner = auto
    group = commands2.SequentialCommandGroup(_Probe("first"), option)
    _enable(robot)
    auto.schedule()
    root = owner._scheduled_root
    commands.schedule(_Calls(auto.start))
    commands.schedule(group)
    commands.run()
    assert not _scheduled(commands, root), "the cancel landed as the loop ended"
    assert option._waiting_for is root
    assert not root._running and not owner._direct_root._running
    commands.run()
    assert root._through is option and root._running
    assert owner._direct_root is not None and not owner._direct_root._running
    call(commands, "cancelAll")
    assert not root._running
    if kind == "calibration":
        routine.result()


_CALIBRATION_PAIRS = [pair for held in ("command", "group")
                      for other in ("start", "schedule", "option")
                      for pair in ((held, other), (other, held))]


@pytest.fixture
def native_runs(monkeypatch):
    """counts the core calibrations made and freed."""
    counts = {"new": 0, "free": 0}
    real_new, real_free = _lib.tempo_calibration_new_v1, _lib.tempo_calibration_free_v1

    def made(*args):
        counts["new"] += 1
        return real_new(*args)

    def freed(handle):
        counts["free"] += 1
        return real_free(handle)

    monkeypatch.setattr(_lib, "tempo_calibration_new_v1", made)
    monkeypatch.setattr(_lib, "tempo_calibration_free_v1", freed)
    return counts


def _live_calibrations(routine):
    return [root for root in (routine._scheduled_root, routine._direct_root,
                              getattr(routine, "_command_root", None))
            if root is not None and root._running]


@pytest.mark.parametrize("first,second", _CALIBRATION_PAIRS)
def test_a_calibration_has_one_run_whoever_starts_it(
        commands, harness, robot, native_runs, first, second):
    routine, option, _ = _calibration_on_two_choosers(harness, False)
    made = routine.command()
    after = _Probe("after")
    group = None
    if "group" in (first, second):
        group = commands2.SequentialCommandGroup(made, after)
    begin = {"command": lambda: commands.schedule(made),
             "group": lambda: commands.schedule(group),
             "start": routine.start,
             "schedule": routine.schedule,
             "option": lambda: commands.schedule(option)}
    held = {"command": lambda: _scheduled(commands, made),
            "option": lambda: _scheduled(commands, option),
            "schedule": lambda: _scheduled(commands, routine._scheduled_root),
            "start": lambda: _direct_runs.is_running(routine),
            "group": lambda: made._running}
    _enable(robot)
    begin[first]()
    routine.result()
    _loops(harness, commands, 2)
    Tempo.update()
    assert len(_live_calibrations(routine)) == 1
    begin[second]()
    assert len(_live_calibrations(routine)) == 1, "one run is live"
    assert held[second](), "the newer run holds it"
    assert not held[first](), "the older run ended"
    routine.result()
    _loops(harness, commands, 3)
    Tempo.update()
    assert len(_live_calibrations(routine)) == 1
    assert held[second]()
    if first == "group":
        assert after.events == ["initialize", "finished"], "the group went on"
        assert not _scheduled(commands, group)
    if first in ("command", "option"):
        assert not held[first](), "nothing is left scheduled"
    routine.cancel()
    call(commands, "cancelAll")
    routine.result()
    assert _live_calibrations(routine) == []
    assert native_runs["new"] == native_runs["free"] == 2, native_runs


def test_a_calibration_command_is_the_same_command_each_time(commands, harness):
    Setlist.configure(_Drivetrain(), lambda: out_pose(harness.pose()), harness._reset,
                      lambda speeds: None)
    routine = TempoCalibration.top_speed()
    assert routine.command() is routine.command()


def test_a_finished_run_whose_zero_output_restarts_it_reports_its_own_state(
        commands, harness, robot, monkeypatch):
    armed = []

    def output(_):
        if armed:
            armed.clear()
            routine.schedule()

    Setlist.configure(_Drivetrain(), lambda: out_pose(harness.pose()), harness._reset, output)
    routine = TempoCalibration.top_speed()
    chooser = _chooser()
    TempoAutos.populate(chooser)
    option = _option(chooser, routine.name())
    stops, published = [], []
    real_stop = _lib.tempo_calibration_stop_v1
    real_publish = calibration._Run._publish

    def stop(*args):
        stops.append(args[0])
        return real_stop(*args)

    def publish(self, name, finished, text, report):
        published.append((name, finished))
        real_publish(self, name, finished, text, report)

    monkeypatch.setattr(_lib, "tempo_calibration_stop_v1", stop)
    monkeypatch.setattr(calibration._Run, "_publish", publish)
    _enable(robot)
    commands.schedule(option)
    routine.result()
    _loops(harness, commands, 3)
    root = routine._scheduled_root
    name = root._current
    assert name
    root._status = 1
    armed.append(True)
    call(commands, "cancel", option)
    routine.result()
    assert (name, True) in published
    assert stops == [], "a run that had finished is not stopped"
    assert root._running, "the zero output started the next run"
    routine.cancel()
    routine.result()


_WAYS = ["start", "schedule", "option"]


def _begin(way, auto, chooser, name, commands):
    if way == "option":
        commands.schedule(_option(chooser, name))
    else:
        getattr(auto, way)()


def _root_of_way(way, auto):
    owner = _owner(auto)
    return owner._direct_root if way == "start" else owner._scheduled_root


def _one_loop(harness, commands):
    Tempo.update()
    commands.run()
    harness.advance()


def _pair(kind):
    if kind == "setlist":
        return (Setlist.named("A").drive(_two_legs(2)), Setlist.named("B").drive(_two_legs(8)))
    return _two_legs(2, "A"), _two_legs(8, "B")


@pytest.mark.parametrize("kind", ["setlist", "route"])
@pytest.mark.parametrize("first,second,other_auto", [
    (first, second, other_auto) for first in _WAYS for second in _WAYS
    for other_auto in (False, True) if first != second or other_auto])
def test_the_run_started_last_keeps_the_drivetrain(
        commands, harness, robot, kind, first, second, other_auto):
    _without_a_subsystem(harness)
    a, b = _pair(kind)
    chooser = _chooser()
    TempoAutos.populate(chooser)
    target, name = (b, "B") if other_auto else (a, "A")
    _enable(robot)
    _begin(first, a, chooser, "A", commands)
    _one_loop(harness, commands)
    _begin(second, target, chooser, name, commands)
    kept = _root_of_way(second, target)
    assert _live(a) + (_live(b) if other_auto else []) == [kept]
    if first == "option" and (other_auto or second != "option"):
        assert not _scheduled(commands, _option(chooser, "A"))
    harness.writes.clear()
    for _ in range(3):
        _one_loop(harness, commands)
    assert len(harness.writes) == 3, "one run commands the drivetrain each loop"
    assert _live(a) + (_live(b) if other_auto else []) == [kept]
    call(commands, "cancelAll")
    Tempo.stop()
    assert _live(a) == [] and _live(b) == []


@pytest.mark.parametrize("quiet_way,driver_way", [
    (quiet, driver) for quiet in _WAYS for driver in _WAYS if (quiet, driver) != ("start", "start")])
@pytest.mark.parametrize("quiet_first", [True, False])
def test_an_auto_with_no_route_runs_beside_one_that_drives(
        commands, harness, robot, quiet_way, driver_way, quiet_first):
    _without_a_subsystem(harness)
    lights = _Intake()
    quiet = Setlist.named("Lights").then(_Probe("lights", 100000, lights))
    driver = Setlist.named("Driver").drive(_two_legs(2))
    chooser = _chooser()
    TempoAutos.populate(chooser)
    _enable(robot)
    order = [(quiet_way, quiet, "Lights"), (driver_way, driver, "Driver")]
    for way, auto, name in (order if quiet_first else order[::-1]):
        _begin(way, auto, chooser, name, commands)
        _one_loop(harness, commands)
    assert _live(quiet) == [_root_of_way(quiet_way, quiet)]
    assert _live(driver) == [_root_of_way(driver_way, driver)]
    call(commands, "cancelAll")
    Tempo.stop()


def test_a_start_ends_whatever_start_began_with_or_without_a_route(commands, harness, robot):
    _without_a_subsystem(harness)
    quiet = Setlist.named("Lights").then(_Probe("lights", 100000))
    driver = Setlist.named("Driver").drive(_two_legs(2))
    _enable(robot)
    quiet.start()
    driver.start()
    assert _live(quiet) == [] and _live(driver) == [driver._direct_root]
    Tempo.stop()


def test_a_hand_made_command_is_not_ended_by_another_run(commands, harness, robot):
    _without_a_subsystem(harness)
    made_for = Setlist.named("Made").drive(_two_legs(2))
    other = Setlist.named("Other").drive(_two_legs(8))
    made = made_for.command()
    _enable(robot)
    commands.schedule(made)
    other.start()
    assert made._running and _scheduled(commands, made)
    made_for.start()
    assert made._running and _scheduled(commands, made)
    call(commands, "cancelAll")
    Tempo.stop()


@pytest.mark.parametrize("way", _WAYS)
def test_a_calibration_in_a_group_leaves_another_auto_driving(commands, harness, robot, way):
    routine, _, _ = _calibration_on_two_choosers(harness, False)
    driver = Setlist.named("Driver").drive(_two_legs(2))
    chooser = _chooser()
    TempoAutos.populate(chooser)
    after = _Probe("after")
    group = commands2.SequentialCommandGroup(routine.command(), after)
    _enable(robot)
    _begin(way, driver, chooser, "Driver", commands)
    commands.schedule(group)
    assert _live(driver) == [_root_of_way(way, driver)]
    assert routine.command()._running
    call(commands, "cancelAll")
    Tempo.stop()
    routine.result()


@pytest.mark.parametrize("way", _WAYS)
def test_a_driving_run_ends_a_calibration_in_a_group(commands, harness, robot, way):
    routine, _, _ = _calibration_on_two_choosers(harness, False)
    driver = Setlist.named("Driver").drive(_two_legs(2))
    chooser = _chooser()
    TempoAutos.populate(chooser)
    after = _Probe("after")
    group = commands2.SequentialCommandGroup(routine.command(), after)
    _enable(robot)
    commands.schedule(group)
    _begin(way, driver, chooser, "Driver", commands)
    assert not routine.command()._running
    assert _live(driver) == [_root_of_way(way, driver)]
    _run_until_ended(harness, commands, group, max_loops=5)
    assert after.events == ["initialize", "finished"]
    call(commands, "cancelAll")
    Tempo.stop()
    routine.result()


@pytest.mark.parametrize("way", _WAYS)
def test_a_calibration_command_on_its_own_ends_another_auto(commands, harness, robot, way):
    routine, _, _ = _calibration_on_two_choosers(harness, False)
    driver = Setlist.named("Driver").drive(_two_legs(2))
    chooser = _chooser()
    TempoAutos.populate(chooser)
    _enable(robot)
    _begin(way, driver, chooser, "Driver", commands)
    commands.schedule(routine.command())
    assert _live(driver) == [] and routine.command()._running
    call(commands, "cancelAll")
    Tempo.stop()
    routine.result()


@pytest.mark.parametrize("way", ["start", "option"])
def test_a_calibration_step_leaves_the_auto_it_runs_in(commands, harness, robot, way):
    routine, _, _ = _calibration_on_two_choosers(harness, False)
    parent = (Setlist.named("Parent").then(routine.command()).drive(_two_legs(2)))
    chooser = _chooser()
    TempoAutos.populate(chooser)
    _enable(robot)
    _begin(way, parent, chooser, "Parent", commands)
    routine.result()
    for _ in range(3):
        _one_loop(harness, commands)
    assert _live(parent) == [_root_of_way(way, parent)]
    assert routine.command()._running
    call(commands, "cancelAll")
    Tempo.stop()
    routine.result()


def test_a_pending_option_gives_way_to_another_auto_that_drives(commands, harness, robot):
    routine, pending, _ = _calibration_on_two_choosers(harness, False)
    driver = Setlist.named("Driver").drive(_two_legs(2))
    group = commands2.SequentialCommandGroup(_Probe("first"), pending)
    _enable(robot)
    routine.schedule()
    scheduled = routine._scheduled_root
    commands.schedule(group)
    _loops(harness, commands)
    assert pending._waiting_for is scheduled and not scheduled._running
    driver.start()
    _loops(harness, commands)
    assert pending._waiting_for is None and not scheduled._running
    assert _live(driver) == [driver._direct_root]
    call(commands, "cancelAll")
    Tempo.stop()
    routine.result()


def test_a_scheduled_run_drops_a_start_waiting_for_update_to_end(commands, harness, robot):
    _without_a_subsystem(harness)
    waiting = Setlist.named("Waiting").drive(_two_legs(8))
    newest = Setlist.named("Newest").drive(_two_legs(5))
    chooser = _chooser()
    TempoAutos.populate(chooser)
    calls = []

    def inside_update():
        if not calls:
            calls.append(True)
            waiting.start()
            commands.schedule(_option(chooser, "Newest"))

    running = Setlist.named("Running").then(_Calls(inside_update)).then(_Probe("hold", 100000))
    _enable(robot)
    running.start()
    Tempo.update()
    assert calls
    assert _live(running) == [running._direct_root], "it has no route, so it keeps running"
    assert _live(waiting) == [], "the run started after it keeps the drivetrain"
    assert _live(newest) == [newest._scheduled_root]
    assert waiting.is_finished(), "a start that never began counts as ended"
    call(commands, "cancelAll")
    Tempo.stop()


@pytest.mark.parametrize("first", _WAYS)
@pytest.mark.parametrize("second", _WAYS)
def test_a_drivetrain_subsystem_leaves_the_scheduler_to_arbitrate(
        commands, harness, robot, first, second):
    a, b = _pair("setlist")
    chooser = _chooser()
    TempoAutos.populate(chooser)
    _enable(robot)
    _begin(first, a, chooser, "A", commands)
    commands.run()
    _begin(second, b, chooser, "B", commands)
    assert _live(a) == [] and _live(b) == [b._scheduled_root]
    assert call(commands, "requiring", harness.drive) is (
        _option(chooser, "B") if second == "option" else b._scheduled_root)
    assert _auto_module._live_runs == [], "the scheduler arbitrates; nothing is recorded"
    call(commands, "cancelAll")


def test_populate_on_a_real_selectable(commands, harness, robot):
    tunables = pytest.importorskip("tunables")
    left = Setlist.named("Left").drive(_two_legs(2))
    chooser = tunables.Selectable()
    heard = []
    chooser.on_change(lambda *change: heard.append(change[-1]))
    _with_default(chooser, "Left")
    own = _Probe()
    chooser.add("Drive forward", own)
    assert list(chooser._values) == ["Left", "Drive forward"]
    option = chooser.get_selected()
    assert isinstance(option, AutoOption) and option.auto is left
    assert TempoAutos.selected() is left
    pick(chooser, "Drive forward")
    assert heard == [own] and TempoAutos.selected() is None
    pick(chooser, "Left")
    _enable(robot)
    _run_out(harness, commands, chooser.get_selected(), 30.0)
    assert harness.pose().y_m == pytest.approx(5.0, abs=0.2)
