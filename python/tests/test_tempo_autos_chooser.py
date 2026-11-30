"""a ``TempoAutos`` chooser is a stock chooser of the registered autos with no
default and no "None" option, and the auto picked on it while disabled is
pre-planned on the loop that runs autos: ``Tempo.update()`` warms the root
``start()`` runs, the scheduler's loop the root ``schedule()`` runs. The pick
stays pinned, a new pick re-plans, and enabling unpins it without dropping what
it warmed. Mirrors Java ``TempoAutosChooserTest``."""

from __future__ import annotations

import json
import time
from pathlib import Path

import pytest

pytest.importorskip("commands2")

import wpiutil  # noqa: E402

from tempo import Alliance, Arrival, Auto, Composer, Setlist, Tempo, TempoAutos
from tempo._geometry import _Point, _Pose
from tempo import _auto_registry  # noqa: E402
from tempo.tempo_facade import _Drivetrain  # noqa: E402
from tempo.wpi import _warm_selection  # noqa: E402
from tempo._geometry import out_pose  # noqa: E402

from ._setlist_harness import harness  # noqa: F401,E402  (fixture)

_MESSAGES = json.loads((Path(__file__).resolve().parents[2] / "tests" / "fixtures" / "api"
                        / "autoRegistry.json").read_text(encoding="utf-8"))["messages"]


class _Robot:
    disabled = True


@pytest.fixture
def robot(harness):
    state = _Robot()
    _auto_registry.set_disabled_for_testing(lambda: state.disabled)
    return state


@pytest.fixture
def without_subsystem(robot, harness):
    """a robot whose drivetrain is no commands2 subsystem, so ``start()`` runs
    an auto through ``Tempo.update()``."""
    Setlist.configure(_Drivetrain(), lambda: out_pose(harness.pose()), harness._reset,
                      harness._command)
    return robot


def _scheduler_loop(harness):
    harness.scheduler.begin_loop()
    harness.scheduler.loop()


def _two_legs(y, name=None):
    starter = Composer if name is None else Composer.named(name)
    return (starter.start_at(_Pose(2, y, 0)).origin_alliance(Alliance.BLUE)
            .reset_odometry(True).arrival(Arrival.STOP).to(_Point(6.0, y)).to(_Point(6.0, y + 3.0)))


if hasattr(wpiutil, "SendableBuilder"):
    class _Builder(wpiutil.SendableBuilder):
        """a SendableBuilder that only keeps the string properties' setters, so a
        test selects on a chooser as a dashboard does, without NetworkTables."""

        def __init__(self):
            super().__init__()
            self.setters = {}

        def addStringProperty(self, key, getter, setter):
            self.setters[key] = setter

        def getBackendKind(self):
            return wpiutil.SendableBuilder.BackendKind.kUnknown

        def isPublished(self):
            return False

    def _ignore(self, *args, **kwargs):
        return None

    for _name in dir(wpiutil.SendableBuilder):
        if _name[0].islower() and _name not in _Builder.__dict__:
            setattr(_Builder, _name, _ignore)


def pick(chooser, name):
    """select ``name`` on ``chooser`` as a dashboard does: through the
    "selected" property a SendableChooser's initSendable publishes, or the
    "selected" tunable of RobotPy 2027.0.0a7's ``tunables.Selectable``. Either
    fires the chooser's change listener."""
    if hasattr(chooser, "initSendable"):
        builder = _Builder()
        chooser.initSendable(builder)
        builder.setters["selected"](name)
        return
    chooser._selected.set(name)
    chooser._changed("selected")


def selected_of(chooser):
    """the option ``chooser`` has selected, under either year's chooser."""
    get = getattr(chooser, "getSelected", None) or chooser.get_selected
    return get()


def _warm(root, loop):
    for _ in range(500):
        if root.warm_progress().ready:
            return
        loop()
        time.sleep(0.002)


def test_the_chooser_has_no_default_and_no_none_option(robot):
    left = Setlist.named("Left").drive(_two_legs(2))
    chooser = TempoAutos.chooser()
    assert selected_of(chooser) is None
    assert TempoAutos.selected() is None
    assert _auto_registry.options_for_testing(chooser) == ["Left"]
    with_default = TempoAutos.chooser(left)
    assert selected_of(with_default) is left


def test_route_schedules_and_internal_setlists_never_register(robot):
    Setlist._set_scheduler_for_testing(lambda command: None)
    route = _two_legs(2)
    route.warmup()
    route.schedule()
    Setlist._unregistered("Internal").drive(_two_legs(8))
    Setlist.named("Real").drive(_two_legs(4))
    assert TempoAutos.names() == ["Real"]
    named = _two_legs(6, "Taxi")
    named.schedule()
    assert named._direct_auto()._root_for_testing(False).getName() == "Taxi"
    assert TempoAutos.names() == ["Real", "Taxi"]


def test_the_chooser_lists_autos_registered_after_it(robot):
    chooser = TempoAutos.chooser()
    later = Setlist.named("Later").drive(_two_legs(2))
    assert _auto_registry.options_for_testing(chooser) == ["Later"]
    pick(chooser, "Later")
    assert selected_of(chooser) is later


def test_the_newest_chooser_or_the_one_picked_on_last_is_the_pick(robot):
    left = Setlist.named("Left").drive(_two_legs(2))
    right = Setlist.named("Right").drive(_two_legs(8))
    first = TempoAutos.chooser()
    second = TempoAutos.chooser()
    pick(first, "Left")
    assert TempoAutos.selected() is left
    pick(second, "Right")
    assert TempoAutos.selected() is right


def test_a_pick_while_disabled_pre_plans_the_started_root_and_pins_it(without_subsystem, harness):
    robot = without_subsystem
    left = Setlist.named("Left").drive(_two_legs(2))
    right = Setlist.named("Right").drive(_two_legs(8))
    chooser = TempoAutos.chooser()
    pick(chooser, "Left")
    assert TempoAutos.selected() is left

    left_root = left._root_for_testing(True)
    _warm(left_root, Tempo.update)
    assert left_root.warm_progress().ready
    assert _warm_selection.pinned_for_testing(left_root)
    assert _auto_registry.pinned_for_testing() is left

    pick(chooser, "Right")
    right_root = right._root_for_testing(True)
    for _ in range(5):
        # Tempo.update() runs beside the scheduler, here on an enabled loop
        _scheduler_loop(harness)
        robot.disabled = False
        Tempo.update()
        robot.disabled = True
    assert not _warm_selection.pinned_for_testing(right_root), (
        "beside Tempo.update(), the scheduler's loop leaves the pre-plan to it")
    _warm(right_root, Tempo.update)
    assert right_root.warm_progress().ready
    assert _warm_selection.pinned_for_testing(right_root)
    assert not _warm_selection.pinned_for_testing(left_root)

    robot.disabled = False
    Tempo.update()
    assert _auto_registry.pinned_for_testing() is None
    assert not _warm_selection.pinned_for_testing(right_root)
    assert right_root.warm_progress().ready


def test_the_pinned_pick_outlasts_the_stale_limit(without_subsystem):
    left = Setlist.named("Left").drive(_two_legs(2))
    TempoAutos.pre_plan(lambda: left)
    root = left._root_for_testing(True)
    _warm(root, Tempo.update)
    other = Setlist._unregistered("Other").drive(_two_legs(8)).command()
    for _ in range(2 * _warm_selection.STALE_EPOCHS + 5):
        other.warmup()
    assert root.warm_progress().ready


def test_the_scheduler_loop_pre_plans_the_scheduled_root(robot, harness):
    started = []
    Setlist._set_scheduler_for_testing(started.append)
    taxi = _two_legs(2, "Taxi")
    current = [taxi]
    TempoAutos.pre_plan(lambda: current[0])
    root = taxi._direct_auto()._root_for_testing(False)

    for _ in range(5):
        Tempo.update()
    assert not _warm_selection.pinned_for_testing(root), (
        "Tempo.update() runs no root the scheduler runs")
    _warm(root, lambda: _scheduler_loop(harness))
    assert root.warm_progress().ready
    assert _warm_selection.pinned_for_testing(root)

    current[0] = None
    _scheduler_loop(harness)
    assert not _warm_selection.pinned_for_testing(root)


def test_start_and_schedule_run_the_root_pre_planning_warmed(robot, harness):
    started = []
    Setlist._set_scheduler_for_testing(started.append)
    left = Setlist.named("Left").drive(_two_legs(2))
    TempoAutos.pre_plan(lambda: left)
    root = left._root_for_testing(False)
    _warm(root, lambda: _scheduler_loop(harness))
    assert root.warm_progress().ready
    left.start()
    left.schedule()
    assert started == [root, root]


def test_a_schedule_without_the_subsystem_starts_on_what_pre_planning_warmed(
        without_subsystem, harness):
    robot = without_subsystem
    Setlist._set_scheduler_for_testing(harness.scheduler.schedule)
    left = Setlist.named("Left").drive(_two_legs(2)).drive(_two_legs(8))
    TempoAutos.pre_plan(lambda: left)
    root = left._root_for_testing(True)
    _warm(root, Tempo.update)
    first = root._routes[0]._ready_auto
    second = root._routes[1]._ready_auto
    assert first is not None and second is not None
    # beside Tempo.update(), the scheduler's loop leaves the root schedule()
    # runs unmade
    _scheduler_loop(harness)
    assert left._scheduled_root is None
    robot.disabled = False
    left.schedule()
    scheduled = left._scheduled_root
    try:
        assert scheduled._routes[0]._auto is first
        assert scheduled._routes[1]._ready_auto is second
    finally:
        left.cancel()


def test_a_scheduler_loop_pre_plans_for_a_robot_that_never_calls_update(
        without_subsystem, harness):
    robot = without_subsystem
    Setlist._set_scheduler_for_testing(harness.scheduler.schedule)
    left = Setlist.named("Left").drive(_two_legs(2))
    TempoAutos.pre_plan(lambda: left)
    for _ in range(500):
        root = left._direct_root
        if root is not None and root.warm_progress().ready:
            break
        _scheduler_loop(harness)
        time.sleep(0.002)
    root = left._direct_root
    assert root is not None and root.warm_progress().ready
    warmed = root._routes[0]._ready_auto
    assert warmed is not None
    # an auto of this robot can only be scheduled: the loop makes that root
    # ahead
    _scheduler_loop(harness)
    assert left._scheduled_root is not None
    robot.disabled = False
    left.schedule()
    try:
        assert left._scheduled_root._routes[0]._auto is warmed
    finally:
        left.cancel()


def test_a_route_command_robot_code_made_takes_over_what_update_pre_planned(
        without_subsystem, harness):
    # a chooser of commands on a robot bound without its subsystem holds the
    # route's command
    robot = without_subsystem
    taxi = _two_legs(2, "Taxi")
    made = taxi.command()
    TempoAutos.pre_plan(lambda: taxi)
    root = taxi._direct_auto()._root_for_testing(True)
    _warm(root, Tempo.update)
    warmed = root._routes[0]._ready_auto
    assert warmed is not None
    robot.disabled = False
    harness.scheduler.schedule(made)
    try:
        assert made._routes[0]._auto is warmed
    finally:
        harness.scheduler.cancel(made)


def _starts_on_the_warmed_tree(auto, made, harness, robot):
    TempoAutos.pre_plan(lambda: auto)
    owner = auto._direct_auto() if isinstance(auto, Composer) else auto
    root = owner._root_for_testing(False)
    _warm(root, lambda: _scheduler_loop(harness))
    assert root.warm_progress().ready
    warmed = root._routes[0]._ready_auto
    assert warmed is not None
    robot.disabled = False
    harness.scheduler.schedule(made)
    try:
        assert made._routes[0]._auto is warmed
    finally:
        harness.scheduler.cancel(made)


def test_a_route_command_robot_code_made_starts_on_what_pre_planning_warmed(robot, harness):
    # a chooser of commands holds the route's command; pre_plan names the route.
    taxi = _two_legs(2, "Taxi")
    _starts_on_the_warmed_tree(taxi, taxi.command(), harness, robot)


def test_a_setlist_command_robot_code_made_starts_on_what_pre_planning_warmed(robot, harness):
    left = Setlist.named("Left").drive(_two_legs(2))
    _starts_on_the_warmed_tree(left, left.command(), harness, robot)


def test_enabling_unpins_on_either_loop(robot, harness):
    left = Setlist.named("Left").drive(_two_legs(2))
    TempoAutos.pre_plan(lambda: left)
    root = left._root_for_testing(False)
    _warm(root, lambda: _scheduler_loop(harness))
    assert _warm_selection.pinned_for_testing(root)
    robot.disabled = False
    Tempo.update()
    assert _auto_registry.pinned_for_testing() is None
    assert not _warm_selection.pinned_for_testing(root)
    assert root.warm_progress().ready


def test_an_auto_that_cannot_plan_reports_once_and_the_loop_keeps_running(without_subsystem,
                                                                         capsys):
    empty = Setlist._unregistered("Empty")
    TempoAutos.register("Empty", empty)
    TempoAutos.pre_plan(lambda: empty)
    capsys.readouterr()
    Tempo.update()
    Tempo.update()
    assert _auto_registry.pinned_for_testing() is empty
    lines = [line for line in capsys.readouterr().err.splitlines() if line]
    assert len(lines) == 1
    prefix = _MESSAGES["prePlanFailed"]["message"].split("{reason}")[0].replace("{name}", "Empty")
    assert lines[0].startswith(prefix)


@pytest.fixture(autouse=True)
def helpers_idle(monkeypatch):
    """the helper threads answer idle, as a robot's do between builds: these
    tests' loops come back to back, faster than a helper drains the cleanup
    each run hands it. test_no_step_ahead_while_a_helper_has_work pins the
    other answer."""
    from tempo import _background
    monkeypatch.setattr(_background, "idle", lambda: True)


def _compiled_ahead(setlist, direct):
    """whether ``setlist``'s start root exists with its first run compiled,
    read without making one."""
    root = setlist._direct_root if direct else setlist._scheduled_root
    return root is not None and root._current is not None


def test_a_disabled_loop_takes_one_step_ahead_of_a_pick(without_subsystem):
    left = Setlist.named("Left").drive(_two_legs(2))
    middle = Setlist.named("Middle").drive(_two_legs(5))
    right = _two_legs(8, "Right")
    TempoAutos.pre_plan(lambda: left)
    Tempo.update()
    assert left._is_frozen()
    assert not middle._is_frozen() and not right.is_frozen(), (
        "the loop that first warms a pick takes no step ahead")
    Tempo.update()
    assert middle._is_frozen() and not _compiled_ahead(middle, True), "a freeze alone"
    assert not right.is_frozen()
    Tempo.update()
    assert _compiled_ahead(middle, True), "its build on the next loop"
    assert not right.is_frozen()
    Tempo.update()
    assert right.is_frozen()
    Tempo.update()
    assert _compiled_ahead(right._direct_auto(), True)


def test_a_loop_that_warms_a_new_pick_takes_no_step_ahead(without_subsystem):
    left = Setlist.named("Left").drive(_two_legs(2))
    middle = Setlist.named("Middle").drive(_two_legs(5))
    right = Setlist.named("Right").drive(_two_legs(8))
    current = [left]
    TempoAutos.pre_plan(lambda: current[0])
    Tempo.update()
    current[0] = right
    Tempo.update()
    assert right._is_frozen()
    assert not middle._is_frozen()
    for _ in range(2):
        Tempo.update()
    assert middle._is_frozen()


def test_a_pick_picked_again_after_none_warms_as_new(without_subsystem):
    left = Setlist.named("Left").drive(_two_legs(2))
    middle = Setlist.named("Middle").drive(_two_legs(5))
    current = [left]
    TempoAutos.pre_plan(lambda: current[0])
    Tempo.update()
    current[0] = None
    Tempo.update()
    current[0] = left
    Tempo.update()
    assert not middle._is_frozen(), "a pick warmed again after a change warms as new"
    Tempo.update()
    assert middle._is_frozen()


def test_no_step_ahead_while_a_helper_has_work(without_subsystem, monkeypatch):
    from tempo import _background
    left = Setlist.named("Left").drive(_two_legs(2))
    middle = Setlist.named("Middle").drive(_two_legs(5))
    idle = [False]
    monkeypatch.setattr(_background, "idle", lambda: idle[0])
    TempoAutos.pre_plan(lambda: left)
    for _ in range(4):
        Tempo.update()
    assert not middle._is_frozen(), "no step's Python beside another's"
    idle[0] = True
    Tempo.update()
    assert middle._is_frozen()


def test_a_config_that_does_not_warm_while_disabled_takes_no_step_ahead(without_subsystem,
                                                                       monkeypatch):
    import dataclasses
    config = dataclasses.replace(Tempo.config(), warm_while_disabled=False)
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: config))
    left = Setlist.named("Left").drive(_two_legs(2))
    middle = Setlist.named("Middle").drive(_two_legs(5))
    right = _two_legs(8, "Right")
    TempoAutos.pre_plan(lambda: left)
    for _ in range(6):
        Tempo.update()
    assert left._is_frozen(), "a pre_plan supplier warms its pick whatever the setting"
    assert not middle._is_frozen() and not right.is_frozen()


def test_a_setlist_frozen_ahead_of_its_pick_stays_authorable(without_subsystem):
    left = Setlist.named("Left").drive(_two_legs(2))
    middle = Setlist.named("Middle").drive(_two_legs(5))
    current = [left]
    TempoAutos.pre_plan(lambda: current[0])
    for _ in range(3):
        Tempo.update()
    assert middle._is_frozen() and _compiled_ahead(middle, True)
    middle.drive(_two_legs(11))
    assert not middle._is_frozen(), "the step's freeze is dropped"
    assert middle._direct_root is None and middle._scheduled_root is None
    current[0] = middle
    for _ in range(2):
        Tempo.update()
    twin = Setlist.named("Twin").drive(_two_legs(5)).drive(_two_legs(11))
    assert middle._fingerprint() == twin._fingerprint(), "its pick runs the new legs"


def test_a_composer_frozen_ahead_of_its_pick_stays_authorable(without_subsystem):
    left = Setlist.named("Left").drive(_two_legs(2))
    right = _two_legs(8, "Right")
    TempoAutos.pre_plan(lambda: left)
    for _ in range(3):
        Tempo.update()
    assert right.is_frozen()
    right.to(_Point(3.0, 11.0))
    assert not right.is_frozen()
    assert _compiled_ahead(right._direct_auto(), True) is False
    twin = _two_legs(8, "Twin").to(_Point(3.0, 11.0))
    assert right._direct_auto()._fingerprint() == twin._direct_auto()._fingerprint(), (
        "its pick runs the new legs")


def test_a_route_frozen_with_a_setlist_ahead_of_its_pick_stays_authorable(without_subsystem):
    left = Setlist.named("Left").drive(_two_legs(2))
    inner = _two_legs(5)
    both = Setlist.named("Both").drive(inner).drive(_two_legs(8))
    TempoAutos.pre_plan(lambda: left)
    for _ in range(2):
        Tempo.update()
    assert both._is_frozen() and inner.is_frozen()
    inner.to(_Point(3.0, 11.0))
    assert not both._is_frozen(), "the Setlist frozen around it is dropped with it"
    twin = Setlist.named("Twin").drive(_two_legs(5).to(_Point(3.0, 11.0))).drive(_two_legs(8))
    assert both._fingerprint() == twin._fingerprint()


def test_a_route_frozen_ahead_warns_of_its_limits_on_robot_codes_first_use(without_subsystem,
                                                                          capsys):
    left = Setlist.named("Left").drive(_two_legs(2))
    fast = (Composer.named("Fast").start_at(_Pose(2, 8, 0)).origin_alliance(Alliance.BLUE)
            .reset_odometry(True).limits(100, 100, 100).to(_Point(6.0, 8.0)))
    TempoAutos.pre_plan(lambda: left)
    capsys.readouterr()
    for _ in range(3):
        Tempo.update()
    assert fast.is_frozen()
    assert "Speed.FULL" not in capsys.readouterr().err, "a step says nothing"
    fast._direct_auto()._fingerprint()
    err = capsys.readouterr().err
    assert err.count("asks for more than") == 1, err


def test_a_route_frozen_ahead_keeps_its_open_leg(without_subsystem):
    left = Setlist.named("Left").drive(_two_legs(2))
    right = _two_legs(8, "Right")
    TempoAutos.pre_plan(lambda: left)
    for _ in range(3):
        Tempo.update()
    assert right.is_frozen()
    right.rotation_lock(0.4)
    twin = _two_legs(8, "Twin").rotation_lock(0.4)
    assert right._direct_auto()._fingerprint() == twin._direct_auto()._fingerprint()


def test_a_hook_setlist_frozen_ahead_with_its_route_stays_authorable(without_subsystem):
    left = Setlist.named("Left").drive(_two_legs(2))
    hook = Setlist().wait(1.0)
    right = _two_legs(8, "Right").run_before(hook)
    TempoAutos.pre_plan(lambda: left)
    for _ in range(3):
        Tempo.update()
    assert right.is_frozen() and hook._is_frozen()
    hook.wait(2.0)
    assert not right.is_frozen(), "the route that runs it is dropped with it"
    right._direct_auto()._fingerprint()
    wrapper = right._freeze()["hooks"][0].command
    assert wrapper._definition is hook._definition, "the route runs the Setlist as it stands"
    assert hook._fingerprint() == Setlist().wait(1.0).wait(2.0)._fingerprint()


def test_using_a_setlist_a_step_froze_inside_another_leaves_the_other_authorable(
        without_subsystem):
    left = Setlist.named("Left").drive(_two_legs(2))
    child = Setlist().wait(1.0)
    parent = Setlist.named("Parent").drive(_two_legs(5)).then(child)
    TempoAutos.pre_plan(lambda: left)
    for _ in range(2):
        Tempo.update()
    assert parent._is_frozen() and child._is_frozen()
    child.command()
    parent.wait(2.0)
    with pytest.raises(RuntimeError, match="frozen"):
        child.wait(2.0)


def test_a_setlist_frozen_ahead_prints_its_notices_on_robot_codes_first_use(
        without_subsystem, capsys):
    from ._robotpy import UserCommand, UserSubsystem

    class Arm(UserSubsystem):
        pass

    class Named(UserCommand):
        def __init__(self, name, arm):
            super().__init__()
            self.setName(name)
            self.addRequirements(arm)

    arm = Arm()
    left = Setlist.named("Left").drive(_two_legs(2))
    notice = (Setlist.named("Notice").drive(_two_legs(5))
              .run_on_failure(Named("Recover", arm)).run_after(Named("Score", arm)))
    TempoAutos.pre_plan(lambda: left)
    capsys.readouterr()
    for _ in range(2):
        Tempo.update()
    assert notice._is_frozen()
    assert "the recovery" not in capsys.readouterr().err, "a step says nothing"
    notice._fingerprint()
    err = capsys.readouterr().err
    assert err.count("the recovery 'Recover'") == 1, err


def test_a_step_whose_freeze_fails_keeps_nothing_of_it(without_subsystem):
    from tempo import _ahead
    left = Setlist.named("Left").drive(_two_legs(2))
    empty = Setlist()
    route = _two_legs(5)
    parent = Setlist.named("Parent").drive(route).then(empty)
    TempoAutos.pre_plan(lambda: left)
    for _ in range(3):
        Tempo.update()
    assert not parent._is_frozen() and not route.is_frozen()
    assert not _ahead._children and not _ahead._parents and not _ahead._held
    route.rotation_lock(0.4)
    empty.wait(1.0)
    parent._fingerprint()


def test_an_auto_robot_code_used_stays_frozen_after_a_step_froze_it(without_subsystem):
    left = Setlist.named("Left").drive(_two_legs(2))
    middle = Setlist.named("Middle").drive(_two_legs(5))
    TempoAutos.pre_plan(lambda: left)
    for _ in range(2):
        Tempo.update()
    assert middle._is_frozen()
    middle._fingerprint()
    with pytest.raises(RuntimeError, match="frozen"):
        middle.drive(_two_legs(11))


def test_an_auto_registered_after_the_first_pre_planning_loop_freezes_as_it_is_picked(
        without_subsystem):
    left = Setlist.named("Left").drive(_two_legs(2))
    TempoAutos.pre_plan(lambda: left)
    Tempo.update()
    later = Setlist.named("Later").drive(_two_legs(8))
    for _ in range(4):
        Tempo.update()
    assert not later._is_frozen(), "robot code may still be writing it"
    later.wait(0.5)
    assert len(later._children) == 2


def test_an_auto_frozen_inside_another_is_built_ahead_of_its_own_pick(without_subsystem):
    right = _two_legs(8, "Right")
    both = Setlist.named("Both").drive(_two_legs(2)).drive(right)
    TempoAutos.pre_plan(lambda: both)
    Tempo.update()
    assert right.is_frozen(), "the pick's freeze froze the route it drives"
    assert right._one_route_auto is None
    Tempo.update()
    assert _compiled_ahead(right._direct_auto(), True), "frozen already: built in one step"


def test_a_route_registered_by_hand_is_built_ahead_of_its_pick(without_subsystem):
    left = Setlist.named("Left").drive(_two_legs(2))
    taxi = _two_legs(5)
    TempoAutos.register("Taxi", taxi)
    TempoAutos.pre_plan(lambda: left)
    for _ in range(3):
        Tempo.update()
    assert taxi.is_frozen()
    assert _compiled_ahead(taxi._direct_auto(), True)


def test_an_auto_tempo_did_not_build_never_holds_up_the_steps_ahead(without_subsystem):
    class Wrapped(Auto):
        """an auto robot code wrote around a command of its own."""

        def schedule(self):
            pass

    left = Setlist.named("Left").drive(_two_legs(2))
    TempoAutos.register("Wrapped", Wrapped())
    later = Setlist.named("Later").drive(_two_legs(8))
    TempoAutos.pre_plan(lambda: left)
    for _ in range(4):
        Tempo.update()
    assert later._is_frozen()


def test_a_freeze_ahead_defers_only_its_own_threads_builds(without_subsystem):
    import threading
    left = Setlist.named("Left").drive(_two_legs(2))
    TempoAutos.pre_plan(lambda: left)
    Tempo.update()
    other = Setlist.named("Other").drive(_two_legs(8))
    _auto_registry._deferring.on = True
    try:
        done = []
        thread = threading.Thread(target=lambda: done.append(other._freeze()))
        thread.start()
        thread.join(10)
    finally:
        _auto_registry._deferring.on = False
    assert done and _compiled_ahead(other, True), "another thread's freeze builds as always"


def test_nothing_freezes_ahead_while_the_pick_is_still_pre_planning(without_subsystem,
                                                                   monkeypatch):
    left = Setlist.named("Left").drive(_two_legs(2))
    middle = Setlist.named("Middle").drive(_two_legs(5))
    planned = [False]
    monkeypatch.setattr(_auto_registry._warmer, "pre_planned", lambda auto: planned[0])
    TempoAutos.pre_plan(lambda: left)
    for _ in range(4):
        Tempo.update()
    assert not middle._is_frozen(), "the pick's own plans come first"
    planned[0] = True
    Tempo.update()
    assert middle._is_frozen()


def test_only_the_loop_that_runs_the_pick_freezes_it(robot, harness):
    left = Setlist.named("Left").drive(_two_legs(2))
    later = Setlist.named("Later").drive(_two_legs(8))
    TempoAutos.pre_plan(lambda: left)
    for _ in range(3):
        Tempo.update()
    assert not left._is_frozen() and not later._is_frozen(), (
        "Tempo.update() runs no root the scheduler runs, so it freezes none")
    _scheduler_loop(harness)
    assert left._is_frozen() and not later._is_frozen()
    _scheduler_loop(harness)
    assert later._is_frozen()
    _scheduler_loop(harness)
    assert _compiled_ahead(later, False)


def test_an_auto_that_cannot_freeze_ahead_is_left_to_its_pick(without_subsystem, capsys,
                                                              monkeypatch):
    left = Setlist.named("Left").drive(_two_legs(2))
    empty = Setlist.named("Empty")
    current = [left]
    tried = []
    freeze = _auto_registry._warmer.freeze
    monkeypatch.setattr(_auto_registry._warmer, "freeze",
                        lambda auto: (tried.append(auto), freeze(auto)))
    TempoAutos.pre_plan(lambda: current[0])
    capsys.readouterr()
    for _ in range(6):
        Tempo.update()
    assert tried == [empty], "tried once, ahead of its pick"
    assert not empty._is_frozen()
    assert capsys.readouterr().err == "", "a freeze ahead of the pick reports nothing"
    current[0] = empty
    Tempo.update()
    Tempo.update()
    lines = [line for line in capsys.readouterr().err.splitlines() if line]
    assert len(lines) == 1
    prefix = _MESSAGES["prePlanFailed"]["message"].split("{reason}")[0].replace("{name}", "Empty")
    assert lines[0].startswith(prefix)


def test_a_custom_auto_is_listed_and_picked_and_warms_nothing(robot):
    class Wrapped(Auto):
        """an auto robot code wrote around a command of its own."""

        def schedule(self):
            pass

    custom = Wrapped()
    TempoAutos.register("Wrapped", custom)
    chooser = TempoAutos.chooser()
    setlists_only = TempoAutos.chooser(lambda only: only.setlists().composers())
    assert _auto_registry.options_for_testing(chooser) == ["Wrapped"]
    assert _auto_registry.options_for_testing(setlists_only) == []
    pick(chooser, "Wrapped")
    Tempo.update()
    assert _auto_registry.pinned_for_testing() is custom
    assert not _warm_selection._pinned



def test_pre_plan_compares_autos_named_alike(robot):
    first = _two_legs(2, "Taxi")
    _two_legs(8, "Taxi")
    with pytest.raises(RuntimeError, match="two different autos"):
        TempoAutos.pre_plan(lambda: None)
    assert TempoAutos.all() == [first]


def test_only_a_disabled_pre_planning_loop_compares_autos_named_alike(robot, harness, capsys):
    TempoAutos.pre_plan(lambda: None)
    first = _two_legs(2, "Taxi")
    _two_legs(8, "Taxi")
    robot.disabled = False
    for _ in range(3):
        Tempo.update()
        _scheduler_loop(harness)
    assert _auto_registry.pending_for_testing() == ["Taxi"], (
        "an enabled robot compares nothing")
    robot.disabled = True
    capsys.readouterr()
    Tempo.update()
    assert _auto_registry.pending_for_testing() == [], "the loop drops the second auto"
    _two_legs(5, "Taxi")
    Tempo.update()
    _scheduler_loop(harness)
    kept = _MESSAGES["duplicateNameKept"]["message"].replace("{name}", "Taxi")
    assert [line for line in capsys.readouterr().err.splitlines() if "Taxi" in line] == [kept], (
        "a loop prints a name's clash once and never raises it")
    assert TempoAutos.all() == [first]


def _left_with_a_new_command(y=2):
    import commands2
    return Setlist.named("Left").drive(_two_legs(y)).then(commands2.cmd.none())


@pytest.mark.parametrize("through_update", [False, True], ids=["scheduler", "Tempo.update"])
def test_an_auto_built_again_while_enabled_never_raises_on_a_later_disabled_loop(
        robot, harness, through_update, capsys):
    """the auto is built for the chooser as the robot starts and again, with a
    new command object, as autonomous starts; a route named for a teleop
    button is built again on every press. The first disabled loop between
    autonomous and teleop then compares them, and only that loop runs: the
    scheduler's on a robot whose drivetrain is a subsystem, ``Tempo.update()``
    on one without."""
    if through_update:
        Setlist.configure(_Drivetrain(), lambda: out_pose(harness.pose()), harness._reset,
                          harness._command)
        loop = Tempo.update
    else:
        def loop():
            _scheduler_loop(harness)

    first = _left_with_a_new_command()
    TempoAutos.pre_plan(lambda: first)
    for _ in range(5):
        loop()
    robot.disabled = False
    loop()
    again = _left_with_a_new_command()
    again._freeze()
    align = [_two_legs(y, "Align") for y in (3, 4, 5)]
    loop()
    assert _auto_registry.pending_for_testing() == ["Left", "Align", "Align"], (
        "an enabled loop compares nothing")
    robot.disabled = True
    capsys.readouterr()
    loop()
    assert _auto_registry.pending_for_testing() == [], "the disabled loop settled every clash"
    kept = _MESSAGES["duplicateNameKept"]["message"]
    clashes = [line for line in capsys.readouterr().err.splitlines()
               if "two different autos" in line]
    assert clashes == [kept.replace("{name}", "Align")], (
        "the loop prints a name once; the freeze had printed Left's while enabled")
    for _ in range(4):
        loop()
    assert _auto_registry.pinned_for_testing() is first
    assert TempoAutos.names() == ["Left", "Align"]
    assert TempoAutos.get("Left") is first and TempoAutos.get("Align") is align[0]


def test_a_read_after_the_first_enable_drops_an_auto_that_cannot_freeze(robot, harness, capsys):
    first = Setlist.named("Left").drive(_two_legs(2))
    robot.disabled = False
    Setlist.named("Left")
    robot.disabled = True
    capsys.readouterr()
    assert TempoAutos.get("Left") is first
    assert _auto_registry.pending_for_testing() == []
    kept = _MESSAGES["duplicateNameKept"]["message"].replace("{name}", "Left")
    assert [line for line in capsys.readouterr().err.splitlines()
            if "two different autos" in line] == [kept]
    assert TempoAutos.names() == ["Left"]


def test_a_read_between_autonomous_and_teleop_never_raises(robot, harness, capsys):
    """a robot with its own chooser reads the registry in ``disabledInit``:
    no pre-planning loop runs between the auto built again while enabled and
    the read."""
    first = _left_with_a_new_command()
    _left_with_a_new_command(5)
    with pytest.raises(RuntimeError) as raised:
        TempoAutos.names()
    assert str(raised.value) == _MESSAGES["duplicateName"]["message"].replace("{name}", "Left"), (
        "before the first enable a read refuses the clash")
    robot.disabled = False
    _left_with_a_new_command(8)
    robot.disabled = True
    capsys.readouterr()
    assert TempoAutos.get("Left") is first
    _left_with_a_new_command(11)
    assert TempoAutos.names() == ["Left"]
    assert TempoAutos.all() == [first]
    TempoAutos.pre_plan(lambda: first)
    assert _auto_registry.pending_for_testing() == []
    kept = _MESSAGES["duplicateNameKept"]["message"].replace("{name}", "Left")
    assert [line for line in capsys.readouterr().err.splitlines() if "Left" in line] == [kept]


def test_an_auto_that_ran_counts_the_robot_as_enabled_once(robot, harness):
    """a robot with its own chooser, no ``pre_plan`` and no ``Tempo.update()``
    runs no pre-planning loop: the auto's start alone says the robot was
    enabled. The driver station stand-in answers disabled throughout."""
    first = Setlist.named("Left").drive(_two_legs(2))
    made = first.command()
    harness.scheduler.schedule(made)
    harness.scheduler.cancel(made)
    _left_with_a_new_command(8)
    assert TempoAutos.names() == ["Left"]
    assert TempoAutos.get("Left") is first
    assert _auto_registry.pending_for_testing() == []


def test_a_loop_drops_an_auto_under_a_held_name_that_cannot_freeze(robot, harness):
    first = Setlist.named("Left").drive(_two_legs(2))
    TempoAutos.pre_plan(lambda: first)
    Setlist.named("Left")
    Tempo.update()
    _scheduler_loop(harness)
    assert _auto_registry.pending_for_testing() == []
    assert TempoAutos.get("Left") is first


def test_a_failed_pick_is_tried_again_about_once_a_second(robot, capsys):
    left = Setlist.named("Left").drive(_two_legs(2))
    tries = []

    def pre_plan(from_update):
        tries.append(from_update)
        if len(tries) < 3:
            raise RuntimeError("not yet")

    left._pre_plan = pre_plan
    now = [0.0]
    _auto_registry.set_clock_for_testing(lambda: now[0])
    TempoAutos.pre_plan(lambda: left)
    capsys.readouterr()
    for at, expected in ((0.0, 1), (0.0, 1), (0.5, 1), (1.1, 2), (1.5, 2), (2.2, 3), (2.3, 4)):
        now[0] = at
        Tempo.update()
        assert len(tries) == expected, at
    lines = [line for line in capsys.readouterr().err.splitlines() if line]
    assert lines == [_MESSAGES["prePlanFailed"]["message"].replace("{name}", "Left")
                     .replace("{reason}", "not yet")]


def test_a_composer_pick_builds_its_one_route_auto_once(robot, monkeypatch, harness):
    built = []
    made = Setlist._unregistered.__func__

    def counting(cls, name):
        built.append(name)
        return made(cls, name)

    monkeypatch.setattr(Setlist, "_unregistered", classmethod(counting))
    taxi = _two_legs(2, "Taxi")
    TempoAutos.pre_plan(lambda: taxi)
    for _ in range(10):
        Tempo.update()
        _scheduler_loop(harness)
    assert built == ["Taxi"]
    root = taxi._direct_auto()._root_for_testing(False)
    assert _warm_selection.pinned_for_testing(root)


class _Selectable:
    """the shape of 2027 RobotPy's ``tunables.Selectable``."""

    def __init__(self):
        self.values = {}
        self.default = ""
        self.selected = ""
        self.listener = None

    def add(self, name, value):
        self.values[name] = value

    def add_default(self, name, value):
        self.add(name, value)
        self.default = name

    def get_selected(self):
        return self.values.get(self.selected or self.default)

    def on_change(self, listener):
        self.listener = listener

    def pick(self, name):
        self.selected = name
        self.listener(self.values[name])


def test_a_robot_without_sendable_chooser_gets_a_tunables_selectable(robot, monkeypatch):
    import sys
    import types

    from tempo import _wpi_compat

    tunables = types.ModuleType("tunables")
    tunables.Selectable = _Selectable
    monkeypatch.setitem(sys.modules, "tunables", tunables)
    monkeypatch.setattr(_wpi_compat, "_wpilib", lambda: types.SimpleNamespace())
    left = Setlist.named("Left").drive(_two_legs(2))
    right = Setlist.named("Right").drive(_two_legs(8))
    chooser = TempoAutos.chooser(left)
    assert isinstance(chooser, _Selectable)
    assert chooser.values == {"Left": left, "Right": right}
    assert chooser.get_selected() is left
    other = TempoAutos.chooser()
    other.pick("Right")
    assert TempoAutos.selected() is right
    chooser.pick("Left")
    assert TempoAutos.selected() is left


def _in_background(monkeypatch):
    """plan on the helpers, as a robot does, so registered autos build ahead."""
    import dataclasses
    config = dataclasses.replace(Tempo._active_config, background_planning=True)
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: config))
    monkeypatch.setattr(Tempo, "_active_config", config)


def _update_until(condition, loops=600):
    for _ in range(loops):
        if condition():
            return
        Tempo.update()
        time.sleep(0.003)
    raise AssertionError("the condition never held")


def _prebuilt_for(setlist, alliance):
    """whether every route of ``setlist``'s start root holds a runtime built
    ahead with no plans, resolved for ``alliance``."""
    root = setlist._direct_root
    if root is None or root._current is None or not root._routes:
        return False
    for route in root._routes:
        build = route._build
        if build is not None:
            # read without taking it in, so only Tempo's own loops do that
            if not build.landed() or build.asks_for_plans() or build.failed():
                return False
            ready = build._task.result().auto
        else:
            ready = route._ready_auto
            if route._warm_planned:
                return False
        if ready is None or ready._closed or ready.runtime_alliance is not alliance:
            return False
    return True


def _count_builds(monkeypatch):
    from tempo import _native as native_module
    real_new = native_module._lib.tempo_auto_new_v2
    builds = []

    def counting(*args):
        builds.append(1)
        return real_new(*args)
    monkeypatch.setattr(native_module._lib, "tempo_auto_new_v2", counting)
    return builds


def _count_prebuilds_per_loop(monkeypatch):
    """the most route builds with no plans one Tempo.update() handed over."""
    from tempo.wpi.tempo_command import TempoCommand
    real = TempoCommand._prebuild
    per_loop = [0]
    most = [0]

    def counting(self, *args, **kwargs):
        had = self._build
        real(self, *args, **kwargs)
        if self._build is not None and self._build is not had:
            per_loop[0] += 1
            most[0] = max(most[0], per_loop[0])
    monkeypatch.setattr(TempoCommand, "_prebuild", counting)
    real_update = Tempo.update

    def update():
        per_loop[0] = 0
        real_update()
    monkeypatch.setattr(Tempo, "update", update)
    return most


def test_a_deselected_auto_is_built_again_ahead_of_its_next_pick(without_subsystem,
                                                                  monkeypatch):
    """an auto deselected until its warm-up drops holds runtimes built again
    with no plans, one route build per loop, so picking it again asks only for
    plans."""
    from tempo import _background
    _in_background(monkeypatch)
    monkeypatch.setattr(Tempo, "_alliance_source", lambda: Alliance.BLUE)
    monkeypatch.setattr(_warm_selection, "STALE_EPOCHS", 3)
    both = Setlist.named("Both").drive(_two_legs(2)).drive(_two_legs(5))
    other = Setlist.named("Other").drive(_two_legs(8))
    current = [both]
    TempoAutos.pre_plan(lambda: current[0])
    Tempo.update()
    _update_until(lambda: both._direct_root.warm_progress().ready)
    warmed = [route._ready_auto for route in both._direct_root._routes]
    current[0] = other
    _update_until(lambda: all(route._ready_auto not in warmed
                              for route in both._direct_root._routes))
    # every helper idle on every loop: only the one-per-loop rule spaces the
    # builds out
    monkeypatch.setattr(_background, "idle", lambda: True)
    most = _count_prebuilds_per_loop(monkeypatch)
    _update_until(lambda: _prebuilt_for(both, Alliance.BLUE))
    assert most[0] == 1, "two routes' builds were handed over on one loop"
    builds = _count_builds(monkeypatch)
    current[0] = both
    _update_until(lambda: both._direct_root.warm_progress().ready)
    assert not builds, "the pick built its routes again instead of planning them"


def test_a_step_ahead_of_a_pick_hands_over_one_route_build_per_loop(without_subsystem,
                                                                     monkeypatch):
    """an auto of two routes that is never the pick is built ahead one route
    per loop, each loop finding the helpers idle."""
    from tempo import _background
    _in_background(monkeypatch)
    monkeypatch.setattr(Tempo, "_alliance_source", lambda: Alliance.BLUE)
    both = Setlist.named("Both").drive(_two_legs(2)).drive(_two_legs(5))
    other = Setlist.named("Other").drive(_two_legs(8))
    TempoAutos.pre_plan(lambda: other)
    Tempo.update()
    _update_until(lambda: other._direct_root.warm_progress().ready)
    monkeypatch.setattr(_background, "idle", lambda: True)
    most = _count_prebuilds_per_loop(monkeypatch)
    _update_until(lambda: _prebuilt_for(both, Alliance.BLUE))
    assert most[0] == 1, "two routes' builds were handed over on one loop"


def test_an_auto_still_waiting_its_step_when_deselected_builds_one_route_per_loop(
        without_subsystem, monkeypatch):
    """an auto picked and warmed before a loop took it off the steps ahead is
    still on them once it is deselected and its warm-up drops: that step hands
    over one of its routes, and the pass that builds routes again the other."""
    from tempo import _auto_registry, _background
    _in_background(monkeypatch)
    monkeypatch.setattr(Tempo, "_alliance_source", lambda: Alliance.BLUE)
    monkeypatch.setattr(_warm_selection, "STALE_EPOCHS", 3)
    both = Setlist.named("Both").drive(_two_legs(2)).drive(_two_legs(5))
    other = Setlist.named("Other").drive(_two_legs(8))
    current = [both]
    TempoAutos.pre_plan(lambda: current[0])
    Tempo.update()
    _update_until(lambda: both._direct_root.warm_progress().ready)
    warmed = [route._ready_auto for route in both._direct_root._routes]
    current[0] = other
    _update_until(lambda: all(route._ready_auto not in warmed
                              for route in both._direct_root._routes))
    for route in both._direct_root._routes:
        if route._build is not None:
            route._land(route._build.settle())
        assert route._ready_auto is None or not route._warm_planned
        if route._ready_auto is not None:
            route._ready_auto.close()
            route._ready_auto = None
    monkeypatch.setattr(_auto_registry, "_ahead", [both])
    monkeypatch.setattr(_background, "idle", lambda: True)
    most = _count_prebuilds_per_loop(monkeypatch)
    _update_until(lambda: _prebuilt_for(both, Alliance.BLUE))
    assert most[0] == 1, "two routes' builds were handed over on one loop"


def test_an_alliance_change_builds_an_unpicked_auto_again_for_the_new_alliance(
        without_subsystem, monkeypatch):
    _in_background(monkeypatch)
    live = [Alliance.BLUE]
    monkeypatch.setattr(Tempo, "_alliance_source", lambda: live[0])
    picked = Setlist.named("Picked").drive(_two_legs(2))
    both = Setlist.named("Both").drive(_two_legs(5)).drive(_two_legs(8))
    TempoAutos.pre_plan(lambda: picked)
    Tempo.update()
    _update_until(lambda: _prebuilt_for(both, Alliance.BLUE))
    live[0] = Alliance.RED
    _update_until(lambda: _prebuilt_for(both, Alliance.RED))
    builds = _count_builds(monkeypatch)
    for _ in range(10):
        Tempo.update()
        time.sleep(0.003)
    assert not builds, "a runtime of the live alliance was built again"


def test_the_look_for_routes_to_build_again_reuses_the_loops_alliance_read(
        without_subsystem, monkeypatch):
    """a pick whose warmed route checks its runtime against the alliance source
    on each loop leaves the look for routes to build again nothing to read;
    an alliance change still builds the unpicked auto again."""
    from tempo import _auto_registry
    _in_background(monkeypatch)
    live = [Alliance.BLUE]
    looking = [False]
    reads_while_looking = []

    def source():
        if looking[0]:
            reads_while_looking.append(live[0])
        return live[0]

    monkeypatch.setattr(Tempo, "_alliance_source", source)
    real = _auto_registry._refresh_one_ahead

    def watched(*args):
        looking[0] = True
        try:
            real(*args)
        finally:
            looking[0] = False
    monkeypatch.setattr(_auto_registry, "_refresh_one_ahead", watched)
    picked = Setlist.named("Picked").drive(_two_legs(2))
    both = Setlist.named("Both").drive(_two_legs(5))
    TempoAutos.pre_plan(lambda: picked)
    Tempo.update()
    _update_until(lambda: _prebuilt_for(both, Alliance.BLUE)
                  and picked._direct_root.warm_progress().ready)
    live[0] = Alliance.RED
    _update_until(lambda: _prebuilt_for(both, Alliance.RED))
    # a build handed over reads the alliance for itself; a loop with nothing
    # to build reads nothing
    reads_while_looking.clear()
    for _ in range(10):
        Tempo.update()
    assert reads_while_looking == []


def test_no_route_is_built_again_while_a_helper_has_work(without_subsystem, monkeypatch):
    from tempo import _background
    _in_background(monkeypatch)
    live = [Alliance.BLUE]
    monkeypatch.setattr(Tempo, "_alliance_source", lambda: live[0])
    picked = Setlist.named("Picked").drive(_two_legs(2))
    both = Setlist.named("Both").drive(_two_legs(5))
    TempoAutos.pre_plan(lambda: picked)
    Tempo.update()
    _update_until(lambda: _prebuilt_for(both, Alliance.BLUE))
    idle = [False]
    monkeypatch.setattr(_background, "idle", lambda: idle[0])
    live[0] = Alliance.RED
    for _ in range(10):
        Tempo.update()
        time.sleep(0.003)
    assert _prebuilt_for(both, Alliance.BLUE), "a build beside the helpers' work"
    idle[0] = True
    _update_until(lambda: _prebuilt_for(both, Alliance.RED))


def test_no_route_is_built_again_on_a_loop_whose_pick_handed_work_over(without_subsystem,
                                                                        monkeypatch):
    """a pick's warm-up that hands the helpers work, a spare or a plan request,
    leaves its loop no room for a build, even where that work has finished."""
    from tempo import _background
    _in_background(monkeypatch)
    live = [Alliance.BLUE]
    monkeypatch.setattr(Tempo, "_alliance_source", lambda: live[0])
    picked = Setlist.named("Picked").drive(_two_legs(2))
    both = Setlist.named("Both").drive(_two_legs(5))
    TempoAutos.pre_plan(lambda: picked)
    Tempo.update()
    _update_until(lambda: _prebuilt_for(both, Alliance.BLUE))
    monkeypatch.setattr(_background, "idle", lambda: True)
    real = Setlist._pre_plan
    handing = [True]

    def pre_plan(self, from_update):
        warmed = real(self, from_update)
        if handing[0]:
            _background.submit(lambda: None).join()
        return warmed
    monkeypatch.setattr(Setlist, "_pre_plan", pre_plan)
    live[0] = Alliance.RED
    for _ in range(10):
        Tempo.update()
        time.sleep(0.003)
    assert _prebuilt_for(both, Alliance.BLUE), "a build on a loop that handed work over"
    handing[0] = False
    _update_until(lambda: _prebuilt_for(both, Alliance.RED))


@pytest.fixture
def readies_anywhere(monkeypatch):
    """robot init readies a pick ahead off robot hardware too."""
    monkeypatch.setattr(_auto_registry, "_ready_anywhere", True)


def test_robot_init_readies_the_pick_before_the_first_loop(without_subsystem, readies_anywhere):
    from tempo import _ahead
    left = Setlist.named("Left").drive(_two_legs(2))
    TempoAutos.pre_plan(lambda: left)
    assert left._is_frozen() and _compiled_ahead(left, True), (
        "the pick is frozen and compiled as the source is set")
    assert _ahead.is_ahead(left), "a step's freeze until robot code uses it"
    root = left._direct_root
    Tempo.update()
    assert not _ahead.is_ahead(left), "the first loop's pick makes it robot code's"
    assert left._direct_root is root, "the first loop warms the root robot init compiled"


def test_a_pick_readied_in_robot_init_stays_authorable(without_subsystem, readies_anywhere):
    left = Setlist.named("Left").drive(_two_legs(2))
    TempoAutos.pre_plan(lambda: left)
    assert left._is_frozen()
    left.drive(_two_legs(11))
    assert not left._is_frozen() and left._direct_root is None, "the readied freeze is dropped"
    Tempo.update()
    twin = Setlist.named("Twin").drive(_two_legs(2)).drive(_two_legs(11))
    assert left._fingerprint() == twin._fingerprint(), "its pick runs the new legs"


def test_a_pick_is_readied_once_the_drivetrain_is_bound(robot, harness, readies_anywhere,
                                                        monkeypatch):
    monkeypatch.setattr(Setlist, "_bindings", None)
    left = Setlist.named("Left").drive(_two_legs(2))
    TempoAutos.pre_plan(lambda: left)
    assert not left._is_frozen(), "nothing to bind its routes to yet"
    Setlist.configure(_Drivetrain(), lambda: out_pose(harness.pose()), harness._reset,
                      harness._command)
    assert left._is_frozen() and _compiled_ahead(left, True)


def test_no_pick_is_readied_ahead_off_robot_hardware(without_subsystem):
    left = Setlist.named("Left").drive(_two_legs(2))
    TempoAutos.pre_plan(lambda: left)
    assert not left._is_frozen(), "a desktop test freezes on its first loop, as before"
