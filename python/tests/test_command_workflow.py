"""timed, gated and state-based actions on routes and Setlists, run from a
plain robot loop with no command scheduler: hooks after one waypoint run in
written order, a wait gives up on its timeout, a run_while starts and ends its
command with its state, finally_do runs however a Setlist ends, a Setlist runs
as a hook when it does not drive, and an unnamed Setlist stays off the
chooser. The decisions are ``tests/fixtures/api/commandWorkflow.json``, which
every binding reads. Mirrors the Java ``CommandWorkflowTest``."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

pytest.importorskip("commands2")

import commands2  # type: ignore[import]  # noqa: E402

from tempo import Alliance, Composer, Condition, Setlist, Tempo, TempoAutos  # noqa: E402
from tempo.tempo_facade import _Drivetrain  # noqa: E402
from tempo._geometry import _Point, _Pose, out_pose  # noqa: E402

from ._setlist_harness import harness  # noqa: F401,E402  (fixture)
from ._robotpy import UserCommand, UserSubsystem, call, cmd, name_of  # noqa: E402

_TABLE = json.loads((Path(__file__).parents[2] / "tests" / "fixtures" / "api"
                     / "commandWorkflow.json").read_text())
_ACCEPTANCE = json.loads((Path(__file__).parents[2] / "tests" / "fixtures" / "api"
                          / "runnableAcceptance.json").read_text())
_MAX_LOOPS = 2000


class _Script:
    """what ran, and on which robot loop."""

    def __init__(self) -> None:
        self.log: list = []
        self.loop = 0

    def note(self, name: str):
        return lambda: self.log.append((name, self.loop))

    def names(self) -> list:
        return [name for name, _ in self.log]

    def loop_of(self, name: str) -> int:
        return next(loop for entry, loop in self.log if entry == name)


@pytest.fixture
def robot(harness, monkeypatch):
    """the harness bound with no drivetrain subsystem, as a robot with no
    command scheduler binds it."""
    Setlist.configure(_Drivetrain(), lambda: out_pose(harness.pose()), harness._reset,
                      harness._command)
    harness.place(_Pose(2.0, 2.0, 0.0))
    yield harness
    Tempo.stop()


def _run(harness, auto, script: _Script, every_loop=None) -> None:
    auto.start()
    while not auto.is_finished() and script.loop < _MAX_LOOPS:
        if every_loop is not None:
            every_loop()
        Tempo.update()
        harness.advance()
        script.loop += 1
    assert auto.is_finished(), "the auto did not finish"


def _route() -> Composer:
    return Composer.start_at(_Pose(2.0, 2.0, 0.0)).reset_odometry(True)


def test_hooks_after_one_waypoint_run_in_written_order_with_a_check_between(robot):
    script = _Script()
    ready_at = []

    def ready() -> bool:
        if not script.log or script.loop < script.loop_of("shoot") + 10:
            return False
        if not ready_at:
            ready_at.append(script.loop)
        return True

    route = (_route().to(_Point(4.0, 2.0))
             .run_after(script.note("shoot"))
             .wait_until(ready)
             .run_after(script.note("idle")))
    _run(robot, route, script)
    assert script.names() == ["shoot", "idle"]
    assert ready_at and script.loop_of("idle") >= ready_at[0]


def test_a_check_written_with_wait_until_holds_before_the_next_hook(robot):
    script = _Script()
    at_goal = [False]
    route = (_route().to(_Point(4.0, 2.0))
             .run_after(script.note("spinUp"))
             .run_after(wait_until=lambda: at_goal[0])
             .run_after(script.note("feed")))

    def open_after_twenty():
        if script.log and script.loop == script.loop_of("spinUp") + 20:
            at_goal[0] = True

    _run(robot, route, script, open_after_twenty)
    assert script.names() == ["spinUp", "feed"]
    assert script.loop_of("feed") >= script.loop_of("spinUp") + 20


def test_a_wait_that_times_out_lets_the_route_go_on(robot):
    script = _Script()
    route = (_route().to(_Point(4.0, 2.0))
             .run_after(script.note("arrived"))
             .wait_until(lambda: False, 0.5)
             .run_after(script.note("after"))
             .to(_Point(4.0, 3.0)))
    _run(robot, route, script)
    assert script.names() == ["arrived", "after"]
    waited = script.loop_of("after") - script.loop_of("arrived")
    assert 25 <= waited <= 28, waited
    assert abs(robot.pose().y - 3.0) < 0.1


def test_a_setlist_wait_until_times_out_and_the_next_step_runs(robot):
    script = _Script()
    auto = (Setlist.named("timeout").then(script.note("start"))
            .wait_until(lambda: False, 0.3).then(script.note("next")))
    _run(robot, auto, script)
    assert script.names() == ["start", "next"]
    waited = script.loop_of("next") - script.loop_of("start")
    assert 15 <= waited <= 18, waited


def test_a_wait_timeout_must_be_positive():
    with pytest.raises(ValueError) as refused:
        Setlist.named("bad").wait_until(lambda: True, -1.0)
    assert str(refused.value) == _TABLE["messages"]["waitTimeout"].format(value="-1.0")


@pytest.mark.parametrize("hook", sorted(_TABLE["pythonOnly"]["fixes"]))
def test_an_action_that_returns_a_bool_says_it_ran_once(robot, capsys, hook):
    """the one Python exception: an unannotated callable is an action, and one
    that returns a bool names the check form of its hook."""
    script = _Script()
    if hook == "then":
        auto = Setlist.named("bool then").then(lambda: False)
    else:
        auto = getattr(_route().to(_Point(3.0, 2.0)), hook)(lambda: False)
    _run(robot, auto, script)
    expected = _TABLE["messages"]["boolAction"].format(
        hook=hook, value="False", fix=_TABLE["pythonOnly"]["fixes"][hook])
    assert capsys.readouterr().err.count(expected) == 1


@pytest.mark.parametrize("case", _TABLE["orderedHooks"]["cases"], ids=lambda c: c["name"])
def test_the_shared_ordered_hook_cases_run_in_written_order(robot, case):
    script = _Script()
    ready_at = []

    def ready() -> bool:
        is_ready = bool(script.log) and script.loop >= script.log[0][1] + 10
        if is_ready and not ready_at:
            ready_at.append(script.loop)
        return is_ready

    route = _route().to(_Point(4.0, 2.0))
    for hook in case["hooks"]:
        if hook.startswith("check:"):
            route.wait_until(ready)
        else:
            route.run_after(script.note(hook))
    _run(robot, route, script)
    assert script.names() == case["order"]
    if case["idleAfterReady"]:
        assert script.loop_of(case["order"][-1]) >= ready_at[0]


@pytest.mark.parametrize("case", _TABLE["runWhile"]["cases"], ids=lambda c: c["name"])
def test_run_while_starts_and_ends_its_command_with_its_state(robot, case):
    script = _Script()
    holds = case["holds"]
    events: list = []
    drive_start = [None]

    def state() -> bool:
        if drive_start[0] is None:
            drive_start[0] = script.loop
        index = script.loop - drive_start[0]
        return index < len(holds) and holds[index]

    def at() -> int:
        return script.loop - drive_start[0]

    route = (_route().to(_Point(12.0, 2.0))
             .run_while(Condition.when(state), lambda: events.append([at(), "start"]),
                        # an end on or after the table's last loop is the route's own end.
                        lambda: events.append([min(at(), len(holds)), "end"]))
             .end_when(lambda: drive_start[0] is not None
                       and script.loop - drive_start[0] >= len(holds)))
    _run(robot, route, script)
    assert events == case["events"]


def test_a_run_while_command_ends_with_its_route_and_starts_again(robot):
    script = _Script()
    near = [False]
    counts = {"start": 0, "end": 0}

    def count(kind):
        def counted():
            counts[kind] += 1
        return counted

    route = (_route().to(_Point(6.0, 2.0))
             .run_while(Condition.when(lambda: near[0]), count("start"), count("end"))
             .to(_Point(6.0, 4.0)))

    def toggle():
        near[0] = (script.loop // 10) % 2 == 1

    _run(robot, route, script, toggle)
    assert counts["start"] >= 2
    assert counts["start"] == counts["end"]


@pytest.mark.parametrize("entry", _TABLE["refusals"]["runWhile"], ids=lambda e: e["kind"])
def test_a_run_while_refuses_a_moment_condition(harness, entry):
    moments = {"progress": Condition.progress(0.5), "passed": Condition.passed("x"),
               "entered": Condition.entered("x"), "always": Condition.always()}
    route = Composer.start_at(_Pose(2.0, 2.0, 0.0)).to(_Point(4.0, 2.0))
    with pytest.raises(ValueError) as refused:
        route.run_while(moments[entry["kind"]], lambda: None)
    assert str(refused.value) == _TABLE["messages"]["runWhileState"].format(
        kind=entry["words"])


def test_near_is_mirrored_with_the_route_on_red(robot, monkeypatch):
    monkeypatch.setattr(Tempo, "_alliance_source", lambda: Alliance.RED)
    robot.place(_Pose(18.0, 18.0, 3.141592653589793))
    script = _Script()
    route = (_route().origin_alliance(Alliance.BLUE).to(_Point(8.0, 2.0))
             .run(Condition.near((8.0, 2.0), 1.0), script.note("near"))
             .run_while(Condition.near((8.0, 2.0), 1.0), script.note("whileNear")))
    _run(robot, route, script)
    assert abs(robot.pose().x - 12.0) < 0.1, "the route ran mirrored"
    assert "near" in script.names()
    assert "whileNear" in script.names()


def test_a_cancelled_started_auto_logs_its_state_cancelled(robot):
    from tempo import TempoAuto
    from tempo.logging import TempoLogging, TempoState
    states = []
    TempoLogging.state(states.append).apply()
    auto = Setlist.named("cancelled").drive(_route().to(_Point(12.0, 2.0)))
    auto.start()
    for _ in range(20):
        Tempo.update()
        robot.advance()
    assert states[-1].phase is TempoAuto.Phase.DRIVING
    auto.cancel()
    assert states[-1] == TempoState("cancelled", 0, 0, TempoAuto.Phase.CANCELLED)


@pytest.mark.parametrize("ending", ["end_when", "give_up_after"])
def test_a_run_ended_early_by_its_setlist_logs_its_state_done(robot, ending):
    from tempo import TempoAuto
    from tempo.logging import TempoLogging
    states = []
    TempoLogging.state(states.append).apply()
    script = _Script()
    auto = Setlist.named("early").drive(_route().to(_Point(12.0, 2.0)))
    if ending == "end_when":
        auto.end_when(lambda: script.loop >= 20)
    else:
        auto.give_up_after(0.4)
    auto.then(script.note("next"))
    _run(robot, auto, script)
    assert "next" in script.names() or ending == "give_up_after"
    phases = [state.phase for state in states]
    assert TempoAuto.Phase.CANCELLED not in phases, phases
    assert phases[-1] is TempoAuto.Phase.DONE, phases


def test_a_failed_connecting_drive_fails_its_run_without_the_scheduler(robot):
    """with no command scheduler, a run whose connecting drive fails starts
    its run_on_failure, does not drive its route, skips its run_after, and
    the Setlist goes on to its next step."""
    from tempo import Region
    script = _Script()
    # the second route's own avoid region covers its start, so the drive
    # there has no route
    second = (Composer.start_at(_Pose(8.0, 2.0, 0.0))
              .avoid(Region.rectangle(7.5, 1.5, 8.5, 2.5)).to(_Point(10.0, 2.0)))
    auto = (Setlist.named("failed join").drive(_route().to(_Point(4.0, 2.0)))
            .drive(second).run_on_failure(script.note("recover")).run_after(script.note("after"))
            .then(script.note("next")))
    _run(robot, auto, script)
    assert script.names() == ["recover", "next"]
    assert robot.pose().x < 5.0, f"the route drove: {robot.pose()}"


@pytest.mark.parametrize("ending", ["end_when", "give_up_after"])
def test_a_run_ended_early_on_its_connecting_drive_logs_its_state_done(robot, ending):
    from tempo import TempoAuto
    from tempo.logging import TempoLogging
    states = []
    TempoLogging.state(states.append).apply()
    script = _Script()
    second = Composer.start_at(_Pose(4.0, 6.0, 0.0)).to(_Point(6.0, 6.0))
    auto = Setlist.named("early").drive(_route().to(_Point(4.0, 2.0))).drive(second)
    if ending == "end_when":
        # only the connecting drive from (4, 2) to (4, 6) crosses y = 3.
        auto.end_when(lambda: robot.pose().y > 3.0)
    else:
        auto.give_up_after(0.3)
    _run(robot, auto, script)
    assert robot.pose().y < 5.5, "the run ended on its connecting drive"
    phases = [state.phase for state in states]
    assert TempoAuto.Phase.CANCELLED not in phases, phases
    assert phases[-1] is TempoAuto.Phase.DONE, phases


def test_finally_do_runs_when_the_setlist_is_interrupted(robot):
    script = _Script()
    auto = (Setlist.named("finally").then(script.note("start")).wait(10.0)
            .finally_do(script.note("cleanup")))
    auto.start()
    for _ in range(20):
        Tempo.update()
        robot.advance()
        script.loop += 1
    assert script.names() == ["start"]
    auto.cancel()
    assert script.names() == ["start", "cleanup"]


def test_finally_do_runs_when_the_setlist_finishes(robot):
    script = _Script()
    auto = (Setlist.named("finished").then(script.note("a"))
            .finally_do(script.note("cleanup")).finally_do(script.note("second")))
    _run(robot, auto, script)
    assert script.names() == ["a", "cleanup", "second"]


def test_a_setlist_runs_as_a_hook_after_a_waypoint(robot):
    script = _Script()
    shooting = [False]

    def shoot():
        script.note("shoot")()
        shooting[0] = True

    shot = (Setlist().then(shoot).wait_until(lambda: shooting[0]).wait(0.2)
            .then(script.note("idle")).finally_do(script.note("finally")))
    route = (_route().to(_Point(4.0, 2.0)).run_after(shot).run_after(script.note("leave"))
             .to(_Point(6.0, 2.0)))
    _run(robot, route, script)
    assert script.names() == ["shoot", "idle", "finally", "leave"]
    assert script.loop_of("idle") - script.loop_of("shoot") >= 10


def test_a_setlist_that_drives_is_refused_as_a_hook(robot):
    drives = Setlist().drive(Composer.start_at(_Pose(4.0, 2.0, 0.0)).to(_Point(5.0, 2.0)))
    route = _route().to(_Point(4.0, 2.0)).run_after(drives)
    with pytest.raises(ValueError) as refused:
        route.start()
    assert str(refused.value) == _TABLE["messages"]["hookDrives"].format(
        hook="runAfter", what="a drive of the route from (4.00, 2.00)")


def test_an_unnamed_setlist_stays_off_the_chooser(robot):
    piece = Setlist().then(lambda: None)
    auto = Setlist.named("Named auto").then(piece)
    assert TempoAutos.names() == ["Named auto"]
    _run(robot, auto, _Script())


def test_a_window_takes_a_start_action_alone(robot):
    script = _Script()
    route = _route().to(_Point(6.0, 2.0)).run(0.2, 0.6, script.note("deploy"), None)
    _run(robot, route, script)
    assert script.names() == ["deploy"]


class _Shooter(UserSubsystem):
    def __init__(self) -> None:
        super().__init__()
        self.made = 0

    def shoot_command(self) -> commands2.Command:
        self.made += 1
        return cmd("runOnce")(lambda: None, self)


def test_a_factory_annotated_to_return_a_command_fails_the_freeze_with_nothing_declared(harness):
    shooter = _Shooter()
    route = _route().to(_Point(4.0, 2.0)).run(0.8, shooter.shoot_command)
    with pytest.raises(ValueError) as refused:
        Setlist.named("factory").drive(route)._requirements_for_testing()
    expected = _ACCEPTANCE["factoryMessages"]["undeclaredAtFreeze"]["python"]
    assert str(refused.value) == expected.format(hook="run")
    assert shooter.made == 0, "nothing is made before it runs"


def test_a_declared_factory_and_a_then_step_are_read_as_they_run(harness):
    shooter = _Shooter()
    route = _route().to(_Point(4.0, 2.0)).run(0.8, shooter.shoot_command,
                                              requirements=[shooter])
    auto = Setlist.named("declared").drive(route).then(shooter.shoot_command)
    assert shooter in auto._requirements_for_testing()
    assert shooter.made == 0


def test_an_unannotated_factory_is_not_made_at_the_freeze(harness):
    shooter = _Shooter()
    route = _route().to(_Point(4.0, 2.0)).run(0.8, lambda: shooter.shoot_command())
    auto = Setlist.named("plain").drive(route)
    assert shooter not in auto._requirements_for_testing()
    assert shooter.made == 0


def test_a_then_step_may_make_a_command_that_drives(harness):
    """a Setlist then step may drive; any other hook's factory may not."""
    from tempo import _native_hooks
    drives = cmd("runOnce")(lambda: None, harness.drive)
    call(drives, "setName", "align")
    declared = frozenset({harness.drive})
    assert _native_hooks.factory_refusal("then", drives, declared) is None
    expected = _ACCEPTANCE["factoryMessages"]["drivetrain"]
    assert (_native_hooks.factory_refusal("run_after", drives, declared)
            == expected.format(hook="run_after", command="align"))


@pytest.mark.parametrize("entry", _TABLE["refusals"]["combine"], ids=lambda e: e["kind"])
def test_combining_a_moment_is_refused(entry):
    moments = {"progress": Condition.progress(0.5), "remaining": Condition.remaining(1.0),
               "passed": Condition.passed("x"), "entered": Condition.entered("x"),
               "exited": Condition.exited("x"), "always": Condition.always()}
    moment = moments[entry["kind"]]
    with pytest.raises(ValueError) as refused:
        Condition.when(lambda: True).and_(moment)
    assert str(refused.value) == _TABLE["messages"]["notAState"].format(kind=entry["words"])
    with pytest.raises(ValueError):
        ~moment


def test_a_setlist_run_watches_its_states_through_the_route(robot):
    """a Setlist run's own run_while and near trigger ride on its route and the
    core decides them."""
    script = _Script()
    flag = [False]
    counts = {"start": 0, "end": 0}

    def count(key):
        def bump():
            counts[key] += 1
        return bump

    auto = (Setlist.named("whole run")
            .drive(_route().to(_Point(6.0, 2.0)).to(_Point(6.0, 4.0)))
            .run_while(Condition.when(lambda: flag[0]), count("start"), count("end"))
            .run(Condition.near((6.0, 3.0), 0.3), script.note("near")))

    def toggle():
        flag[0] = (script.loop // 10) % 2 == 1

    _run(robot, auto, script, toggle)
    assert counts["start"] >= 2
    assert counts["start"] == counts["end"]
    assert script.names() == ["near"]


def test_a_combined_when_check_is_refused():
    with pytest.raises(ValueError) as refused:
        Setlist.named("w").when(Condition.match_time(0.0).and_(lambda: True), lambda: None)
    assert "got an and condition" in str(refused.value)


def test_a_check_written_as_a_step_is_refused_at_the_freeze(robot):
    """a callable annotated ``-> bool`` given to then or a group would run once
    and not wait; the Setlist refuses it as it freezes."""
    expected = _TABLE["messages"]["checkStep"].replace(".waitUntil(", ".wait_until(")

    def ready() -> bool:
        return True

    def other() -> None:
        pass

    script = _Script()
    for verb in _TABLE["checkSteps"]["verbs"]:
        auto = Setlist.named(f"check {verb}").then(script.note("start"))
        if verb == "then":
            auto.then(ready)
        elif verb == "deadline":
            auto.deadline(other, ready)
        elif verb == "when":
            auto.when(lambda: True, ready)
        elif verb == "otherwise":
            auto.when(lambda: True, other).otherwise(ready)
        else:
            getattr(auto, verb)(ready, other)
        with pytest.raises(ValueError) as refused:
            auto.command()
        assert str(refused.value) == expected, verb


@pytest.mark.parametrize("entry", _TABLE["finallyDo"]["cases"],
                         ids=lambda entry: f"{entry['owner']}-{entry['end']}")
def test_finally_do_runs_however_the_auto_ends(robot, entry):
    script = _Script()
    robot.place(_Pose(2.0, 2.0, 0.0))
    end = entry["end"]
    if end == "recovering":
        class Recovery(UserCommand):
            def initialize(self):
                self.loops = 0

            def execute(self):
                self.loops += 1

            def isFinished(self):
                return self.loops >= 10

            def end(self, interrupted):
                script.note("recoverEnd")()

        auto = (Setlist.named("finally recovering").drive(_route().to(_Point(6.0, 2.0)))
                .give_up_after(0.2).run_on_failure(Recovery())
                .finally_do(script.note("finally")))
    elif entry["owner"] == "composer":
        auto = (_route().to(_Point(6.0, 2.0)).run_after(script.note("after"))
                .finally_do(script.note("finally")))
        if end == "giveUp":
            auto.give_up_after(0.2).run_on_failure(script.note("recover"))
    else:
        auto = (Setlist.named(f"finally {end}").then(script.note("step"))
                .drive(_route().to(_Point(6.0, 2.0)))
                .finally_do(script.note("finally")))
    auto.start()
    while not auto.is_finished() and script.loop < _MAX_LOOPS:
        if end == "interrupted" and script.loop == 10:
            auto.cancel()
            break
        Tempo.update()
        robot.advance()
        script.loop += 1
    assert script.names() == entry["events"]


def test_named_factory_registers_and_default_constructor_makes_an_unnamed_piece(robot):
    Setlist().then(lambda: None)
    assert TempoAutos.names() == []
    named = Setlist.named("Named piece").then(lambda: None)
    assert TempoAutos.names() == ["Named piece"]
    assert TempoAutos.get("Named piece") is named
    assert name_of(named.command()) == "Named piece"
    for name in _TABLE["names"]["refused"]:
        with pytest.raises(ValueError):
            Setlist.named(name)


def test_a_runs_states_are_watched_from_its_connecting_drive(robot):
    """a run's own run_while is watched from its connecting drive on and runs
    across into the route."""
    expected = _TABLE["connectingDrive"]
    script = _Script()
    counts = {"start": 0, "end": 0}
    started_at = []

    def start():
        counts["start"] += 1
        started_at.append(script.loop)

    def stop():
        counts["end"] += 1

    robot.place(_Pose(2.0, 2.0, 0.0))
    auto = (Setlist.named("connects").then(script.note("first"))
            .drive(Composer.start_at(_Pose(4.0, 3.0, 0.0)).to(_Point(6.0, 3.0)))
            .run_while(Condition.when(lambda: True), start, stop)
            .run(Condition.when(lambda: True).and_(lambda: True), script.note("state")))
    _run(robot, auto, script)
    assert counts["start"] == expected["starts"]
    assert counts["end"] == expected["ends"]
    assert script.names() == ["first", "state"]
    assert started_at and started_at[0] < 10, "started on the connecting drive"


def test_a_root_compiled_mid_run_leaves_the_running_watch_alone(robot):
    """a root compiled while another runs leaves the running root's run_while
    watch alone. The near state holds from the first loop; the connecting
    drive hands over at (4, 3), 3.08 m from its point, inside the 3.15 m a
    held near keeps holding to but outside the 3 m it starts holding at, and
    the route then drives back toward the point. The command started on the
    connecting drive runs on to the route's end, once."""
    script = _Script()
    counts = {"start": 0, "end": 0}

    def start():
        counts["start"] += 1

    def stop():
        counts["end"] += 1

    robot.place(_Pose(2.0, 2.0, 0.0))
    auto = (Setlist.named("watched")
            .drive(Composer.start_at(_Pose(1.0, 2.0, 0.0)).reset_odometry(True)
                   .to(_Point(2.0, 2.0)))
            .drive(Composer.start_at(_Pose(4.0, 3.0, 0.0)).to(_Point(2.0, 3.0)))
            .run_while(Condition.near((0.92, 3.0), 3.0), start, stop))
    compiled = []

    def compile_other_root():
        # the other root's tree is compiled after the watch began, before the
        # route takes it over.
        if not compiled and counts["start"] == 1:
            auto._new_root(True)
            compiled.append(True)

    _run(robot, auto, script, compile_other_root)
    assert compiled
    assert counts["start"] == 1, "the command started again on the route"
    assert counts["end"] == 1


def test_finally_do_runs_once_when_a_hook_raises(robot):
    ran = []

    def jam():
        raise RuntimeError("arm jammed")

    route = (_route().to(_Point(4.0, 2.0)).run_after(jam)
             .finally_do(lambda: ran.append(1)))
    route.start()
    # the failure ends the auto and stays out of the robot loop.
    for _ in range(_MAX_LOOPS):
        Tempo.update()
        robot.advance()
        if route.is_finished():
            break
    assert route.is_finished()
    assert len(ran) == _TABLE["finallyDo"]["hookThrows"]["finallyRuns"]


def test_a_route_that_reads_too_many_checks_is_refused_at_the_freeze(robot):
    shared = lambda: False  # noqa: E731
    fits = _route().to(_Point(6.0, 2.0))
    for _ in range(60):
        # a check object read again takes no new slot.
        fits.run(Condition.near((9.0, 9.0), 1.0).and_(shared), lambda: None)
    Setlist.named("fits").drive(fits)._requirements_for_testing()
    many = _route().to(_Point(6.0, 2.0))
    for n in range(40):
        many.run_while(Condition.when(lambda n=n: n < 0).or_(lambda n=n: n > 100),
                       lambda: None)
    with pytest.raises(ValueError) as refused:
        Setlist.named("many").drive(many)._requirements_for_testing()
    assert str(refused.value) == _TABLE["messages"]["conditionBudget"].format(
        checks=80, triggers=40)


def test_a_tick_asks_each_check_that_can_matter_once(robot):
    """a check read by two trees and a plain when on the current leg is asked
    once a tick; a check only a later leg's tree reads is not asked yet."""
    script = _Script()
    asked = {"shared": [], "later": []}

    def shared() -> bool:
        asked["shared"].append(script.loop)
        return False

    def later() -> bool:
        asked["later"].append(script.loop)
        return False

    route = (_route().to(_Point(4.0, 2.0))
             .run(Condition.when(shared).and_(Condition.near((9.0, 9.0), 1.0)), lambda: None)
             .run(Condition.when(shared).or_(Condition.near((9.0, 9.0), 1.0)), lambda: None)
             .run(Condition.when(shared), lambda: None)
             .to(_Point(4.0, 4.0))
             .run(Condition.when(later).and_(Condition.near((9.0, 9.0), 1.0)), lambda: None))
    _run(robot, route, script)
    assert len(asked["shared"]) == len(set(asked["shared"])), "asked once a tick"
    assert asked["later"], "the later leg's check is asked on its leg"
    assert min(asked["later"]) > min(asked["shared"]), "not asked before its leg"


def test_a_watch_on_a_later_leg_is_tested_with_its_checks_read(robot):
    starts = []
    route = (_route().to(_Point(4.0, 2.0)).to(_Point(6.0, 2.0))
             .run_while(Condition.when(lambda: True).not_(), lambda: starts.append(1)))
    _run(robot, route, _Script())
    assert starts == [], "a check that is always true never lets not_() hold"


def test_a_shared_check_is_asked_once_a_loop(robot):
    asked = [0]

    def ready() -> bool:
        asked[0] += 1
        return False

    route = (_route().to(_Point(6.0, 2.0))
             .run(Condition.when(ready), lambda: None)
             .run_while(Condition.when(ready).or_(Condition.near((9.0, 9.0), 0.5)),
                        lambda: None)
             .end_when(ready))
    script = _Script()
    _run(robot, route, script)
    assert asked[0] <= script.loop + 2, f"asked {asked[0]} times in {script.loop} loops"


def test_a_setlist_hook_that_raises_as_it_starts_still_runs_its_finally_do(robot):
    script = _Script()

    def jam():
        raise RuntimeError("arm jammed")

    piece = Setlist().then(jam).finally_do(script.note("finally"))
    route = _route().to(_Point(4.0, 2.0)).run_after(piece)
    route.start()
    for _ in range(_MAX_LOOPS):
        Tempo.update()
        robot.advance()
        if route.is_finished():
            break
    assert route.is_finished()
    assert script.names() == ["finally"]


def test_a_group_ends_every_member_when_one_raises(robot):
    script = _Script()

    class Throwing(UserCommand):
        def end(self, interrupted):
            raise RuntimeError("stuck")

    class Other(UserCommand):
        def end(self, interrupted):
            script.note("otherEnded")()

    auto = Setlist.named("group end").parallel(Throwing(), Other())
    auto.start()
    Tempo.update()
    auto.cancel()
    assert auto.is_finished()
    assert script.names() == ["otherEnded"]


def test_a_resumed_run_while_reads_whether_its_command_runs():
    from tempo._tree_slots import TreeSlotLayout, TreeSlots
    from tempo.wpi._run_commands import Scope
    from tempo._run_merge import RunTrigger

    command = object()
    scope = Scope()
    scope.whiles.append(RunTrigger(
        Condition._while_holds(Condition.when(lambda: True)), command, None))
    route = scope.copy()._core_triggers(True)
    resumed = route[0].condition
    assert resumed.resumes
    slots: list = []
    assert resumed.tree(slots) == {"when": 0}
    assert resumed.resume_slot(slots) == 1, "the held check follows the tree's checks"
    assert slots[1]() is False
    # the step that runs the scope answers through the shared holder.
    scope.watching.test = lambda running: running is command
    assert slots[1]() is True

    class _Spec:
        timed_triggers = (type("T", (), {"condition": resumed})(),)
        aims = ()
        until = None

    tree_slots = TreeSlots(TreeSlotLayout.build([_Spec()]))
    assert len(tree_slots.layout.checks) == 2


def test_one_call_answers_a_legs_checks_as_the_separate_reads_do():
    """``ask_bits`` gives what ``until``, ``when_bits`` and ``aim_bits`` give
    after ``ask``: on a leg whose end_when, when trigger and when aim read
    checks, whatever they answer, and 0 for each on a leg with none."""
    from types import SimpleNamespace

    from tempo._tree_slots import TreeSlotLayout, TreeSlots

    answers = {"end": False, "trigger": False, "aim": False}

    def check(name):
        return lambda: answers[name]

    end, trigger, aim = check("end"), check("trigger"), check("aim")
    checked = SimpleNamespace(
        timed_triggers=(SimpleNamespace(condition=Condition.when(trigger)),),
        aims=(SimpleNamespace(condition=Condition.when(aim)),),
        until=end)
    plain = SimpleNamespace(timed_triggers=(), aims=(), until=None)
    layout = TreeSlotLayout.build([checked, plain])
    together, apart = TreeSlots(layout), TreeSlots(layout)
    for state in range(8):
        answers.update(end=bool(state & 1), trigger=bool(state & 2), aim=bool(state & 4))
        for leg in (0, 1, 2, -1):
            apart.ask(leg)
            expected = (1 if apart.until() else 0, apart.when_bits(), apart.aim_bits())
            assert together.ask_bits(leg) == expected, (state, leg)
    answers.update(end=True, trigger=True, aim=True)
    assert together.ask_bits(0) == (1, 1, 1)
    assert together.ask_bits(1) == (0, 0, 0)
