"""the commands one run of a path carries, written after ``drive(path)`` or on
``Step.drive(path)``, and the one branch, ``when(...).otherwise(...)``.

a route or branch that is the only step of a Setlist runs as the root's whole
tree; a longer Setlist runs its steps one at a time in one auto run. The tests
after ``enabled_scheduler`` run through the real commands2 scheduler, where
the groups are commands2's own. Mirrors the Java ``SetlistRunTest``."""

import pytest

# the robotpy stack is optional; CI installs pytest only. These tests import it at
# module scope, so collection must skip rather than error when it is absent.
pytest.importorskip("commands2")

import math

import commands2

from tempo import (
    Alliance,
    Composer,
    Condition,
    DriveStep,
    Setlist,
    Step,
    Tempo,
    TempoAutos,
)
from tempo._geometry import _Point, _Pose
from tempo.tempo_auto import TempoAuto
from tempo.wpi.setlist import (
    _connected_for_testing, _connector_for_testing, _last_connector_for_testing,
    _route_for_testing)

from ._setlist_harness import DT, harness  # noqa: F401  (fixture)
from ._robotpy import (CANCEL_INCOMING, CANCEL_SELF, UserCommand, UserSubsystem, call, cmd,
                       is_done, requirements_of, scheduler, set_autonomous, set_enabled)  # noqa: E402


@pytest.fixture(autouse=True)
def _unregistered(harness):
    # these tests make several Setlists under one name; none is meant as a chooser entry.
    TempoAutos.auto_register(False)


class _Named(UserSubsystem):
    """a subsystem whose name is given, not taken from its class."""

    def __init__(self, name):
        super().__init__()
        self._name = name

    def getName(self):
        return self._name


class _Probe(UserCommand):
    """a command that records its lifecycle against the harness clock and pose."""

    def __init__(self, harness, name, finish_after, *requirements):
        super().__init__()
        self._harness = harness
        self.events = []
        self.started_at = math.nan
        self.ended_at = math.nan
        self.started_pose = None
        self.executes = 0
        self.finish_after = finish_after
        self.setName(name)
        if requirements:
            self.addRequirements(*requirements)

    def initialize(self):
        self.events.append("initialize")
        self.executes = 0
        self.started_at = self._harness.t
        self.started_pose = self._harness.pose()

    def execute(self):
        self.executes += 1

    def isFinished(self):
        return self.finish_after >= 0 and self.executes >= self.finish_after

    def end(self, interrupted):
        self.events.append("interrupted" if interrupted else "finished")
        self.ended_at = self._harness.t

    def getInterruptionBehavior(self):
        return (CANCEL_INCOMING
                if getattr(self, "cancel_incoming", False)
                else CANCEL_SELF)


@pytest.fixture
def intake(harness):
    return _Named("Intake")


@pytest.fixture
def shooter(harness):
    return _Named("Shooter")


def _path(start, *targets):
    path = Composer.start_at(start).reset_odometry(True)
    for target in targets:
        path.to(target)
    return path


def _at(x, y):
    return _Point(x, y)


def _same_pose(pose, x, y, heading=0.0):
    return (pose.x_m == pytest.approx(x, abs=1e-9) and pose.y_m == pytest.approx(y, abs=1e-9)
            and pose.heading_rad == pytest.approx(heading, abs=1e-9))


def test_a_whole_run_run_before_holds_the_drive_until_it_finishes(harness, intake):
    before = _Probe(harness, "before", 25, intake)
    harness.place(_Pose(2, 2, 0))
    auto = Setlist.named("before").drive(_path(_Pose(2, 2, 0), _at(4, 2))).run_before(before).command()
    assert harness.run(auto)
    assert before.events == ["initialize", "finished"]
    assert before.ended_at - before.started_at == pytest.approx(24 * DT, abs=1e-9)
    for tick in harness.ticks:
        if tick.t <= before.ended_at + 1e-9:
            assert tick.pose.x_m == pytest.approx(2.0, abs=1e-6), "the robot moved during run_before"
    assert harness.pose().x_m == pytest.approx(4.0, abs=0.1)


def test_a_whole_run_run_before_comes_before_the_connecting_drive(harness, intake):
    before = _Probe(harness, "before", 25, intake)
    auto = (Setlist.named("connect")
            .drive(_path(_Pose(2, 2, 0), _at(4, 2)))
            .drive(_path(_Pose(4, 4, 0), _at(6, 4))).run_before(before))
    compiled = harness.run_steps(auto)
    assert _connected_for_testing(compiled[2][1])
    connected = False
    for tick in harness.ticks:
        if tick.step != 1:
            continue
        if tick.connecting:
            connected = True
            assert tick.t >= before.ended_at - 1e-9, "the connecting drive started during run_before"
        if tick.t <= before.ended_at + 1e-9:
            assert tick.pose.y_m == pytest.approx(2.0, abs=0.05), "the robot left during run_before"
    assert connected


def test_a_whole_run_window_measures_the_route_not_the_connecting_drive(harness, intake):
    """a whole-run window measures the route's own path: it starts once the
    route drives, after the connecting drive, and ends as the route arrives."""
    spin = _Probe(harness, "spin", -1, intake)
    auto = (Setlist.named("during")
            .drive(_path(_Pose(2, 2, 0), _at(4, 2)))
            .drive(_path(_Pose(4, 4, 0), _at(6, 4), _at(8, 4))).run(0, 1, spin))
    harness.run_steps(auto)
    assert spin.events == ["initialize", "interrupted"], (
        "one run of the window, ended as the route arrived")
    last_connecting = max(tick.t for tick in harness.ticks if tick.step == 1 and tick.connecting)
    assert spin.started_at > last_connecting, "the window started on the connecting drive"
    assert harness.ticks[-1].pose.x_m == pytest.approx(8.0, abs=0.1)
    assert spin.executes > 20


def test_a_whole_run_run_after_runs_on_arrival_and_the_auto_waits_for_it(harness, intake):
    after = _Probe(harness, "after", 25, intake)
    auto = Setlist.named("after").drive(_path(_Pose(2, 2, 0), _at(4, 2))).run_after(after).command()
    assert harness.run(auto)
    assert after.events == ["initialize", "finished"]
    assert after.started_pose.x_m == pytest.approx(4.0, abs=0.1), "run_after started before arrival"
    assert harness.t >= after.started_at + 25 * DT - 1e-9


def test_a_whole_run_end_when_ends_the_run_early_and_its_run_after_still_runs(
        harness, intake, shooter):
    spin = _Probe(harness, "spin", -1, intake)
    after = _Probe(harness, "after", 1, shooter)
    auto = (Setlist.named("end early")
            .drive(_path(_Pose(2, 2, 0), _at(12, 2)))
            .run(0, 1, spin).end_when(lambda: harness.pose().x_m > 5.0).run_after(after)
            .command())
    assert harness.run(auto)
    assert harness.pose().x_m < 7.0, f"the run went on to x = {harness.pose().x_m}"
    assert spin.events == ["initialize", "interrupted"]
    assert after.events == ["initialize", "finished"]
    assert after.started_pose.x_m > 5.0


class _SensorUnplugged(Exception):
    pass


def _fails_after(loops):
    """a predicate that reads False ``loops`` times and then raises."""
    calls = [0]

    def check():
        calls[0] += 1
        if calls[0] > loops:
            raise _SensorUnplugged("beam break read failed")
        return False
    return check


def _assert_ended_at_rest(harness, route, since=0):
    assert any(tick.speeds.vx != 0.0 for tick in harness.ticks[since:]), "it never drove"
    speeds = harness._speeds
    assert (speeds.vx, speeds.vy, speeds.omega) == (0.0, 0.0, 0.0), "the chassis still moves"
    assert route._route_done, "the route command did not end"
    assert route._auto.phase is TempoAuto.Phase.CANCELLED


@pytest.mark.parametrize("check", ["end_when", "run"])
def test_a_whole_run_check_that_raises_ends_the_route_at_rest_and_reaches_the_caller(
        harness, intake, check):
    """the run's own end_when, and a run predicate, are robot code the step
    checks each loop: when one raises, the step ends its route command,
    stopping the chassis, and the same error reaches the caller, as a leg's
    end_when does inside the route command. Mirrors Java's SetlistRunTest and
    the C++ SetlistRunsTest."""
    spin = _Probe(harness, "spin", -1, intake)
    run = Setlist.named("raising check").drive(_path(_Pose(2, 2, 0), _at(12, 2))).run(0, 1, spin)
    if check == "end_when":
        run.end_when(_fails_after(5))
    else:
        run.run(Condition.when(_fails_after(5)), _Probe(harness, "at", 1))
    compiled = run._compiled_steps_for_testing()
    step = compiled[1][0]
    compiled[0].mark_start(harness.t)
    with pytest.raises(_SensorUnplugged, match="beam break read failed"):
        harness.run_step(compiled, 0)
    _assert_ended_at_rest(harness, _route_for_testing(step))
    assert spin.events == ["initialize", "interrupted"]
    assert is_done(step)


def test_a_whole_run_end_when_that_raises_on_the_connecting_drive_stops_it(harness):
    """the second route starts away from where the first ends, so its step
    drives there first; its run's end_when raising then ends the connecting
    drive at rest and discards the route's runtime before the error reaches
    the caller."""
    first = _path(_Pose(2, 2, 0), _at(4, 2))
    second = Composer.start_at(_Pose(8, 2, 0)).to(_at(10, 2))
    compiled = (Setlist.named("raising connector").drive(first).drive(second)
                .end_when(_fails_after(5))._compiled_steps_for_testing())
    compiled[0].mark_start(harness.t)
    assert harness.run_step(compiled, 0)
    step = compiled[1][1]
    before = len(harness.ticks)
    with pytest.raises(_SensorUnplugged, match="beam break read failed"):
        harness.run_step(compiled, 1)
    assert all(tick.connecting for tick in harness.ticks[before:]), "the route itself started"
    connector = _last_connector_for_testing(step)
    assert connector is not None, "the step never connected"
    _assert_ended_at_rest(harness, connector, before)
    assert _connector_for_testing(step) is None
    assert is_done(step)


def test_a_failed_connecting_drive_fails_its_run_as_the_shared_table_says(
        harness, intake, shooter, capsys):
    """a run whose connecting drive fails has failed, as one whose
    give_up_after ran out has: its run_on_failure starts, its route does not
    drive and its run_after commands are skipped. The endings and what
    follows each are the ``connectingDriveEndings`` table the Java and C++
    bindings read too."""
    import json
    from pathlib import Path

    from tempo import Region

    table = json.loads((Path(__file__).resolve().parents[2] / "tests" / "fixtures"
                        / "sequencing" / "routeJoins.json").read_text())["connectingDriveEndings"]
    first_start, first_target = table["first"]["start"], table["first"]["target"]
    next_start, next_target = table["next"]["start"], table["next"]["target"]
    assert len(table["cases"]) == 5
    for case in table["cases"]:
        ending = case["ending"]
        recover = _Probe(harness, "recover", 2, intake)
        after = _Probe(harness, "after", 1, shooter)
        harness.place(_Pose(*first_start))
        first = _path(_Pose(*first_start), _Point(*first_target))
        following = Composer.start_at(_Pose(*next_start))
        if ending == "noRoute":
            following.avoid(Region.rectangle(*table["avoid"]))
        following.to(_Point(*next_target))
        setlist = (Setlist.named(f"connecting drive {ending}").drive(first)
                   .drive(following).run_on_failure(recover).run_after(after))
        if ending == "gaveUp":
            setlist.give_up_after(table["giveUpAfterS"])
        compiled = setlist._compiled_steps_for_testing()
        run, steps, _ = compiled
        run.mark_start(harness.t)
        assert harness.run_step(compiled, 0), ending
        held = harness.pose()
        if ending == "unbuilt":
            harness.place(_Pose(*table["offField"]))
        step = steps[1]
        capsys.readouterr()

        def every_loop():
            run.execute()
            if ending == "stalled" and not step.isFinished():
                harness.place(held)

        assert harness.run(step, 1, 30.0, every_loop, direct=False), ending
        for _ in range(10):
            run.execute()
        drove = _route_for_testing(step)._auto is not None
        assert drove == case["routeDrives"], f"{ending}: route drove"
        assert bool(recover.events) == case["runOnFailureStarts"], (
            f"{ending}: run_on_failure {recover.events}")
        assert bool(after.events) == case["runAfterRuns"], f"{ending}: run_after {after.events}"
        assert len(recover.events) <= 2, f"{ending}: recovery ran once {recover.events}"
        if not drove:
            speeds = harness._speeds
            assert math.hypot(speeds.vx, speeds.vy) <= 1e-9, f"{ending}: the run ended at rest"
        console = capsys.readouterr().err
        if ending == "unbuilt":
            assert "[Tempo] the drive to the next route's start could not be built" in console
            assert "; the run fails" in console


def test_a_whole_run_give_up_ends_the_run_and_starts_its_recovery(harness, intake):
    recover = _Probe(harness, "recover", 5, intake)
    slow = _path(_Pose(2, 2, 0)).limits(0.2, 0.5, 1.0).to(_at(8, 2))
    auto = Setlist.named("give up").drive(slow).give_up_after(0.5).run_on_failure(recover).command()
    start = harness.t
    assert harness.run(auto)
    assert recover.started_at - start == pytest.approx(0.5, abs=0.1)
    assert harness.pose().x_m < 3.0
    # the auto's steps are done; the recovery goes on in its own tail.
    harness.run_scheduled(2.0)
    assert recover.events == ["initialize", "finished"]


def test_a_whole_run_recovery_starts_once_when_a_leg_fails(harness, intake):
    recover = _Probe(harness, "recover", 5, intake)
    slow = _path(_Pose(2, 2, 0)).limits(0.2, 0.5, 1.0).to(_at(6, 2)).to(_at(6, 2.5))
    auto = (Setlist.named("leg fails").drive(slow).run_on_failure(recover)
            .at(1).give_up_after(0.4)
            .at(2).give_up_after(0.4)
            .command())
    assert harness.run(auto)
    harness.run_scheduled(2.0)
    assert recover.events == ["initialize", "finished"], (
        "the whole-run recovery starts once, however many legs fail")


def test_a_legs_recovery_runs_beside_the_paths_own_or_alone(harness, intake, shooter):
    path_recovery = _Probe(harness, "path recovery", 5, intake)
    run_recovery = _Probe(harness, "run recovery", 5, shooter)
    both = (_path(_Pose(2, 2, 0)).limits(0.2, 0.5, 1.0).to(_at(6, 2)).give_up_after(0.4)
            .run_on_failure(path_recovery))
    assert harness.run(Setlist.named("both").drive(both).at(1).run_on_failure(run_recovery).command())
    harness.run_scheduled(2.0)
    assert path_recovery.events == ["initialize", "finished"]
    assert run_recovery.events == ["initialize", "finished"]

    alone = _Probe(harness, "alone", 5, shooter)
    plain = _path(_Pose(2, 2, 0)).limits(0.2, 0.5, 1.0).to(_at(6, 2))
    harness.place(_Pose(2, 2, 0))
    assert harness.run(Setlist.named("alone").drive(plain).at(1)
                       .give_up_after(0.4).run_on_failure(alone).command())
    harness.run_scheduled(2.0)
    assert alone.events == ["initialize", "finished"]


def test_a_whole_run_window_a_leg_command_takes_over_from_stays_ended(harness, intake):
    """a whole-run window on the intake gives way to leg 2's run_before on the
    intake and stays ended; the drive goes on."""
    spin = _Probe(harness, "spin", -1, intake)
    deploy = _Probe(harness, "deploy", 10, intake)
    to_coral = _path(_Pose(2, 2, 0), _at(4, 2), _at(8, 2), _at(8, 5))
    auto = (Setlist.named("restart").drive(to_coral)
            .run(0, 1, spin)
            .at(2)
                .run_before(deploy)
            .command())
    assert harness.run(auto, max_s=30.0)
    assert deploy.events == ["initialize", "finished"]
    assert spin.events == ["initialize", "interrupted"], (
        "the window gives way to leg 2's run_before")
    assert spin.ended_at <= deploy.started_at + 1e-9


def test_a_failure_found_as_the_route_finishes_still_meets_its_hooks(harness, intake, capsys):
    """a failure the route finds only as it finishes: leg 1's run_after ends,
    leg 2 cannot be planned, and the route is skipped past it and done on that
    tick. The whole-run recovery starting then still meets leg 1's run
    command, which refuses it."""
    from tempo import Region

    hold = _Probe(harness, "hold", -1, intake)
    hold.cancel_incoming = True
    settle = _Probe(harness, "settle", 3)
    recover = _Probe(harness, "recover", 5, intake)
    route = (Composer.start_at(_Pose(2, 10, 0)).reset_odometry(True)
             .to(_at(4, 10)).run(0.0, hold).run_after(settle)
             .to(_at(10, 10)).stay_within(Region.rectangle(1, 9, 5, 11)))
    auto = Setlist.named("finish").drive(route).run_on_failure(recover).command()
    capsys.readouterr()
    assert harness.run(auto)
    console = capsys.readouterr().err
    harness.run_scheduled(2.0)
    assert settle.events == ["initialize", "finished"]
    assert recover.events == [], f"the recovery started: {recover.events}"
    assert ("[Tempo] command 'recover' did not start: 'hold' is running and cannot be"
            " interrupted") in console, console


@pytest.mark.parametrize("cancel_incoming", [False, True])
def test_a_whole_run_recovery_meets_the_routes_running_hooks(
        harness, intake, capsys, cancel_incoming):
    """a whole-run recovery started as a leg fails meets the route's own
    running hooks under the claim rule: it takes over from one that allows it
    and is refused by one that does not."""
    spin = _Probe(harness, "spin", -1, intake)
    spin.cancel_incoming = cancel_incoming
    recover = _Probe(harness, "recover", 5, intake)
    slow = _path(_Pose(2, 2, 0)).limits(0.2, 0.5, 1.0).to(_at(6, 2)).run(0.0, spin)
    harness.place(_Pose(2, 2, 0))
    auto = (Setlist.named("meets hooks").drive(slow).run_on_failure(recover)
            .at(1).give_up_after(0.4)
            .command())
    capsys.readouterr()
    assert harness.run(auto)
    console = capsys.readouterr().err
    harness.run_scheduled(2.0)
    assert spin.events == ["initialize", "interrupted"]
    if cancel_incoming:
        assert recover.events == [], f"the recovery started: {recover.events}"
        assert ("[Tempo] command 'recover' did not start: 'spin' is running and cannot be"
                " interrupted") in console, console
    else:
        assert recover.events == ["initialize", "finished"]
        assert spin.ended_at <= recover.started_at + 1e-9, (
            "the hook ended after the recovery started")


def test_the_connecting_drive_plans_with_the_runs_whole_run_footprint(harness, monkeypatch):
    from tempo import RobotExtension
    from tempo.command_effect import CommandEffect
    from tempo.command_registry import CommandRegistry, ExtensionRegistry
    from tempo.wpi.setlist import _last_connector_for_testing

    extensions = ExtensionRegistry()
    extensions.define("Front", RobotExtension.front(0.4))
    registry = CommandRegistry(extensions)
    monkeypatch.setattr(Tempo, "commands", classmethod(lambda cls: registry))
    spin = _Probe(harness, "spin", -1)
    registry.bind("spin", spin, CommandEffect.while_running("Front"))
    for with_footprint in (True, False):
        harness.place(_Pose(2, 2, 0))
        second = Setlist.named("footprint").drive(_path(_Pose(2, 2, 0), _at(4, 2)))
        second.drive(_path(_Pose(4, 4, 0), _at(6, 4)))
        if with_footprint:
            second.run(0, 1, spin)
        compiled = harness.run_steps(second)
        connector = _last_connector_for_testing(compiled[2][1])
        assert connector is not None, "the second route did not connect"
        extension = connector._auto._segments_view()[0].extension
        if with_footprint:
            assert extension == RobotExtension.front(0.4)
        else:
            assert extension.is_none


def test_a_whole_run_run_fires_on_the_auto_clock_and_on_a_predicate(harness, intake):
    clocked = _Probe(harness, "clocked", 1)
    predicate = _Probe(harness, "predicate", 1, intake)
    auto = (Setlist.named("run at").drive(_path(_Pose(2, 2, 0), _at(8, 2)))
            .run(Condition.match_time(0.5), clocked)
            .run(Condition.when(lambda: harness.pose().x_m > 3.0), predicate)
            .command())
    start = harness.t
    assert harness.run(auto)
    assert clocked.events == ["initialize", "finished"]
    assert clocked.started_at - start == pytest.approx(0.5, abs=0.05)
    assert predicate.events == ["initialize", "finished"]
    assert predicate.started_pose.x_m == pytest.approx(3.0, abs=0.2)


def test_leg_commands_run_on_their_leg_and_end_when_on_a_leg_lets_the_path_go_on(
        harness, intake, shooter):
    spin = _Probe(harness, "spin", -1, intake)
    deploy = _Probe(harness, "deploy", 10, shooter)
    spin_up = _Probe(harness, "spin_up", 1)
    shoot = _Probe(harness, "shoot", 5)
    to_note = _path(_Pose(2, 2, 0), _at(4, 2), _at(8, 2), _at(8, 5))
    auto = (Setlist.named("legs").drive(to_note)
            .run(0, 1, spin)
            .at(2)
                .run_before(deploy)
                .run(Condition.progress(0.25), spin_up)
                .end_when(lambda: harness.pose().x_m > 5.5)
            .at(3)
                .run_after(shoot)
            .command())
    assert harness.run(auto, max_s=30.0)
    assert deploy.started_pose.x_m == pytest.approx(4.0, abs=0.15), (
        "leg 2's run_before runs where leg 2 starts")
    assert deploy.events == ["initialize", "finished"]
    assert spin_up.started_pose.x_m == pytest.approx(5.0, abs=0.3), "a quarter of the way along leg 2"
    assert shoot.events == ["initialize", "finished"]
    assert shoot.started_pose.y_m == pytest.approx(5.0, abs=0.1), "leg 3's run_after runs on its arrival"
    turning = next(tick for tick in harness.ticks if tick.pose.y_m > 2.3)
    assert turning.pose.x_m < 7.5, f"leg 2 ran on to x = {turning.pose.x_m} after its end_when"
    assert spin.events == ["initialize", "interrupted"]


def test_a_required_leg_trigger_fires_on_its_legs_arrival(harness):
    late = _Probe(harness, "late", 1)
    auto = (Setlist.named("required").drive(_path(_Pose(2, 2, 0), _at(6, 2)))
            .at(1).run(Condition.progress(0.995), late)
            .give_up_after(10)
            .command())
    assert harness.run(auto)
    assert late.events == ["initialize", "finished"]
    # the 5 cm arrival tolerance reaches the end of the path before 99.5% of it.
    assert late.started_pose.x_m >= 6 - 0.05 - 1e-6


def test_a_runs_commands_stay_with_that_run_and_never_change_the_path(harness, intake):
    spin = _Probe(harness, "spin", -1, intake)
    shared = _path(_Pose(2, 2, 0), _at(4, 2))
    with_commands = Setlist.named("with").drive(shared).at(1).run(0, 1, spin)
    without = Setlist.named("without").drive(shared)

    assert intake in with_commands._requirements_for_testing()
    assert intake not in without._requirements_for_testing()
    assert shared.is_frozen()
    step = without._compiled_top_steps_for_testing()[1][0]
    assert intake not in requirements_of(_route_for_testing(step))

    assert harness.run(without.command())
    assert spin.events == [], "the other auto ran this run's command"
    harness.place(_Pose(2, 2, 0))
    assert harness.run(with_commands.command())
    assert spin.events == ["initialize", "interrupted"]
    harness.place(_Pose(2, 2, 0))
    assert harness.run(without.command())
    assert len(spin.events) == 2, "running the other auto again ran this run's command"


def test_a_whole_run_command_on_the_drivetrain_fails_the_freeze_naming_it(harness):
    nudge = _Probe(harness, "nudge", 1, harness.drive)
    auto = Setlist.named("drive hook").drive(_path(_Pose(2, 2, 0), _at(4, 2))).run(0, 1, nudge)
    with pytest.raises(ValueError) as error:
        auto._freeze()
    assert str(error.value) == (
        "[Tempo] run command 'nudge' on the whole drive of the route from (2.00, 2.00)"
        " requires the drivetrain, which its route already drives")


def test_a_runs_commands_count_in_the_concurrency_check(harness, intake):
    spin = _Probe(harness, "spin", -1, intake)
    stow = _Probe(harness, "stow", 1, intake)
    auto = Setlist.named("conflict").parallel(
        Step.drive(_path(_Pose(2, 2, 0), _at(4, 2))).run(0, 1, spin), stow)
    with pytest.raises(ValueError) as error:
        auto._freeze()
    assert str(error.value) == (
        "concurrent Setlist steps share a requirement: run command 'spin'"
        " on the whole drive of the route from (2.00, 2.00) and the command 'stow' both require"
        " Intake")

    grab = _Probe(harness, "grab", 1, intake)
    legs = Setlist.named("leg conflict").deadline(
        Step.drive(_path(_Pose(2, 2, 0), _at(4, 2))).at(1).run_after(grab), stow)
    with pytest.raises(ValueError) as error:
        legs._freeze()
    assert str(error.value).startswith(
        "concurrent Setlist steps share a requirement: run_after command 'grab' on the way"
        " to waypoint 1 of"
        " the route from (2.00, 2.00)")


def test_step_drive_carries_its_commands_into_every_kind_of_group(harness, intake, shooter):
    spin = _Probe(harness, "spin", -1, intake)
    feed = _Probe(harness, "feed", 1, shooter)
    route = _path(_Pose(2, 2, 0), _at(4, 2), _at(6, 2))
    auto = (Setlist.named("groups")
            .sequence(Step.drive(route).run(0, 1, spin), feed)
            .parallel(Step.drive(route).at(2).run(Condition.progress(0.5), spin), feed)
            .race(Step.drive(route).run_after(spin), _Probe(harness, "wait", 50))
            .deadline(Step.drive(route).at(1).run_before(spin), feed))
    assert auto._shape_for_testing() == (
        "sequence(sequence(route, command), parallel(route, command),"
        " race(route, command), deadline(route, command))")
    assert auto._requirements_for_testing() == frozenset({harness.drive, intake, shooter})
    routes = auto._compiled_routes_for_testing()
    assert len(routes) == 4
    # leg commands belong to the route command, whole-run ones to its step.
    assert [intake in requirements_of(command) for command in routes] == [
        False, True, False, True]


_STEP_LOCKED = "[Tempo] this step is already part of an auto; start a new Step.drive"


def test_a_step_drive_passed_to_a_setlist_takes_no_more_commands_and_can_be_passed_again(
        harness, intake, shooter):
    spin = _Probe(harness, "spin", -1, intake)
    step = Step.drive(_path(_Pose(2, 2, 0), _at(4, 2))).at(1).run_after(spin)
    assert isinstance(step, DriveStep)
    first = Setlist.named("taken").parallel(step, _Probe(harness, "feed", 1, shooter))
    for verb in (lambda: step.at(1), lambda: step.run(0, 1, spin),
                 lambda: step.give_up_after(1), lambda: step.run(0.5, spin)):
        with pytest.raises(RuntimeError) as error:
            verb()
        assert type(error.value) is RuntimeError
        assert str(error.value) == _STEP_LOCKED
    second = Setlist.named("again").when(lambda: True, step).otherwise(step)
    third = Setlist.named("grouped again").sequence(step, _Probe(harness, "stow", 1, shooter))
    for auto in (first, second, third):
        assert intake in auto._requirements_for_testing()

    branch_step = Step.drive(_path(_Pose(2, 2, 0), _at(4, 2)))
    Setlist.named("branch").when(lambda: True, branch_step)
    with pytest.raises(RuntimeError, match="already part of an auto"):
        branch_step.run(0, 1, spin)
    otherwise_step = Step.drive(_path(_Pose(2, 2, 0), _at(4, 2)))
    Setlist.named("otherwise").when(lambda: True, spin).otherwise(otherwise_step)
    with pytest.raises(RuntimeError, match="already part of an auto"):
        otherwise_step.run(0, 1, spin)


def test_a_step_drive_a_refused_verb_did_not_take_stays_editable(harness, intake, shooter):
    spin = _Probe(harness, "spin", -1, intake)
    feed = _Probe(harness, "feed", 1, shooter)
    step = Step.drive(_path(_Pose(2, 2, 0), _at(4, 2)))
    frozen = Setlist.named("frozen").then(_Probe(harness, "first", 1))
    frozen._freeze()
    with pytest.raises(RuntimeError, match="frozen"):
        frozen.parallel(step, feed)
    step.at(1).run_after(spin)
    with pytest.raises(TypeError):
        Setlist.named("x").parallel(step, "nope")
    with pytest.raises(RuntimeError, match="follows .when"):
        Setlist.named("y").otherwise(step)
    step.run(0, 1, _Probe(harness, "later", -1, intake))
    taken = Setlist.named("taken").parallel(step, feed)
    assert intake in taken._requirements_for_testing()
    with pytest.raises(RuntimeError, match="already part of an auto"):
        step.run(0, 1, spin)


def test_a_group_refuses_something_that_is_not_a_step_at_the_call(harness):
    auto = Setlist.named("types")
    route = _path(_Pose(2, 2, 0), _at(4, 2))
    with pytest.raises(TypeError) as error:
        auto.parallel(route, "a string")
    assert str(error.value) == (
        "[Tempo] a Setlist step is a Composer path, a command, an action, a Setlist or"
        " Step.drive(path); got str")
    with pytest.raises(TypeError):
        auto.sequence(route, 42)
    with pytest.raises(TypeError):
        auto.race(route, route, 1.0)
    with pytest.raises(TypeError):
        auto.deadline(object(), route)
    with pytest.raises(TypeError):
        auto.when(lambda: True, [])
    with pytest.raises(TypeError):
        auto.when(lambda: True, route).otherwise(7)


def test_a_nested_setlist_is_a_group_member_like_any_other(harness, shooter):
    stow = _Probe(harness, "stow", 1, shooter)
    back = Setlist.named("Return").drive(_path(_Pose(2, 2, 0), _at(4, 2)))
    auto = Setlist.named("Depot Cycle").parallel(back, stow)
    assert auto._shape_for_testing() == "sequence(parallel(sequence(route), command))"
    assert auto._requirements_for_testing() == frozenset({harness.drive, shooter})


@pytest.mark.parametrize("check", [True, False])
def test_when_runs_the_side_its_check_picks(harness, check):
    harness.place(_Pose(0, 0, 0))
    auto = (Setlist.named("pick")
            .when(lambda: check, _path(_Pose(2, 2, 0), _at(4, 2)))
            .otherwise(_path(_Pose(2, 6, 0), _at(4, 6)))
            .command())
    assert harness.run(auto)
    assert harness.pose().y_m == pytest.approx(2.0 if check else 6.0, abs=0.1)
    assert len(harness.resets) == 1
    assert _same_pose(harness.resets[0], 2, 2 if check else 6), (
        "the side that ran is the auto's first route")


def test_a_false_check_without_otherwise_runs_nothing(harness):
    probe = _Probe(harness, "probe", 1)
    auto = Setlist.named("nothing").when(lambda: False, probe).command()
    assert harness.run(auto, max_s=1.0)
    assert probe.events == []
    assert len(harness.ticks) <= 1


def test_the_check_is_made_once_when_the_auto_reaches_it(harness):
    checks = []
    yes = _Probe(harness, "yes", 3)
    auto = Setlist.named("once").when(lambda: checks.append(1) or True, yes).command()
    assert checks == [], "the check ran before the auto reached it"
    assert harness.run(auto, max_s=1.0)
    assert checks == [1]
    assert yes.events == ["initialize", "finished"]


def test_when_takes_a_match_time_or_a_when_condition(harness):
    early = _Probe(harness, "early", 1)
    late = _Probe(harness, "late", 1)
    predicate = _Probe(harness, "predicate", 1)
    assert harness.run(Setlist.named("t0").when(Condition.match_time(0), early).command(), max_s=1.0)
    assert harness.run(Setlist.named("t100").when(Condition.match_time(100), late).command(), max_s=1.0)
    assert harness.run(Setlist.named("p").when(Condition.when(lambda: True), predicate).command(),
                       max_s=1.0)
    assert early.events == ["initialize", "finished"]
    assert late.events == []
    assert predicate.events == ["initialize", "finished"]


def test_a_branch_holds_the_requirements_of_both_sides_and_the_freeze_checks_both(
        harness, intake, shooter):
    auto = (Setlist.named("both")
            .when(lambda: True, _Probe(harness, "intake", 1, intake))
            .otherwise(_Probe(harness, "shoot", 1, shooter)))
    assert auto._shape_for_testing() == "sequence(when(command, command))"
    assert auto._requirements_for_testing() == frozenset({intake, shooter})

    hooked = _path(_Pose(2, 2, 0), _at(4, 2))
    drive_hook = (Setlist.named("drive hook").when(lambda: True, _Probe(harness, "x", 1))
                  .otherwise(Step.drive(hooked).run(0, 1, _Probe(harness, "nudge", 1, harness.drive))))
    with pytest.raises(ValueError):
        drive_hook._freeze()

    lane = Setlist.named("lane").parallel(_Probe(harness, "a", 1, intake), _Probe(harness, "b", 1, intake))
    concurrent = Setlist.named("concurrent").when(lambda: True, _Probe(harness, "x", 1)).otherwise(lane)
    with pytest.raises(ValueError):
        concurrent._freeze()

    mirrored = _path(_Pose(2, 2, 0), _at(4, 2))
    fixed = _path(_Pose(2, 2, 0), _at(4, 2)).origin_alliance(Alliance.NEUTRAL)
    frames = Setlist.named("frames").when(lambda: True, mirrored).otherwise(fixed)
    with pytest.raises(ValueError):
        frames._freeze()


def test_odometry_resets_at_the_first_route_the_auto_starts_through_a_branch(harness):
    """the first route the auto starts resets odometry by its own setting,
    whichever route it is: here the route after a branch that ran nothing."""
    harness.place(_Pose(0, 0, 0))
    skipped = _path(_Pose(2, 2, 0), _at(4, 2))
    after = _path(_Pose(6, 6, 0), _at(8, 6))
    auto = Setlist.named("skip").when(lambda: False, skipped).drive(after)
    assert auto._composer_reset_policies_for_testing() == ["authored", "authored"], (
        "either route may be the first to start")
    compiled = harness.run_top_steps(auto)
    assert len(harness.resets) == 1 and _same_pose(harness.resets[0], 6, 6)
    assert not _connected_for_testing(compiled[1][1]), "the first route to start never connects"
    assert harness.pose().x_m == pytest.approx(8.0, abs=0.1)


def test_the_route_after_a_branch_that_drove_joins_it(harness):
    harness.place(_Pose(0, 0, 0))
    taken = _path(_Pose(2, 2, 0), _at(4, 2))
    after = _path(_Pose(6, 6, 0), _at(8, 6))
    auto = Setlist.named("take").when(lambda: True, taken).drive(after)
    compiled = harness.run_top_steps(auto)
    assert len(harness.resets) == 1 and _same_pose(harness.resets[0], 2, 2)
    assert _connected_for_testing(compiled[1][1])
    assert harness.pose().x_m == pytest.approx(8.0, abs=0.1)


def test_the_first_route_to_start_uses_its_own_reset_setting(harness):
    harness.place(_Pose(1, 1, 0))
    skipped = _path(_Pose(2, 2, 0), _at(4, 2))
    no_reset = Composer.start_at(_Pose(1, 1, 0)).to(_at(3, 1))
    after = _path(_Pose(3, 1, 0), _at(5, 1))
    auto = Setlist.named("own setting").when(lambda: False, skipped).otherwise(no_reset).drive(after)
    harness.run_top_steps(auto)
    assert harness.resets == [], f"reset to {harness.resets}"
    assert harness.pose().x_m == pytest.approx(5.0, abs=0.1)


@pytest.fixture
def enabled_scheduler():
    """the real commands2 scheduler with the robot enabled in autonomous."""
    from tempo.wpi._scheduler_port import REAL

    commands = scheduler()
    set_autonomous()
    set_enabled(True)
    Setlist._set_scheduler_port_for_testing(REAL)
    try:
        yield commands
    finally:
        call(commands, "cancelAll")
        set_enabled(False)


def _run_to_the_end(harness, scheduler, root, max_s=30.0):
    """schedule ``root`` and run the real scheduler a loop at a time, the
    robot's physics after each loop, until it ends."""
    scheduler.schedule(root)
    assert call(scheduler, "isScheduled", root)
    for _ in range(int(max_s / DT)):
        scheduler.run()
        harness.advance()
        if not call(scheduler, "isScheduled", root):
            break
    assert not call(scheduler, "isScheduled", root), "the auto did not finish"


@pytest.mark.parametrize("check", [True, False])
def test_when_takes_each_side_under_the_real_scheduler(harness, enabled_scheduler, check):
    harness.place(_Pose(0, 0, 0))
    yes_ran = _Probe(harness, "yes ran", 1)
    no_ran = _Probe(harness, "no ran", 1)
    yes = Setlist.named("yes").drive(_path(_Pose(2, 2, 0), _at(4, 2))).then(yes_ran)
    no = Setlist.named("no").drive(_path(_Pose(2, 6, 0), _at(4, 6))).then(no_ran)
    after = Composer.start_at(_Pose(6, 4, 0)).to(_at(8, 4))
    root = Setlist.named("branching").when(lambda: check, yes).otherwise(no).drive(after).command()
    _run_to_the_end(harness, enabled_scheduler, root)
    assert (yes_ran.events, no_ran.events) == (
        (["initialize", "finished"], []) if check else ([], ["initialize", "finished"]))
    assert len(harness.resets) == 1
    assert _same_pose(harness.resets[0], 2, 2 if check else 6), (
        "the side that ran resets odometry, as the auto's first route")
    assert harness.pose().x_m == pytest.approx(8.0, abs=0.1)
    assert harness.pose().y_m == pytest.approx(4.0, abs=0.1), "the route after the branch joined it"


def test_a_when_check_sees_what_the_step_before_it_did_under_the_real_scheduler(
        harness, enabled_scheduler):
    seen = []
    yes = _Probe(harness, "yes", 2)
    no = _Probe(harness, "no", 2)
    root = (Setlist.named("flag")
            .then(cmd("runOnce")(lambda: seen.append("set")))
            .when(lambda: bool(seen), yes)
            .otherwise(no)
            .command())
    _run_to_the_end(harness, enabled_scheduler, root, max_s=2.0)
    assert seen == ["set"]
    assert yes.events == ["initialize", "finished"], "the check ran before the step set its flag"
    assert no.events == []


def test_a_false_check_without_otherwise_runs_nothing_under_the_real_scheduler(
        harness, enabled_scheduler):
    skipped = _Probe(harness, "skipped", 1)
    after = _Probe(harness, "after", 3)
    root = Setlist.named("skip").when(lambda: False, skipped).then(after).command()
    _run_to_the_end(harness, enabled_scheduler, root, max_s=2.0)
    assert skipped.events == []
    assert after.events == ["initialize", "finished"]


def test_step_drive_runs_in_every_kind_of_group_under_the_real_scheduler(
        harness, enabled_scheduler, intake, shooter):
    spin = _Probe(harness, "spin", -1, intake)
    marked = _Probe(harness, "marked", 1, intake)
    after = _Probe(harness, "after", 3, intake)
    before = _Probe(harness, "before", 3, intake)
    feeds = [_Probe(harness, f"feed {i}", 2, shooter) for i in range(3)]
    waiting = _Probe(harness, "waiting", -1, shooter)
    root = (Setlist.named("groups")
            .sequence(Step.drive(_path(_Pose(2, 2, 0), _at(4, 2))).run(0, 1, spin), feeds[0])
            .parallel(Step.drive(Composer.start_at(_Pose(4, 2, 0)).to(_at(6, 2)))
                      .at(1).run(Condition.progress(0.5), marked), feeds[1])
            .race(Step.drive(Composer.start_at(_Pose(6, 2, 0)).to(_at(6, 4)))
                  .run_after(after), waiting)
            .deadline(Step.drive(Composer.start_at(_Pose(6, 4, 0)).to(_at(4, 4)))
                      .at(1).run_before(before), feeds[2])
            .command())
    _run_to_the_end(harness, enabled_scheduler, root)
    assert spin.events == ["initialize", "interrupted"]
    assert marked.events == ["initialize", "finished"]
    assert marked.started_pose.x_m == pytest.approx(5.0, abs=0.3)
    assert after.events == ["initialize", "finished"]
    assert waiting.events == ["initialize", "interrupted"], "the race ended on its route"
    assert before.events == ["initialize", "finished"]
    assert all(feed.events == ["initialize", "finished"] for feed in feeds)
    assert len(harness.resets) == 1
    assert harness.pose().x_m == pytest.approx(4.0, abs=0.1)
    assert harness.pose().y_m == pytest.approx(4.0, abs=0.1)


def test_a_nested_setlist_runs_in_place_under_the_real_scheduler(
        harness, enabled_scheduler, intake):
    arrived = _Probe(harness, "arrived", 2, intake)
    inner = (Setlist.named("inner").drive(Composer.start_at(_Pose(4, 2, 0)).to(_at(6, 2)))
             .run_after(arrived))
    root = (Setlist.named("outer").drive(_path(_Pose(2, 2, 0), _at(4, 2))).then(inner)
            .drive(Composer.start_at(_Pose(6, 2, 0)).to(_at(6, 4))).command())
    _run_to_the_end(harness, enabled_scheduler, root)
    assert arrived.events == ["initialize", "finished"]
    assert arrived.started_pose.x_m == pytest.approx(6.0, abs=0.1)
    assert len(harness.resets) == 1
    assert harness.pose().y_m == pytest.approx(4.0, abs=0.1)


def test_odometry_resets_at_the_first_route_started_through_a_branch_under_the_real_scheduler(
        harness, enabled_scheduler):
    harness.place(_Pose(0, 0, 0))
    skipped = _path(_Pose(2, 2, 0), _at(4, 2))
    first = _path(_Pose(6, 6, 0), _at(8, 6))
    root = Setlist.named("skip first").when(lambda: False, skipped).drive(first).command()
    _run_to_the_end(harness, enabled_scheduler, root)
    assert len(harness.resets) == 1 and _same_pose(harness.resets[0], 6, 6)
    assert harness.pose().x_m == pytest.approx(8.0, abs=0.1)
