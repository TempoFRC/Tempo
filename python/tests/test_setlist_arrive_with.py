"""``arrive_with``: the team's drivetrain command performs a waypoint's arrival
inside the route command, which holds the drivetrain. While it drives the route
sends the drivetrain nothing; its end is the arrival, after which the
waypoint's ``run_after`` runs and the next leg starts from the live pose.
Mirrors the Java ``SetlistArriveWithTest``."""

import pytest

pytest.importorskip("commands2")

import json
import math
from pathlib import Path

import commands2
from ._robotpy import ChassisSpeeds

from tempo import Composer, Setlist, Tempo
from tempo._geometry import _Point, _Pose
from tempo.tempo_auto import TempoAuto
from tempo.tempo_facade import _Drivetrain
from tempo.wpi.setlist import _connected_for_testing
from tempo.wpi.tempo_command import TempoCommand
from tempo._geometry import out_pose

from ._setlist_harness import harness  # noqa: F401  (fixture)
from ._robotpy import CANCEL_INCOMING, UserCommand, UserSubsystem, call  # noqa: E402

_WAYPOINT = _Pose(6.0, 2.0, 0.0)


class Intake(UserSubsystem):
    pass


class _Align(UserCommand):
    """a team's align: drives the robot to ``goal`` with its own controller,
    through the velocity the harness's drivetrain runs, and finishes within a
    centimeter of it."""

    def __init__(self, harness, goal, requires_drive=True):
        super().__init__()
        self._harness = harness
        self.goal = goal
        self.events = []
        self.sent = None
        self.ended_at = math.nan
        self.finishes = True
        self.setName("align")
        if requires_drive:
            self.addRequirements(harness.drive)

    def initialize(self):
        self.events.append("initialize")

    def execute(self):
        at = self._harness.pose()

        def clamp(v):
            return max(-1.5, min(1.5, v))
        self.sent = ChassisSpeeds(clamp(3.0 * (self.goal.x - at.x)),
                                  clamp(3.0 * (self.goal.y - at.y)),
                                  -2.0 * at.rotation().radians())
        self._harness._command(self.sent)

    def isFinished(self):
        at = self._harness.pose()
        return self.finishes and math.hypot(self.goal.x - at.x,
                                            self.goal.y - at.y) < 0.01

    def end(self, interrupted):
        self.events.append("interrupted" if interrupted else "finished")
        self.ended_at = self._harness.t
        # a team's drive command stops the drivetrain as it ends
        self._harness._command(ChassisSpeeds())


class _Probe(UserCommand):
    def __init__(self, harness, name, loops, *requirements):
        super().__init__()
        self._harness = harness
        self.events = []
        self.loops = loops
        self.executes = 0
        self.started_at = math.nan
        self.setName(name)
        self.addRequirements(*requirements)

    def initialize(self):
        self.events.append("initialize")
        self.started_at = self._harness.t

    def execute(self):
        self.executes += 1

    def isFinished(self):
        return self.executes >= self.loops

    def end(self, interrupted):
        self.events.append("interrupted" if interrupted else "finished")


def _start():
    return Composer.start_at(_Pose(2, 2, 0)).reset_odometry(True)


def test_a_final_arrival_that_leaves_motion_brakes_before_the_route_ends(harness):
    harness.report_speeds(lambda: harness._speeds)
    ended_at = []

    class Arrival(UserCommand):
        def __init__(self):
            super().__init__()
            self.addRequirements(harness.drive)

        def execute(self):
            harness._command(ChassisSpeeds(2, 0, 0))

        def isFinished(self):
            return True

        def end(self, interrupted):
            ended_at.append(harness.t)

    path = _start().limits(3, 1, 4).to(6, 2).arrive_with(0, Arrival())
    finished, _ = _run_route(harness, Setlist.named("brake after arrival").drive(path), 5.0)
    assert finished
    braking = [speeds for t, by, speeds in harness.writes
               if by == "route" and t > ended_at[0]]
    assert braking, "the route must send braking commands after arrival"
    assert braking[0].vx == pytest.approx(1.98, abs=1e-9)
    previous = 2.0
    for speeds in braking:
        assert previous - speeds.vx <= 0.02 + 1e-9
        previous = speeds.vx
    assert previous == 0.0


def test_a_drivetrain_command_passes_the_freeze_as_arrive_with_alone(harness):
    align = _Align(harness, _WAYPOINT)
    path = _start().to(_Point(6, 2)).arrive_with(0.5, align).to(_Point(6, 5))
    auto = Setlist.named("align").drive(path)
    auto._freeze()
    assert harness.drive in auto._requirements_for_testing()
    # a factory's command may require the drivetrain undeclared, and others declared
    intake = Intake()
    made = _start().to(_Point(6, 2)).arrive_with(
        lambda: _Probe(harness, "made", 1, harness.drive, intake), requirements=[intake])
    factory = Setlist.named("factory").drive(made)
    factory._freeze()
    assert intake in factory._requirements_for_testing()
    # every other hook still may not
    before = _start().to(_Point(6, 2)).run_before(_Align(harness, _WAYPOINT))
    with pytest.raises(ValueError, match="requires the drivetrain"):
        Setlist.named("before").drive(before)._freeze()


def _run_route(harness, auto, max_s=30.0, every_loop=None):
    """run ``auto``'s one route step in its auto run; returns the route
    command."""
    run, steps, routes = auto._compiled_steps_for_testing()
    run.mark_start(harness.t)

    def loop():
        run.execute()
        if every_loop is not None:
            every_loop(routes[0]._route)

    finished = harness.run(steps[0], 0, max_s, loop, direct=False)
    return finished, routes[0]._route


def _hand_back_at(harness, hand_back):
    align = _Align(harness, hand_back)
    after = _Probe(harness, "after", 5)
    path = (_start().to(_Point(6, 2)).arrive_with(0.5, align).run_after(after)
            .to(_Point(6, 5)))
    auto = Setlist.named("hand back").drive(path)
    next_start = []
    violations = []

    def watch(route):
        runtime = route._auto
        if runtime is None:
            return
        if (runtime.phase is TempoAuto.Phase.HANDED_OFF and align.sent is not None
                and harness._speeds != align.sent):
            violations.append((harness.t, harness._speeds))
        if (not next_start and runtime.phase is TempoAuto.Phase.DRIVING
                and runtime.progress(0.0).leg == 1):
            next_start.append(runtime.planned_path()[0])

    finished, _ = _run_route(harness, auto, every_loop=watch)
    assert finished
    assert violations == [], "the route sends nothing while the align drives"
    assert align.events == ["initialize", "finished"]
    assert after.events == ["initialize", "finished"]
    assert after.started_at >= align.ended_at - 1e-9, "run_after starts once the align ends"
    assert next_start, "the next leg drove"
    end = harness.pose()
    assert end.x == pytest.approx(6.0, abs=0.1)
    assert end.y == pytest.approx(5.0, abs=0.1)
    return next_start[0], align


def test_the_command_arrives_then_run_after_runs_and_the_next_leg_plans_from_the_live_pose(
        harness):
    hand_back = _Pose(6.0, 2.6, 0.0)
    start, align = _hand_back_at(harness, hand_back)
    assert start.x == pytest.approx(hand_back.x, abs=0.02), "planned from the live pose"
    assert start.y == pytest.approx(hand_back.y, abs=0.02)
    for tick in harness.ticks:
        if tick.t > align.ended_at:
            assert tick.pose.y > 2.5, "the next leg went back toward the waypoint"


def test_handed_back_near_the_waypoint_the_next_leg_keeps_its_plan(harness):
    start, _ = _hand_back_at(harness, _Pose(6.1, 2.0, 0.0))
    assert start.x == pytest.approx(_WAYPOINT.x, abs=1e-9), "the plan made from the waypoint"
    assert start.y == pytest.approx(_WAYPOINT.y, abs=1e-9)


def test_the_give_up_time_ends_the_command_and_runs_the_recovery(harness):
    intake = Intake()
    align = _Align(harness, _Pose(6.0, 2.4, 0.0))
    align.finishes = False
    recover = _Probe(harness, "recover", 1, intake)
    after = _Probe(harness, "after", 1)
    path = (_start().to(_Point(6, 2)).arrive_with(align).give_up_after(5.0)
            .run_on_failure(recover).run_after(after).to(_Point(6, 5)))
    finished, route = _run_route(harness, Setlist.named("give up").drive(path))
    assert finished
    assert align.events == ["initialize", "interrupted"]
    assert recover.events == ["initialize", "finished"]
    # a leg that gives up skips its run_after; its run_on_failure covers that ending.
    assert after.events == []
    assert route._auto.missed_segments() == 1, "the leg gave up"
    assert harness.pose().y == pytest.approx(5.0, abs=0.1), "the route went on"
    # on the loop the leg gave up, the align's stop reaches the drivetrain
    # first and the route's command last, so one of the two drives that loop:
    # the route.
    giving_up = [by for t, by, _ in harness.writes if t == align.ended_at]
    assert giving_up == ["command", "route"]


def test_the_route_ending_ends_a_command_still_driving(harness):
    align = _Align(harness, _WAYPOINT)
    align.finishes = False
    path = _start().to(_Point(6, 2)).arrive_with(align)
    assert not harness.run(Setlist.named("cut short").drive(path).command(), max_s=6.0)
    assert align.events == ["initialize", "interrupted"]


def test_an_auto_started_without_the_scheduler_hands_over_the_same_way(harness):
    # a robot with no command scheduler: no subsystem, only its three methods.
    Setlist.configure(_Drivetrain(), lambda: out_pose(harness.pose()), harness._reset,
                      harness._command)
    align = _Align(harness, _Pose(6.0, 2.3, 0.0), requires_drive=False)
    path = _start().to(_Point(6, 2)).arrive_with(0.5, align).to(_Point(6, 5))
    path.start()
    loops = 0
    while not path.is_finished() and loops < 2000:
        Tempo.update()
        harness.advance()
        loops += 1
    Tempo.stop()
    assert path.is_finished()
    assert align.events == ["initialize", "finished"]
    assert harness.pose().y == pytest.approx(5.0, abs=0.1)


class _Guard(_Probe):
    """a running hook that never ends and refuses to be interrupted."""

    def isFinished(self):
        return False

    def getInterruptionBehavior(self):
        return CANCEL_INCOMING


def _messages():
    path = (Path(__file__).resolve().parents[2] / "tests" / "fixtures" / "api"
            / "arriveWith.json")
    return json.loads(path.read_text())["messages"]


def test_a_command_that_cannot_start_hands_the_arrival_back_to_tempo(harness, capfd):
    intake = Intake()
    guard = _Guard(harness, "guard", -1, intake)
    align = _Align(harness, _Pose(6.0, 2.5, 0.0))
    call(align, "addRequirements", intake)
    path = _start().to(_Point(6, 2)).run(0, 1, guard).arrive_with(0.5, align)
    assert harness.run(Setlist.named("refused").drive(path).command(), max_s=20.0)
    err = capfd.readouterr().err
    assert align.events == [], "the align never started"
    assert err.count("[Tempo] command 'align' did not start: 'guard' is running"
                     " and cannot be interrupted") == 1, err
    assert harness.pose().x == pytest.approx(6.0, abs=0.06), "Tempo drove the arrival"
    assert harness.pose().y == pytest.approx(2.0, abs=0.06)


def test_a_route_command_built_directly_refuses_a_command_needing_more_than_the_drivetrain(
        harness, capfd):
    class Vision(UserSubsystem):
        def getName(self):
            return "Vision"

    align = _Align(harness, _Pose(6.0, 2.5, 0.0))
    call(align, "addRequirements", Vision())
    path = _start().to(_Point(6, 2)).arrive_with(0.5, align)
    command = TempoCommand(
        harness.drive, lambda: out_pose(harness.pose()), harness._reset,
        harness._route_command, path._new_runtime_for_testing,
        _clock=lambda: harness.t, _scheduler=harness.scheduler)
    assert harness.run(command, max_s=20.0)
    err = capfd.readouterr().err
    assert align.events == []
    line = (_messages()["outsideTheRoute"].replace("{command}", "align")
            .replace("{subsystems}", "Vision"))
    assert err.count(line) == 1, err
    assert harness.pose().x == pytest.approx(6.0, abs=0.06), "Tempo drove the arrival"


@pytest.mark.parametrize("wide", [True, False])
def test_the_join_after_an_arrive_with_route_reads_its_waypoints_tolerance(harness, wide):
    """12 cm off is inside a 20 cm arrive_within and outside the default 5 cm."""
    align = _Align(harness, _Pose(6.12, 2.0, 0.0))
    first = _start().to(_Point(6, 2)).arrive_with(align)
    if wide:
        first.arrive_within(0.2, math.radians(10))
    second = Composer.start_at(_Pose(6, 2, 0)).to(_Point(6, 5))
    compiled = Setlist.named(f"join {wide}").drive(first).drive(second)._compiled_steps_for_testing()
    compiled[0].mark_start(harness.t)
    assert harness.run_step(compiled, 0, 30.0)
    assert align.events == ["initialize", "finished"]
    assert compiled[0].join_translation_tolerance_m == pytest.approx(0.2 if wide else 0.05)
    assert harness.run_step(compiled, 1, 30.0)
    assert _connected_for_testing(compiled[2][1]) is (not wide)


def test_back_to_back_handoffs_end_the_first_command_and_run_the_second(harness):
    """the give-up time ends one leg's command on the loop the next leg hands
    over at once: the first command ends, and the second starts and arrives."""
    a = _Align(harness, _Pose(6.0, 2.4, 0.0))
    a.finishes = False
    b = _Align(harness, _Pose(6.0, 5.0, 0.0))
    path = (_start().to(_Point(6, 2)).arrive_with(0.5, a).give_up_after(3.0)
            .to(_Point(6, 5)).arrive_with(0.0, b))
    assert harness.run(Setlist.named("back to back").drive(path).command(), max_s=30.0), \
        "the auto finished"
    assert a.events == ["initialize", "interrupted"]
    assert b.events == ["initialize", "finished"]
    assert harness.pose().y == pytest.approx(5.0, abs=0.02)


@pytest.mark.parametrize("at_gate", [True, False], ids=["gate", "fraction"])
def test_the_route_and_the_command_never_drive_on_the_same_loop(harness, at_gate):
    """on no loop do the route and the arrive_with command both drive the
    drivetrain, whichever way the leg hands over."""
    align = _Align(harness, _Pose(6.05, 2.0, 0.0))
    leg = _start().to(_Point(6, 2))
    path = leg.arrive_with(align) if at_gate else leg.arrive_with(0.5, align)
    assert harness.run(Setlist.named("one writer").drive(path).command(), max_s=30.0)
    assert align.events == ["initialize", "finished"]
    # a stop the command or the route sends as it ends drives nothing
    by_loop = {}
    for t, by, speeds in harness.writes:
        if speeds.vx != 0 or speeds.vy != 0 or speeds.omega != 0:
            by_loop.setdefault(t, set()).add(by)
    assert all(len(by) == 1 for by in by_loop.values()), by_loop


_BUMP_PACK = """
[meta]
name = "ArriveWithBump"
year = 2026
version = 1
tempoVersion = "^1.0"
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "rotational"
fieldCenterM = [10.0, 10.0]
[[terrain]]
id = "bump"
shape = "rectangle"
minM = [3.6, 1.0]
maxM = [4.4, 3.0]
alliance = "neutral"
"""


def test_an_align_that_stops_short_of_a_required_crossing_runs_the_recovery(
        harness, monkeypatch):
    """an align that stops short of a required crossing misses the leg and
    runs run_on_failure."""
    from tempo import GamePack, Terrain

    with GamePack.from_toml(_BUMP_PACK) as pack:
        monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: pack))
        monkeypatch.setattr(Tempo, "_active_pack", pack)
        intake = Intake()
        align = _Align(harness, _Pose(3.0, 2.0, 0.0))
        recover = _Probe(harness, "recover", 1, intake)
        path = (_start().to(_Point(6, 2)).cross(Terrain.named("bump").target(4.0, 2.0))
                .arrive_with(0.0, align).run_on_failure(recover))
        run, steps, routes = Setlist.named("short").drive(path)._compiled_steps_for_testing()
        run.mark_start(harness.t)
        assert harness.run(steps[0], 0, 30.0, run.execute, direct=False)
        # the recovery outlives the route in the auto run
        for _ in range(5):
            run.execute()
        assert align.events == ["initialize", "finished"]
        assert recover.events == ["initialize", "finished"]
        assert routes[0]._route._auto.missed_segments() == 1
