"""a plain callable that returns a command is a command factory: its hook runs
the command it made. The route holds only the subsystems declared beside it
(``requirements=``), so a made command that needs the drivetrain, or a
subsystem the hook did not declare, ends the auto with the message
tests/fixtures/api/runnableAcceptance.json gives. Mirrors the Java
``NativeHooksDirectRunTest`` factory cases."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

pytest.importorskip("commands2")

import commands2  # type: ignore[import]  # noqa: E402

from tempo import Composer, Setlist, Tempo  # noqa: E402
from tempo.tempo_facade import _Drivetrain  # noqa: E402
from tempo._geometry import _Point, _Pose
from tempo._geometry import out_pose  # noqa: E402

from ._setlist_harness import harness  # noqa: F401,E402  (fixture)
from ._robotpy import UserSubsystem, call, cmd, requirements_of  # noqa: E402
from ._spelling import protocol_command  # noqa: E402

_MESSAGES = json.loads((Path(__file__).parent.parent.parent / "tests" / "fixtures" / "api"
                        / "runnableAcceptance.json").read_text())["factoryMessages"]


class _Mechanism(UserSubsystem):
    def __init__(self, name: str) -> None:
        super().__init__()
        self.setName(name)


@protocol_command
class _Made:
    """a command by protocol that finishes after ``loops`` executes."""

    def __init__(self, requirements=(), loops: int = 3, name: str = "made") -> None:
        self.requirements = set(requirements)
        self.loops = loops
        self.executed = 0
        self.ended = None
        self.name = name

    def initialize(self): self.executed = 0
    def execute(self): self.executed += 1
    def isFinished(self): return self.executed >= self.loops
    def end(self, interrupted): self.ended = interrupted
    def getRequirements(self): return set(self.requirements)
    def getName(self): return self.name


def _ended_on(capsys, message: str) -> None:
    """the auto ended on the refusal ``message`` and said so once, as
    autoFailure in the shared table words it."""
    printed = capsys.readouterr().err
    assert printed.count('" ended: ') == 1, printed
    assert ("ended: " + message[len("[Tempo] "):] + ". The drivetrain is stopped"
            in printed), printed


def _undeclared(hook: str, command: str, names: list) -> str:
    subsystems = ", ".join(sorted(names))
    declaration = _MESSAGES["declaration"]["python"].format(hook=hook, subsystems=subsystems)
    return _MESSAGES["undeclared"].format(hook=hook, command=command, subsystems=subsystems,
                                          declaration=declaration)


def _route(before, **declared) -> Composer:
    return (Composer.start_at(_Pose(2.0, 2.0, 0.0)).reset_odometry(True)
            .to(_Point(4.0, 2.0)).run_before(before, **declared))


def _wire_without_a_subsystem(harness) -> None:
    Setlist.configure(_Drivetrain(), lambda: out_pose(harness.pose()), harness._reset,
                      harness._command)


def _wire_with_a_subsystem(harness) -> None:
    Setlist.configure(harness.drive, lambda: out_pose(harness.pose()), harness._reset,
                      harness._command)
    Setlist._set_scheduler_for_testing(harness.scheduler.schedule)


def _speeds(harness) -> tuple:
    return (harness._speeds.vx, harness._speeds.vy, harness._speeds.omega)


def _run(harness, auto, loops: int = 1000) -> None:
    for _ in range(loops):
        if auto.is_finished():
            return
        Tempo.update()
        harness.advance()


def _run_scheduled(harness, auto, loops: int = 1000) -> None:
    for _ in range(loops):
        if auto.is_finished():
            return
        harness.scheduler.begin_loop()
        harness.scheduler.loop()
        harness.advance()


def test_a_callable_that_returns_a_command_runs_that_command(harness):
    _wire_without_a_subsystem(harness)
    made = _Made(loops=5)
    auto = Setlist.named("factory").drive(_route(lambda: made))
    auto.start()
    _run(harness, auto)
    assert auto.is_finished()
    assert made.executed == 5
    assert made.ended is False


def test_a_factory_that_makes_a_drivetrain_command_ends_the_auto(harness, capsys):
    _wire_without_a_subsystem(harness)
    drive = Setlist._bindings[0]
    made = _Made(requirements=[drive], name="driveForward")
    auto = Setlist.named("drives").drive(_route(lambda: made))
    auto.start()
    expected = _MESSAGES["drivetrain"].format(hook="run_before", command="driveForward")
    _run(harness, auto, 10)
    _ended_on(capsys, expected)
    assert auto.is_finished()
    assert _speeds(harness) == (0.0, 0.0, 0.0)
    assert made.executed == 0


def test_an_undeclared_subsystem_on_a_command_based_robot_ends_the_auto(harness, capsys):
    _wire_with_a_subsystem(harness)
    intake = _Mechanism("Intake")
    auto = Setlist.named("undeclared").drive(
        _route(lambda: call(cmd("runOnce")(lambda: None, intake), "withName", "deploy")))
    auto.start()
    _run_scheduled(harness, auto, 10)
    _ended_on(capsys, _undeclared("run_before", "deploy", ["Intake"]))
    assert auto.is_finished()
    assert _speeds(harness) == (0.0, 0.0, 0.0)


def test_a_declared_factory_holds_its_subsystem_and_interrupts_its_default(harness):
    _wire_with_a_subsystem(harness)
    intake = _Mechanism("Intake")
    ended = []
    default = call(commands2.cmd.run(lambda: None, intake), "finallyDo", ended.append)
    harness.scheduler.start_default(default)
    ran = []
    auto = Setlist.named("declared").drive(
        _route(lambda: cmd("runOnce")(lambda: ran.append("deploy"), intake),
               requirements=[intake]))
    auto.start()
    root = auto._scheduled_root
    assert intake in requirements_of(root)
    assert ended == [True], "the scheduled auto interrupted the intake's default command"
    _run_scheduled(harness, auto)
    assert auto.is_finished()
    assert ran == ["deploy"]


def test_declaring_the_drivetrain_fails_the_freeze(harness):
    _wire_with_a_subsystem(harness)
    auto = Setlist.named("declares drive").drive(
        _route(lambda: _Made(), requirements=[harness.drive]))
    with pytest.raises(ValueError, match="requires the drivetrain"):
        auto.start()


def test_a_command_that_requires_more_than_was_declared_ends_the_auto(harness, capsys):
    _wire_without_a_subsystem(harness)
    intake = _Mechanism("Intake")
    arm = _Mechanism("Arm")
    made = _Made(requirements=[intake, arm], name="handOff")
    auto = Setlist.named("more").drive(_route(lambda: made, requirements=[intake]))
    auto.start()
    _run(harness, auto, 10)
    _ended_on(capsys, _undeclared("run_before", "handOff", ["Arm"]))
    assert auto.is_finished()


def test_requirements_beside_a_command_are_refused(harness):
    intake = object()
    with pytest.raises(ValueError, match="a command passed declares its own"):
        Composer.start_at(_Pose(1.0, 1.0, 0.0)).to(_Point(2.0, 1.0)).run_before(
            _Made(), requirements=[intake])


def test_a_group_declares_the_subsystems_its_callable_steps_make_commands_for(harness):
    _wire_with_a_subsystem(harness)
    intake = _Mechanism("Intake")
    ran = []
    auto = Setlist.named("group").sequence(
        lambda: cmd("runOnce")(lambda: ran.append("deploy"), intake),
        lambda: ran.append("noted"),
        requirements=[intake])
    auto.start()
    assert intake in requirements_of(auto._scheduled_root)
    _run_scheduled(harness, auto)
    assert auto.is_finished()
    assert ran == ["deploy", "noted"]


@pytest.mark.parametrize("verb", ["sequence", "parallel", "race", "deadline"])
def test_a_group_step_that_makes_an_undeclared_command_names_the_group(harness, verb, capsys):
    _wire_without_a_subsystem(harness)
    intake = _Mechanism("Intake")
    arm = _Mechanism("Arm")
    made = _Made(requirements=[intake, arm], name="handOff")
    auto = getattr(Setlist.named(verb), verb)(lambda: made, cmd("waitSeconds")(5.0),
                                        requirements=[intake])
    auto.start()
    _run(harness, auto, 10)
    _ended_on(capsys, _undeclared(verb, "handOff", ["Arm"]))
    assert auto.is_finished()


def test_a_branch_declares_what_its_callable_step_requires(harness):
    _wire_without_a_subsystem(harness)
    intake = _Mechanism("Intake")
    made = _Made(requirements=[intake], name="deploy")
    other = _Made(requirements=[intake], name="stow")
    auto = (Setlist.named("branch").when(lambda: False, lambda: made, requirements=[intake])
            .otherwise(lambda: other, requirements=[intake]))
    auto.start()
    _run(harness, auto)
    assert auto.is_finished()
    assert other.ended is False
    assert made.executed == 0


def test_a_branch_without_a_declaration_refuses_an_undeclared_command(harness, capsys):
    _wire_without_a_subsystem(harness)
    intake = _Mechanism("Intake")
    made = _Made(requirements=[intake], name="deploy")
    auto = Setlist.named("bare").when(lambda: True, lambda: made)
    auto.start()
    _run(harness, auto, 10)
    _ended_on(capsys, _undeclared("when", "deploy", ["Intake"]))
    assert auto.is_finished()


@pytest.mark.parametrize("verb", ["sequence", "parallel", "race", "deadline"])
def test_a_group_with_no_callable_step_refuses_a_declaration(verb):
    with pytest.raises(ValueError, match="a command passed declares its own"):
        getattr(Setlist.named(verb), verb)(_Made(), _Made(), requirements=[object()])


def test_a_branch_with_a_command_refuses_a_declaration():
    with pytest.raises(ValueError, match="a command passed declares its own"):
        Setlist.named("when").when(lambda: True, _Made(), requirements=[object()])


_FAILURE = json.loads((Path(__file__).parent.parent.parent / "tests" / "fixtures" / "api"
                       / "runnableAcceptance.json").read_text())["autoFailure"]


def _failing(name: str, hook, ran: list, **declared) -> Setlist:
    """an auto whose route runs ``hook`` mid-leg, with a step after the drive
    and a finally_do, as autoFailure's cases run."""
    route = (Composer.start_at(_Pose(2.0, 2.0, 0.0)).reset_odometry(True)
             .to(_Point(4.0, 2.0)).run(0.5, hook, **declared))
    return (Setlist.named(name).drive(route).then(lambda: ran.append("after"))
            .finally_do(lambda: ran.append("finally")))


def _jam():
    raise RuntimeError("arm jammed")


def _why(case: str, auto: str) -> str:
    """the line autoFailure gives for ``case``, up to where a traceback may follow."""
    if case == "hookThrows":
        why = _FAILURE["hookThrew"].format(hook="runOnce", error="RuntimeError: arm jammed")
    else:
        refusal = _undeclared("run", "Spin", ["Motor"])
        assert refusal.startswith(_FAILURE["refusalPrefix"])
        why = refusal[len(_FAILURE["refusalPrefix"]):]
    return _FAILURE["line"].format(auto=auto, why=why)


def _hook(case: str):
    if case == "hookThrows":
        return _jam
    motor = _Mechanism("Motor")
    return lambda: call(cmd("runOnce")(lambda: None, motor), "withName", "Spin")


_MID_LEG = ["hookThrows", "undeclaredFactory"]
assert set(_MID_LEG) < {entry["name"] for entry in _FAILURE["cases"]}


@pytest.mark.parametrize("case", _MID_LEG)
def test_a_failure_mid_run_ends_the_auto_inside_update(harness, capsys, case):
    _wire_without_a_subsystem(harness)
    ran: list = []
    auto = _failing(case, _hook(case), ran)
    auto.start()
    _run(harness, auto)
    # the loops after the failure run nothing of the auto.
    Tempo.update()
    assert auto.is_finished()
    assert _speeds(harness) == (0.0, 0.0, 0.0)
    assert ran == ["finally"], "the step after never ran"
    printed = capsys.readouterr().err
    assert printed.count(_why(case, case)) == 1, printed
    assert printed.count('" ended: ') == 1, printed


@pytest.mark.parametrize("case", _MID_LEG)
def test_a_failure_mid_run_ends_the_auto_inside_the_scheduler(harness, capsys, case):
    _wire_with_a_subsystem(harness)
    ran: list = []
    auto = _failing(case, _hook(case), ran)
    auto.start()
    root = auto._scheduled_root
    assert harness.scheduler.is_scheduled(root)
    _run_scheduled(harness, auto)
    harness.scheduler.begin_loop()
    harness.scheduler.loop()
    assert auto.is_finished()
    assert not harness.scheduler.is_scheduled(root), "the scheduler ended it"
    assert harness.scheduler.requiring(harness.drive) is None, "the drivetrain is released"
    assert _speeds(harness) == (0.0, 0.0, 0.0)
    assert ran == ["finally"], "the step after never ran"
    printed = capsys.readouterr().err
    assert printed.count(_why(case, case)) == 1, printed
    assert printed.count('" ended: ') == 1, printed


def test_a_keyboard_interrupt_in_a_hook_leaves_the_loop(harness):
    _wire_without_a_subsystem(harness)

    def stop():
        raise KeyboardInterrupt

    auto = _failing("interrupted", stop, [])
    auto.start()
    with pytest.raises(KeyboardInterrupt):
        _run(harness, auto)


def _driving_step(harness, drive):
    """autoFailure's drivingStepThrows: a command that requires the drivetrain,
    commands 2 m/s forward each loop and raises on its third."""
    from tempo._geometry import _Speeds, out_speeds

    @protocol_command
    class Shove:
        def __init__(self) -> None:
            self.loops = 0

        def initialize(self): self.loops = 0

        def execute(self):
            self.loops += 1
            harness._command(out_speeds(_Speeds(2.0, 0.0, 0.0)))
            if self.loops >= 3:
                raise RuntimeError("wheel slipped")

        def isFinished(self): return False
        def end(self, interrupted): pass
        def getRequirements(self): return {drive}
        def getName(self): return "shove"

    return Shove()


def _driving_step_line(auto: str) -> str:
    assert any(entry["name"] == "drivingStepThrows" for entry in _FAILURE["cases"])
    why = _FAILURE["threw"].format(error="RuntimeError: wheel slipped")
    return _FAILURE["line"].format(auto=auto, why=why)


def test_a_driving_step_that_raises_leaves_the_drivetrain_at_zero_inside_update(harness, capsys):
    _wire_without_a_subsystem(harness)
    auto = Setlist.named("shoves").then(_driving_step(harness, Setlist._bindings[0]))
    auto.start()
    _run(harness, auto)
    Tempo.update()
    assert auto.is_finished()
    assert _speeds(harness) == (0.0, 0.0, 0.0)
    assert sum(1 for _, _, speeds in harness.writes if speeds.vx == 2.0) == 3
    printed = capsys.readouterr().err
    assert printed.count(_driving_step_line("shoves")) == 1, printed


def test_a_driving_step_that_raises_leaves_the_drivetrain_at_zero_inside_the_scheduler(
        harness, capsys):
    _wire_with_a_subsystem(harness)
    auto = Setlist.named("shoves").then(_driving_step(harness, harness.drive))
    auto.start()
    _run_scheduled(harness, auto)
    harness.scheduler.begin_loop()
    harness.scheduler.loop()
    assert auto.is_finished()
    assert harness.scheduler.requiring(harness.drive) is None
    assert _speeds(harness) == (0.0, 0.0, 0.0)
    printed = capsys.readouterr().err
    assert printed.count(_driving_step_line("shoves")) == 1, printed


def test_a_zero_command_that_raises_stays_inside_the_root_and_is_not_claimed(harness, capsys):
    stuck = [False]

    def command(speeds):
        if stuck[0]:
            raise RuntimeError("CAN bus off")
        harness._command(speeds)

    Setlist.configure(_Drivetrain(), lambda: out_pose(harness.pose()), harness._reset, command)

    def jam():
        stuck[0] = True
        raise RuntimeError("arm jammed")

    auto = Setlist.named("stuck").then(jam)
    auto.start()
    _run(harness, auto)
    assert auto.is_finished()
    printed = capsys.readouterr().err
    why = _FAILURE["threw"].format(error="RuntimeError: arm jammed")
    assert printed.count(_FAILURE["lineNoDrivetrain"].format(auto="stuck", why=why)) == 1, printed
    assert "The drivetrain is stopped" not in printed
