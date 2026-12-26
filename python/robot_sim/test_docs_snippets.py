"""every Python block on the docs site runs in a simulated robot.

A block that authors routes or Setlists runs inside ``robotInit`` of a swerve
robot with the page's game pack, and each route, Setlist or command it
leaves behind is then scheduled in autonomous and run to its end. A block
that is robot code (``robotInit``, ``autonomousInit`` or a ``TimedRobot``
class) becomes the robot and goes through disabled, autonomous and teleop. A
block that binds controller buttons is driven by pressing them in teleop. A
block of test functions runs as a test file would. A block that raises,
crashes the robot, or leaves an auto that never ends fails.

``PLACEHOLDERS`` lists blocks that name something the reader supplies, and
``BROKEN`` the blocks that do not run as written, each with the reason; a
broken block that starts running fails its test until it leaves the list.
"""

from __future__ import annotations

import ast
import re
import sys
import types

import pytest

import _year

if _year.YEAR != 2026:
    pytest.skip("the docs site's Python blocks are RobotPy 2026 code", allow_module_level=True)

import commands2
import wpilib
from wpilib.simulation import XboxControllerSim

import docs_snippets
from mechanisms import Timeline
from swerve import SwerveDrive, robot_config

from tempo import Composer, GamePack, LimitsConfigs, Setlist, Tempo, TempoConfig

from mechanisms import _Logged


class SnippetDrive(SwerveDrive):
    """the team's drive subsystem: a method the docs call on it that the
    simulated drivetrain lacks (``vision_align``, ``align_command``) makes a
    0.2 s command that requires the drivetrain."""

    def __init__(self, timeline, **options) -> None:
        self._timeline = timeline
        super().__init__(**options)

    def __getattr__(self, attribute: str):
        if attribute.startswith("_"):
            raise AttributeError(attribute)
        drive = self

        def factory(*_args):
            return _Logged(drive._timeline, f"drive.{attribute}", 0.2, drive)
        factory.__name__ = attribute
        return factory

SNIPPETS = {s.id: s for s in docs_snippets.snippets()}


def names_for(names, robot) -> dict:
    """the free ``names`` a block reads; ``CONFIG`` is the simulated robot's
    config, the constant the setup page has a team write."""
    made = docs_snippets.namespace([name for name in names if name != "CONFIG"], robot)
    if "CONFIG" in names:
        made["CONFIG"] = robot_config()
    return made


def assert_config_resolves(config: TempoConfig) -> None:
    """a block's ``CONFIG`` resolves once the simulated robot's module, offsets,
    mass and outline stand in for the calls its chain leaves out."""
    whole = robot_config()
    if config._module is None and config._tank is None and config._mecanum is None:
        config.with_module(whole._module)
    if config._module is not None and config._module_offsets is None:
        config.with_module_offsets(*whole._module_offsets)
    if config._mass_kg is None:
        config.with_mass(whole._mass_kg)
    if config._frame is None and config._footprint is None:
        config.with_frame(*whole._frame)
    assert config.constraints.max_velocity_mps > 0.0

#: blocks that name what the reader supplies, keyed by page and a line of the
#: block, with the reason. Content keys follow a block that moves on its page.
PLACEHOLDERS = {
    ("reference/index.mdx", "from tempo.wpi import Setlist"): "imports only",
    ("reference/api/composer.mdx", '.cross(Terrain.named("practiceRamp"))'):
        "the page names `practiceRamp` as a custom pack's terrain id",
    ("robot-code/swerve-drive.mdx", "from generated.tuner_constants import TunerConstants"):
        "reads a team's Tuner X `generated/tuner_constants.py` and Phoenix 6's"
        " `module_locations`; examples/python/2026/ctre_swerve builds the same config",
    ("gui/export.mdx", "from autos.tempo_paths import TempoPaths"):
        "reads `autos/tempo_paths.py`, the autos file Tempo's GUI writes into a team's project",
}

#: blocks that do not run as written, keyed as above, with what goes wrong.
BROKEN = {}


def listed(table: dict, snippet) -> object:
    """the reason ``table`` gives for ``snippet``, or None."""
    for (page, line), reason in table.items():
        if page == snippet.page and line in snippet.code:
            return reason
    return None


@pytest.mark.parametrize("table", ["PLACEHOLDERS", "BROKEN"])
def test_each_listed_block_is_on_its_page_once(table):
    for (page, line) in globals()[table]:
        matches = [s for s in SNIPPETS.values() if s.page == page and line in s.code]
        assert len(matches) == 1, f"{table} entry {page!r} {line!r} matches {len(matches)} blocks"


LIFECYCLE = ("robotInit", "robotPeriodic", "autonomousInit", "autonomousPeriodic",
             "teleopInit", "teleopPeriodic", "disabledInit", "disabledPeriodic")


def kind(code: str) -> str:
    tree = ast.parse(code)
    top = tree.body
    if any(isinstance(n, ast.ClassDef) and any("Robot" in ast.unparse(b) for b in n.bases)
           for n in top):
        return "robot-class"
    if any(isinstance(n, ast.FunctionDef) and n.name in LIFECYCLE for n in top):
        return "robot-methods"
    if any(isinstance(n, ast.FunctionDef) and n.name.startswith(("test_", "setup_function"))
           for n in top):
        return "tests"
    return "authoring"


def pack_for(snippet):
    """the pack the block's page uses: one the page shows in full, the bundled
    REBUILT pack for a block naming its zones, else the REEFSCAPE 2025 pack
    with any regions the page adds to it."""
    shown = docs_snippets.page_pack(snippet.page)
    if shown is not None and any(f'"{zone}"' in snippet.code
                                 for zone in re.findall(r'id = "(\w+)"', shown)):
        return GamePack.from_toml(shown)
    if docs_snippets.wants_rebuilt(snippet.code):
        return Tempo.bundled_game_pack()
    added = docs_snippets.page_regions(snippet.page)
    if added and any(f'"{zone}"' in snippet.code for zone in re.findall(r'id = "(\w+)"', added)):
        teaching = docs_snippets.REEFSCAPE.read_text(encoding="utf-8")
        return GamePack.from_toml(teaching + "\n" + added)
    return GamePack.load(docs_snippets.REEFSCAPE)


class Harness:
    """what every snippet robot carries: the timeline, the stub subsystems and
    the snippet's globals."""

    def setup_snippet(self, snippet) -> None:
        self.timeline = Timeline(lambda: self.drive.get_pose() if hasattr(self, "drive")
                                 else None)
        self._stubs = {}
        self.code = snippet.code
        self.page = snippet.page
        Tempo.use_game_pack_for_testing(pack_for(snippet))
        from recorder import Recorder
        self.recorder = Recorder()
        self.recorder.pose = lambda: self.drive.get_pose() if hasattr(self, "drive") else None
        self.recorder.apply()

    def subsystem(self, name: str):
        if name not in self._stubs:
            stub_type, _ = docs_snippets._make_stub_types(self.timeline)
            self._stubs[name] = stub_type(name)
        return self._stubs[name]

    def fill(self, scope: dict, code: str = None) -> None:
        code = self.code if code is None else code
        names = [n for n in docs_snippets.free_names(code) if n not in scope]
        made = names_for(names, self)
        if "self" in names:
            uses_drive = (re.search(r"Tempo\.configure\(\s*self\.", code) is not None
                          or "self.get_pose" in code)
            made["self"] = self.drive if uses_drive else self
        scope.update(made)

    def run_earlier_blocks(self, snippet, scope: dict) -> None:
        """the page's earlier blocks this one builds on, run first."""
        blocks = docs_snippets.earlier_blocks(snippet, list(SNIPPETS.values()))
        if "TempoAutos.populate" in snippet.code and snippet.page.endswith("first-auto.mdx"):
            # the guide's chooser lists its route without naming it.
            blocks = sorted((s for s in SNIPPETS.values()
                             if s.page == snippet.page and s.line < snippet.line),
                            key=lambda s: s.line)
        for block in blocks:
            if kind(block.code) != "authoring":
                continue
            self.fill(scope, block.code)
            exec(compile(block.code, f"<{block.id}>", "exec"), scope)

    def drive_command_name(self) -> str:
        command = self.drive.getCurrentCommand()
        return "" if command is None else command.getName()


def tempo_objects(values) -> list:
    found = []
    for value in values:
        if isinstance(value, (Composer, Setlist)) or (
                isinstance(value, commands2.Command) and type(value).__module__.startswith("tempo")):
            if not any(value is f for f in found):
                found.append(value)
    return found


def runnable(value) -> bool:
    if isinstance(value, Composer):
        return bool(value._segments or value._open_leg is not None)
    return True


def authoring_robot(snippet):
    code = snippet.code

    class SnippetRobot(Harness, wpilib.TimedRobot):
        def robotInit(self) -> None:
            self.setup_snippet(snippet)
            self.drive = SnippetDrive(self.timeline)
            self.drive.setDefaultCommand(
                commands2.cmd.run(self.drive.stop, self.drive).withName("Idle"))
            self.scope = {"__name__": "snippet"}
            self.run_earlier_blocks(snippet, self.scope)
            self.fill(self.scope)
            before = set(vars(self))
            provided = {id(v) for v in self.scope.values()}
            self.provided_counts = {id(v): len(v._segments) for v in self.scope.values()
                                    if isinstance(v, Composer)}
            exec(compile(code, "<snippet>", "exec"), self.scope)
            if isinstance(self.scope.get("CONFIG"), TempoConfig):
                assert_config_resolves(self.scope["CONFIG"])
            values = list(self.scope.values()) + [vars(self)[k] for k in set(vars(self)) - before]
            self.autos = []
            for value in tempo_objects(values):
                changed = (id(value) not in provided
                           or (isinstance(value, Composer)
                               and len(value._segments) != self.provided_counts.get(id(value))))
                if changed and runnable(value):
                    self.autos.append(value)

        def robotPeriodic(self) -> None:
            commands2.CommandScheduler.getInstance().run()

    return SnippetRobot


def start_pose_of(auto):
    """the authored start of ``auto``'s first route, or None when it starts
    wherever the robot is."""
    from wpimath.geometry import Pose2d, Rotation2d
    if isinstance(auto, Composer):
        start = auto._start_pose
        return None if start is None else Pose2d(start.x_m, start.y_m, Rotation2d(start.heading_rad))
    seen = set()

    def search(value):
        if id(value) in seen:
            return None
        seen.add(id(value))
        if isinstance(value, Composer):
            return start_pose_of(value)
        if isinstance(value, (list, tuple)):
            items = value
        elif hasattr(value, "__dict__") and type(value).__module__.startswith("tempo"):
            items = list(vars(value).values())
        else:
            return None
        for item in items:
            found = search(item)
            if found is not None:
                return found
        return None
    return search(auto)


def run_authoring(sim) -> None:
    robot = sim.robot
    sim.disabled(0.2)
    for auto in robot.autos:
        command = auto if isinstance(auto, commands2.Command) else auto.command()
        start = start_pose_of(auto)
        if start is not None:
            # the robot stands where the auto starts, as a team places it.
            robot.drive.reset_pose(start)
        sim.autonomous()
        command.schedule()
        sim.run_until(lambda: not command.isScheduled(), 30.0, f"{auto!r} ending")
        sim.disabled(0.1)
    if "driver." in robot.code:
        controller = XboxControllerSim(0)
        sim.teleop(0.1)
        start = robot.drive.get_pose()
        controller.setAButton(True)
        controller.setRightBumperButton(True)
        sim.teleop(4.0)
        controller.setAButton(False)
        controller.setRightBumperButton(False)
        sim.teleop(0.5)
        moved = robot.drive.get_pose().translation().distance(start.translation())
        assert moved > 0.5, "the button drive moved the robot"


def methods_robot(snippet):
    code = snippet.code

    scope: dict = {"__name__": "snippet"}
    exec(compile(code, "<snippet>", "exec"), scope)
    methods = {name: scope[name] for name in LIFECYCLE if name in scope}

    class SnippetRobot(Harness, wpilib.TimedRobot):
        def robotInit(self) -> None:
            self.setup_snippet(snippet)
            if "Tempo.update()" in code:
                # a robot without the command scheduler, set up as class_robot
                # sets one up.
                self.drive = SnippetDrive(self.timeline, configure=False)
                Tempo.configure(
                    self.drive.get_pose, self.drive.reset_pose,
                    self.drive.get_robot_relative_speeds, self.drive.run_velocity,
                    robot_config())
                self.addPeriodic(self.drive.periodic, 0.02)
            else:
                self.drive = SnippetDrive(self.timeline)
            self.run_earlier_blocks(snippet, scope)
            self.fill(scope)
            if "self.calibrate" in code and not hasattr(self, "calibrate"):
                # the calibration auto the page's first block makes.
                from tempo import TempoCalibration
                self.calibrate = TempoCalibration.all()
            # the auto a page's other blocks register and publish on the chooser.
            uses_chooser = "TempoAutos.chooser" in code or "self.chooser" in code \
                or "self.autos" in code
            if uses_chooser and "LEFT_CORAL" not in scope:
                scope.update(names_for(["LEFT_CORAL"], self))
            if "robotInit" in methods:
                methods["robotInit"](self)
            from tempo import TempoAutos
            for name in ("chooser", "autos"):
                if f"self.{name}" in code and not hasattr(self, name):
                    setattr(self, name, TempoAutos.chooser(scope["LEFT_CORAL"]))
            # a chooser the block makes itself keeps its own default.
            for name in ("chooser", "autos"):
                if hasattr(self, name) and "SendableChooser()" not in code:
                    _year.select(getattr(self, name), "Auto", "Left coral")

        if "robotPeriodic" not in methods:
            def robotPeriodic(self) -> None:
                commands2.CommandScheduler.getInstance().run()

    for name, method in methods.items():
        if name != "robotInit":
            setattr(SnippetRobot, name, method)
    return SnippetRobot


def class_robot(snippet):
    code = snippet.code

    scope: dict = {"__name__": "snippet"}
    if "from drive import Drive" in code:
        module = types.ModuleType("drive")

        class Drive(SwerveDrive):
            pass

        module.Drive = Drive
        sys.modules["drive"] = module
    exec(compile(code, "<snippet>", "exec"), scope)
    base = next(v for v in scope.values()
                if isinstance(v, type) and issubclass(v, wpilib.RobotBase))

    class SnippetRobot(Harness, base):
        def robotInit(self) -> None:
            self.setup_snippet(snippet)
            if "Tempo.update()" in code:
                # a robot without the command scheduler: the drivetrain is not
                # a subsystem Tempo hands to the scheduler, and the robot
                # advances its model itself.
                self.drive = SnippetDrive(self.timeline, configure=False)
                Tempo.configure(
                    self.drive.get_pose, self.drive.reset_pose,
                    self.drive.get_robot_relative_speeds, self.drive.run_velocity,
                    robot_config())
                self.addPeriodic(self.drive.periodic, 0.02)
            elif "self.drive =" not in code:
                self.drive = SnippetDrive(self.timeline)
            names = [n for n in docs_snippets.free_names(code) if n not in scope]
            scope.update(names_for(names, self))
            super().robotInit()

    return SnippetRobot


def run_lifecycle(sim) -> None:
    robot = sim.robot
    sim.select_autonomous_disabled(0.2)
    from tempo import TempoAutos
    if "SendableChooser()" in robot.code and "Center approach" in TempoAutos.names():
        # the first-auto guide's chooser has no default: its route is picked on the dashboard.
        _year.select(robot.autos, "Auto", "Center approach")
        sim.select_autonomous_disabled(0.2)
    if "autonomousInit" not in robot.code and "chooser" in robot.code:
        # a block of disabled-time code with a chooser: it pre-plans the pick.
        sim.settle_disabled(lambda: any(p.ready for p in robot.recorder.pre_plans))
    sim.select_autonomous_disabled(0.8)
    start = robot.drive.get_pose()
    sim.autonomous(12.0)
    moved = robot.drive.get_pose().translation().distance(start.translation())
    if "autonomousInit" in robot.code:
        assert moved > 0.5, "the robot's auto drove"
    sim.teleop(1.0)
    sim.disabled(0.5)


@pytest.mark.parametrize("snippet_id", sorted(SNIPPETS))
def test_docs_snippet_runs(sim_factory, request, capfd, snippet_id):
    placeholder = listed(PLACEHOLDERS, SNIPPETS[snippet_id])
    if placeholder is not None:
        pytest.skip(placeholder)
    broken = listed(BROKEN, SNIPPETS[snippet_id])
    if broken is not None:
        request.applymarker(pytest.mark.xfail(reason=broken, strict=True))
    snippet = SNIPPETS[snippet_id]
    code = snippet.code
    shape = kind(code)
    if shape == "tests":
        scope: dict = {"__name__": "snippet"}
        Tempo.use_game_pack_for_testing(pack_for(snippet))
        holder = types.SimpleNamespace(timeline=Timeline(lambda: None), _stubs={},
                                       drive=None, code=code, page=snippet.page)
        holder.subsystem = lambda name: Harness.subsystem(holder, name)
        scope.update(names_for(docs_snippets.free_names(code), holder))
        exec(compile(code, "<snippet>", "exec"), scope)
        for name, value in list(scope.items()):
            if name.startswith("setup_function"):
                value(None) if value.__code__.co_argcount else value()
                for test_name, test in list(scope.items()):
                    if test_name.startswith("test_"):
                        test()
        return
    if shape == "authoring":
        sim = sim_factory(authoring_robot(snippet), station="Blue1").start()
        run_authoring(sim)
    elif shape == "robot-methods":
        sim = sim_factory(methods_robot(snippet), station="Blue1").start()
        run_lifecycle(sim)
    else:
        sim = sim_factory(class_robot(snippet), station="Blue1").start()
        run_lifecycle(sim)
    give_ups = sim.robot.recorder.give_ups
    assert not give_ups, f"a leg gave up: {give_ups}"
    # a pack avoid zone the block turns off or on is one its pack declares.
    assert "declares no avoid zone" not in capfd.readouterr().err


def test_condition_reference_starts_prepare_l4(sim_factory):
    """the condition reference's ``remaining(1.0)`` hook starts PrepareL4, and
    its ``match_time(13.0)`` hook never starts: the one-leg route ends first."""
    snippet = next(s for s in SNIPPETS.values() if s.page == "reference/api/condition.mdx")
    sim = sim_factory(authoring_robot(snippet), station="Blue1").start()
    run_authoring(sim)
    assert sim.robot.timeline.of("superstructure.prepare_l4", "start"), "remaining(1.0) fired"
    assert not sim.robot.timeline.of("superstructure.release", "start"), (
        "match_time(13.0) fired on a route that ends before 13 s")
    green = f"leds.solid_command[{wpilib.Color.kGreen!r}]"
    assert sim.robot.timeline.of(green, "start"), "near(reef_center) with a piece lit the LEDs"


#: feeds the logging guide's DataLog sink one value of each kind twice, then
#: reads the log back: argv is the block's file and the log directory.
DATA_LOG_DRIVER = """
import glob, json, sys, time
from wpilib import DataLogManager
from wpimath.geometry import Pose2d, Rotation2d
from wpiutil import wpistruct
from wpiutil.log import DataLogReader

DataLogManager.start(sys.argv[2])
scope = {}
exec(open(sys.argv[1]).read(), scope)
sink = scope["data_log_sink"]
for _ in range(2):
    sink("Tempo/Pose", Pose2d(1.0, 2.0, Rotation2d(0.5)))
    sink("Tempo/Path", [Pose2d(), Pose2d(1.0, 1.0, Rotation2d(1.0))])
    sink("Tempo/Zones/0", [])
    sink("Tempo/Replans/Count", 1.0)
    sink("Tempo/Replans/Reason", "offPath")
    sink("Tempo/Replans/Installed", True)
DataLogManager.getLog().flush()
time.sleep(0.5)
DataLogManager.stop()
entries, read = {}, {}
for record in DataLogReader(glob.glob(sys.argv[2] + "/*.wpilog")[0]):
    if record.isStart():
        start = record.getStartData()
        entries[start.entry] = (start.name, start.type)
        read.setdefault(start.name, {"type": start.type, "values": []})
    elif not record.isControl():
        name, kind = entries[record.getEntry()]
        if kind == "struct:Pose2d":
            pose = wpistruct.unpack(Pose2d, bytes(record.getRaw()))
            read[name]["values"].append([pose.X(), pose.Y(), pose.rotation().radians()])
        elif kind == "struct:Pose2d[]":
            read[name]["values"].append(
                [[pose.X(), pose.Y(), pose.rotation().radians()]
                 for pose in wpistruct.unpackArray(Pose2d, bytes(record.getRaw()))])
        elif kind == "double":
            read[name]["values"].append(record.getDouble())
        elif kind == "string":
            read[name]["values"].append(record.getString())
        elif kind == "boolean":
            read[name]["values"].append(record.getBoolean())
print("READ " + json.dumps(read), flush=True)
"""


def test_logging_data_log_sink_writes_struct_records_that_decode(tmp_path):
    """the logging guide's DataLog sink writes poses and pose lists as struct
    records, with the Pose2d schema, that read back as the values it was given."""
    import json
    import subprocess

    snippet = next(s for s in SNIPPETS.values() if s.page == "robot-code/logging-sink.mdx"
                   and "class DataLogSink" in s.code)
    block = tmp_path / "data_log_sink.py"
    block.write_text(snippet.code, encoding="utf-8")
    logs = tmp_path / "logs"
    logs.mkdir()
    ran = subprocess.run([sys.executable, "-c", DATA_LOG_DRIVER, str(block), str(logs)],
                         capture_output=True, text=True, timeout=120, cwd=tmp_path)
    assert ran.returncode == 0, ran.stdout + ran.stderr
    read = json.loads(next(line for line in ran.stdout.splitlines()
                           if line.startswith("READ "))[5:])
    assert read["/.schema/struct:Pose2d"]["type"] == "structschema"
    assert read["Tempo/Pose"] == {"type": "struct:Pose2d",
                                  "values": [pytest.approx([1.0, 2.0, 0.5])] * 2}
    assert read["Tempo/Path"]["type"] == "struct:Pose2d[]"
    assert read["Tempo/Path"]["values"] == [
        [pytest.approx([0.0, 0.0, 0.0]), pytest.approx([1.0, 1.0, 1.0])]] * 2
    assert read["Tempo/Zones/0"] == {"type": "struct:Pose2d[]", "values": [[], []]}
    assert read["Tempo/Replans/Count"] == {"type": "double", "values": [1.0, 1.0]}
    assert read["Tempo/Replans/Reason"] == {"type": "string", "values": ["offPath"] * 2}
    assert read["Tempo/Replans/Installed"] == {"type": "boolean", "values": [True, True]}


def run_block(sim_factory, page: str, line: str, extra: str = ""):
    """runs the block of ``page`` holding ``line``, with ``extra`` appended."""
    snippet = next(s for s in SNIPPETS.values() if s.page == page and line in s.code)
    sim = sim_factory(authoring_robot(snippet._replace(code=snippet.code + extra)),
                      station="Blue1").start()
    run_authoring(sim)
    assert not sim.robot.recorder.give_ups, "every leg planned"
    return sim


def test_conditions_triggers_prepare_and_light_the_leds_near_the_branch(sim_factory):
    """the conditions guide's triggers raise the elevator with 1 m left and
    light the LEDs once the robot is within 1.5 m of the branch with a coral."""
    from wpimath.geometry import Translation2d

    sim = run_block(sim_factory, "robot-code/conditions.mdx", "Condition.match_time(1.0)")
    timeline = sim.robot.timeline
    assert timeline.of("superstructure.prepare_l4", "start"), "remaining(1.0) fired"
    red = timeline.of(f"leds.solid_command[{wpilib.Color.kRed!r}]", "start")
    assert red, "match_time(1.0) lit the LEDs red"
    green = timeline.of(f"leds.solid_command[{wpilib.Color.kGreen!r}]", "start")
    assert green, "near(REEF_KR) with a coral lit the LEDs green"
    lit = timeline.first(f"leds.solid_command[{wpilib.Color.kGreen!r}]", "start")
    away = lit.pose.translation().distance(Translation2d(3.85, 5.14))
    assert away <= 1.5 + 0.08, f"the LEDs lit {away:.2f} m from the branch"


def test_conditions_combined_conditions_fire(sim_factory):
    """the conditions guide's combined states each start a hook on a route."""
    sim = run_block(
        sim_factory, "robot-code/conditions.mdx", "ready_to_score =",
        "\n(route.to(REEF_KR).run(ready_to_score, superstructure.prepare_l4())"
        ".run(away_from_station, superstructure.stow())"
        ".to(STATION_LEFT).run(at_station, intake.intake_command()))\n")
    timeline = sim.robot.timeline
    assert timeline.of("superstructure.prepare_l4", "start"), "ready_to_score fired"
    assert timeline.of("superstructure.stow", "start"), "away_from_station fired"
    assert timeline.of("intake.intake_command", "start"), "at_station fired"


def aim_start(sim, leg: int):
    """the pose at which leg ``leg``'s first aim started, or None."""
    recorder = sim.robot.recorder
    for event, pose in zip(recorder.rotation_events, recorder.rotation_poses):
        if event.leg == leg:
            return pose
    return None


def test_headings_aims_each_run_on_their_own_route(sim_factory):
    """the headings guide's four aim lines each add one leg to their own route,
    and every one of the four routes runs with an aim on that leg."""
    sim = run_block(sim_factory, "robot-code/headings.mdx", "Condition.near(REEF_CENTER, 4.0)")
    assert len(sim.robot.autos) == 4, "four routes, one per aim line"
    assert all(len(auto._segments) + (auto._open_leg is not None) == 2 for auto in sim.robot.autos)
    assert aim_start(sim, 1) is not None, "an aim started on the added leg"


def test_headings_near_aim_waits_for_the_distance(sim_factory):
    """the headings guide's near aim line, on a leg that starts 6.5 m from the
    reef center, starts once the robot is within 4 m of it."""
    from wpimath.geometry import Translation2d

    snippet = next(s for s in SNIPPETS.values()
                   if s.page == "robot-code/headings.mdx" and "Condition.near(REEF_CENTER, 4.0)" in s.code)
    line = next(line for line in snippet.code.splitlines()
                if "Condition.near(REEF_CENTER, 4.0)" in line)
    code = ("from tempo import Composer, Condition\n"
            "from wpimath.geometry import Pose2d, Rotation2d, Translation2d\n"
            "REEF_CENTER = Translation2d(4.489, 4.026)\n"
            "near_reef = Composer.start_at(Pose2d(11.0, 4.0, Rotation2d.fromDegrees(180)))"
            ".reset_odometry(True)\n" + line + "\n")
    sim = sim_factory(authoring_robot(snippet._replace(code=code)), station="Blue1").start()
    run_authoring(sim)
    assert not sim.robot.recorder.give_ups
    pose = aim_start(sim, 0)
    assert pose is not None, "the near aim started"
    assert pose.translation().distance(Translation2d(11.0, 4.0)) > 1.5, "it started after the leg did"
    assert pose.translation().distance(Translation2d(4.489, 4.026)) < 4.1, "within 4 m"


def test_hooks_run_while_runs_the_intake_in_the_station(sim_factory):
    """the hooks guide's run_while holds L4 near the branch, then runs the
    intake within 1 m of STATION_LEFT."""
    sim = run_block(sim_factory, "robot-code/hooks-and-triggers.mdx", "Condition.near(STATION_LEFT, 1.0)")
    timeline = sim.robot.timeline
    assert timeline.of("superstructure.goal=L4", "action"), "near(REEF_KR) held"
    assert timeline.of("intake.intake_command", "start"), "near(STATION_LEFT) held"


def test_rotation_targeting_passed_aim_starts_partway(sim_factory):
    """the rotation targeting reference's passed("reef") aim on its third leg,
    (2.70, 4.03) to (3.30, 2.60), starts about 0.70 m along, and no leg of
    the route gives up."""
    from wpimath.geometry import Translation2d

    sim = run_block(sim_factory, "reference/api/rotation-targeting.mdx",
                    'Condition.passed("reef")')
    assert not sim.robot.recorder.give_ups, "a leg of the page's route gave up"
    assert len(sim.robot.recorder.arrivals) == 3, "every leg of the page's route arrived"
    pose = aim_start(sim, 2)
    assert pose is not None, "the passed(reef) aim started"
    along = pose.translation().distance(Translation2d(2.70, 4.03))
    assert along > 0.4, f"the aim started {along:.2f} m along the leg"


def test_composer_zones_route_leaves_the_zone_it_starts_in(sim_factory):
    """the composer reference's zones route, run from inside protectedZone,
    which the route turns on with allow, drives out of it to its target."""
    from wpimath.geometry import Translation2d

    snippet = next(s for s in SNIPPETS.values()
                   if s.page == "reference/api/composer.mdx" and 'Zone.named("stagingArea")' in s.code)
    body = snippet.code[snippet.code.index("(Composer.start_at"):]
    route = snippet._replace(code=snippet.code.replace(body, "zones_route = " + body))
    sim = sim_factory(authoring_robot(route), station="Blue1").start()
    assert len(sim.robot.autos) == 1
    run_authoring(sim)
    assert not sim.robot.recorder.give_ups, "the leg planned"
    end = sim.robot.drive.get_pose().translation()
    assert end.distance(Translation2d(2.0, 1.5)) < 0.1, f"the route ended at {end}"


@pytest.mark.parametrize("lag_s", [0.02, 0.04, 0.06])
@pytest.mark.parametrize("alpha", [25.0, 55.0])
def test_regions_bump_crossing_under_a_stated_angular_limit(sim_factory, monkeypatch, alpha,
                                                            lag_s):
    """the regions reference's route, whose second leg crosses bumpLeft
    through a target facing 0 from a start facing pi, completes every leg on
    a robot that states an angular acceleration limit, at drivetrain lags
    from 20 to 60 ms."""
    import swerve
    stated = swerve.swerve_config
    monkeypatch.setattr(swerve, "swerve_config",
                        lambda: stated().with_limits(LimitsConfigs().max_angular_acceleration(alpha)))
    monkeypatch.setitem(swerve.SwerveDrive.__init__.__kwdefaults__, "lag_s", lag_s)
    sim = run_block(sim_factory, "reference/api/regions.mdx", "Pose2d(4.63, 5.56, 0.0)")
    assert Tempo.config().max_angular_acceleration_radps2 == alpha
    end = sim.robot.drive.get_pose().translation()
    assert end.distance(type(end)(3.0, 5.5)) < 0.1, f"the route ended at {end}"
