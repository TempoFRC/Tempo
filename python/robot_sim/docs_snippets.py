"""the Python code blocks of the docs site, and a robot to run each one in.

Each block is taken from ``website/src/content/docs``: every fenced
``python`` block, inside a ``<Fragment slot="python">`` tab or on its own.
Blocks inside a ``<Fragment slot="y2027">`` year pane are RobotPy 2027 code
and are left out, since the suite runs on RobotPy 2026.
Most are fragments that use a page's teaching poses (``REEF_IR``,
``STATION_LEFT``) and a team's own subsystems (``superstructure``,
``intake``). ``namespace`` supplies those free names: poses from the
REEFSCAPE 2025 pack the pages use, routes between them, and
subsystems whose methods make short commands that log when they run. The
names a block reads are found from its syntax tree, and only those are made,
so a block that defines a name defines it itself.
"""

from __future__ import annotations

import ast
import builtins
import enum
import math
import pathlib
import re
from typing import Dict, List, NamedTuple

REPOSITORY = pathlib.Path(__file__).resolve().parents[2]
DOCS = REPOSITORY / "website" / "src" / "content" / "docs"
REEFSCAPE = REPOSITORY / "website" / "public" / "examples" / "reefscape-2025.toml"

#: names only the bundled REBUILT 2026 pack has; a block naming one runs on it.
REBUILT_NAMES = ("bumpLeft", "bumpRight", "neutralZone", "allianceZone", "depot",
                 "REBUILT_2026", "GamePacks.")


class Snippet(NamedTuple):
    page: str
    line: int
    code: str

    @property
    def id(self) -> str:
        return f"{self.page}:{self.line}"


def snippets() -> List[Snippet]:
    found = []
    for path in sorted(DOCS.rglob("*.md*")):
        lines = path.read_text(encoding="utf-8").splitlines()
        inside = False
        start = 0
        body: List[str] = []
        slots: List[str] = []
        for number, line in enumerate(lines, 1):
            stripped = line.strip()
            if not inside:
                for match in re.finditer(r'<Fragment(?:\s+slot="([^"]*)")?[^>]*?(/?)>|</Fragment>', stripped):
                    if match.group(0) == "</Fragment>":
                        if slots:
                            slots.pop()
                    elif match.group(2) != "/":
                        slots.append(match.group(1) or "")
            # a fence may carry attributes after the language, such as a title.
            if not inside and re.match(r"```py(thon)?(\s|$)", stripped):
                inside, start, body = True, number, []
            elif inside and stripped.startswith("```"):
                inside = False
                if "y2027" not in slots:
                    found.append(Snippet(str(path.relative_to(DOCS)), start, "\n".join(body)))
            elif inside:
                body.append(line)
    return found


def free_names(code: str) -> List[str]:
    """the names ``code`` reads without binding them itself."""
    tree = ast.parse(code)
    bound, read = set(), []
    for node in ast.walk(tree):
        if isinstance(node, ast.Name):
            if isinstance(node.ctx, ast.Store):
                bound.add(node.id)
            elif node.id not in read:
                read.append(node.id)
        elif isinstance(node, (ast.FunctionDef, ast.ClassDef)):
            bound.add(node.name)
            if isinstance(node, ast.FunctionDef):
                for argument in node.args.args + node.args.kwonlyargs:
                    bound.add(argument.arg)
        elif isinstance(node, ast.Lambda):
            for argument in node.args.args:
                bound.add(argument.arg)
        elif isinstance(node, (ast.Import, ast.ImportFrom)):
            for alias in node.names:
                bound.add((alias.asname or alias.name).split(".")[0])
        elif isinstance(node, ast.comprehension):
            for target in ast.walk(node.target):
                if isinstance(target, ast.Name):
                    bound.add(target.id)
    return [name for name in read if name not in bound and not hasattr(builtins, name)]


def top_level_bindings(code: str) -> set:
    """the names and ``self.`` attributes ``code`` assigns or defines outside
    any def; imports do not count, since every block imports for itself."""
    bound = set()
    for node in ast.parse(code).body:
        targets = []
        if isinstance(node, (ast.Assign, ast.AnnAssign)):
            targets = node.targets if isinstance(node, ast.Assign) else [node.target]
        elif isinstance(node, (ast.FunctionDef, ast.ClassDef)):
            bound.add(node.name)
        for target in targets:
            for part in ast.walk(target):
                if isinstance(part, ast.Name):
                    bound.add(part.id)
                elif (isinstance(part, ast.Attribute) and isinstance(part.value, ast.Name)
                      and part.value.id == "self"):
                    bound.add(f"self.{part.attr}")
    return bound


def self_attributes_read(code: str) -> List[str]:
    """the ``self.`` attributes ``code`` reads and never assigns."""
    read, assigned = [], set()
    for node in ast.walk(ast.parse(code)):
        if (isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name)
                and node.value.id == "self"):
            name = f"self.{node.attr}"
            if isinstance(node.ctx, ast.Store):
                assigned.add(name)
            elif name not in read:
                read.append(name)
    return [name for name in read if name not in assigned]


def earlier_blocks(snippet: Snippet, every: List[Snippet]) -> List[Snippet]:
    """the blocks before ``snippet`` on its page that define a name it reads,
    each preceded by the blocks it needs in turn, in page order. A docs page
    is read top to bottom, so a block may use what an earlier one defined."""
    page = [s for s in every if s.page == snippet.page and s.line < snippet.line]
    needed: List[Snippet] = []

    def visit(block: Snippet) -> None:
        wanted = set(free_names(block.code)) | set(self_attributes_read(block.code))
        for earlier in reversed([s for s in page if s.line < block.line]):
            try:
                defines = top_level_bindings(earlier.code)
            except SyntaxError:
                continue
            hits = wanted & defines
            if hits and earlier not in needed:
                visit(earlier)
                needed.append(earlier)
                wanted -= hits
    visit(snippet)
    return sorted(needed, key=lambda s: s.line)


def wants_rebuilt(code: str) -> bool:
    return any(name in code for name in REBUILT_NAMES)


def page_pack(page: str):
    """the game pack TOML a page shows in full (one with a ``[meta]`` table),
    or None."""
    text = (DOCS / page).read_text(encoding="utf-8")
    for block in re.findall(r"```toml\n(.*?)```", text, flags=re.S):
        if "[meta]" in block and "[field]" in block:
            return block
    return None


def page_regions(page: str) -> str:
    """the ``[[regions]]`` TOML blocks a page adds to the pack it uses, joined,
    or an empty string."""
    text = (DOCS / page).read_text(encoding="utf-8")
    blocks = [block for block in re.findall(r"```toml\n(.*?)```", text, flags=re.S)
              if block.lstrip().startswith("[[regions]]")]
    return "\n".join(blocks)


# subsystems and commands


class Goal(enum.Enum):
    STOW = "STOW"
    DEPLOY = "DEPLOY"
    L4 = "L4"
    NET = "NET"


def _make_stub_types(timeline):
    import commands2
    import wpilib

    from mechanisms import _Logged

    class Stub(commands2.Subsystem):
        """a subsystem the docs name: ``has_*`` and ``is_*`` read False, ``set_goal``
        logs, and any other method makes a 0.1 s command that requires it."""

        def __init__(self, name: str) -> None:
            super().__init__()
            self.setName(name)
            self._name = name

        def _check(self, attribute: str):
            """a sensor that reads True from 1 s after it is first asked."""
            asked = self.__dict__.setdefault("_asked", {})

            def check(*_args) -> bool:
                now = wpilib.Timer.getTimestamp()
                first = asked.setdefault(attribute, now)
                return now - first >= 1.0
            check.__name__ = attribute
            return check

        def set_goal(self, goal) -> None:
            timeline.note(f"{self._name}.goal={getattr(goal, 'name', goal)}", "action")

        def __getattr__(self, attribute: str):
            if attribute.startswith("_"):
                raise AttributeError(attribute)
            if attribute.startswith(("has_", "is_")):
                return self._check(attribute)
            subsystem = self

            def factory(*args):
                detail = ", ".join(repr(arg) for arg in args) if args else None
                return _Logged(timeline, f"{self._name}.{attribute}", 0.1, subsystem, detail)
            factory.__name__ = attribute
            return factory

    return Stub, wpilib


def namespace(names: List[str], robot) -> Dict[str, object]:
    """the free ``names`` a block reads, made for ``robot``."""
    import commands2
    import commands2.button
    import wpilib
    from wpimath.geometry import Pose2d, Rotation2d, Translation2d

    import tempo
    from tempo import Alliance, Composer, PathFollower, Setlist, TempoAutos
    from tempo.angles import deg
    from tempo.rates import deg_per_sec

    Stub, _ = _make_stub_types(robot.timeline)
    pose = lambda x, y, d: Pose2d(x, y, Rotation2d.fromDegrees(d))  # noqa: E731
    poses = {
        "START_LEFT": pose(7.58, 5.85, 180), "START": pose(7.58, 5.85, 180),
        "START_CENTER": pose(7.58, 4.03, 180), "REEF_IR": pose(5.13, 5.14, -120),
        "REEF_KR": pose(3.85, 5.14, -60), "STATION_LEFT": pose(1.13, 7.00, 126),
        "REEF_G": pose(5.77, 4.03, 180), "BRANCH_G": pose(5.77, 4.03, 180),
        "CORAL_STATION": pose(1.13, 7.00, 126), "NET_SHOT": pose(7.6, 6.2, 0),
        "start": pose(7.58, 5.85, 180), "target": Translation2d(6.5, 2.0),
        "pickup": Translation2d(2.5, 6.0), "score": Translation2d(6.0, 2.5),
        "a": Translation2d(6.5, 6.5), "b": Translation2d(6.5, 2.0),
        "c": Translation2d(2.5, 1.5), "open_field": Translation2d(6.5, 6.5),
        "staging": Translation2d(2.5, 5.5), "midfield": Translation2d(6.5, 6.0),
        "scoring_pose": pose(5.13, 5.14, -120), "intake_station": pose(1.13, 7.00, 126),
        "trench_entry": Translation2d(6.5, 6.6), "trench_exit": Translation2d(3.5, 6.6),
        "gap_entry": Translation2d(6.5, 6.6), "gap_exit": Translation2d(3.5, 6.6),
        "destination": pose(1.13, 7.00, 126), "park_target": Translation2d(9.25, 5.0),
        "reef_orbit": Translation2d(3.2, 4.03), "REEF_CENTER": Translation2d(4.489, 4.026),
        "FL": Translation2d(0.28, 0.27), "FR": Translation2d(0.28, -0.27),
        "BL": Translation2d(-0.28, 0.27), "BR": Translation2d(-0.28, -0.27),
        "MAX_SPEED_MPS": 3.8,
    }

    def route_between(*stops, name=None):
        start = stops[0]
        route = (Composer.named(name).start_at(start) if name else Composer.start_at(start))
        route = route.origin_alliance(Alliance.BLUE)
        for stop in stops[1:]:
            route = route.to(stop)
        return route

    P = poses
    #: names a page defines inside a function that a later block reads.
    page_routes = {
        # testing-autos: the route of test_drive_to_the_reef.
        "robot-code/testing-autos.mdx": {
            "route": lambda: Composer.start_at(Pose2d(1.5, 6.5, 0.0))
            .origin_alliance(Alliance.BLUE).to(3.0, 6.0)},
    }
    #: names one block reads, keyed by page and a line of the block, where the
    #: block needs other values than the rest of its page.
    block_names = {
        # composer zones: the C++ suite's start and target. The start is inside
        # protectedZone, a zone the block turns on with allow, and the route
        # drives out of it.
        ("reference/api/composer.mdx", 'Zone.named("stagingArea")'): {
            "start": lambda: pose(6.3, 1.5, 0), "target": lambda: Translation2d(2.0, 1.5)},
    }
    routes = {
        # the route a page's earlier block left open on its last waypoint.
        "route": lambda: route_between(P["START_LEFT"], Translation2d(6.5, 6.5))
        .reset_odometry(True),
        # the headings guide's four aim lines, each on a route made like `route`.
        **{name: lambda: route_between(P["START_LEFT"], Translation2d(6.5, 6.5))
           .reset_odometry(True)
           for name in ("whole_leg", "from_halfway", "window", "near_reef")},
        "routine": lambda: route_between(P["START_LEFT"], P["REEF_IR"]).reset_odometry(True),
        "to_reef_ir": lambda: route_between(P["START_LEFT"], P["REEF_IR"]).reset_odometry(True),
        "left_to_ir": lambda: route_between(P["START_LEFT"], P["REEF_IR"]).reset_odometry(True),
        "to_station": lambda: route_between(P["REEF_IR"], P["STATION_LEFT"]),
        "ir_to_station": lambda: route_between(P["REEF_IR"], P["STATION_LEFT"]),
        "station_to_kr": lambda: route_between(P["STATION_LEFT"], P["REEF_KR"]),
        "pickup_to_kr": lambda: route_between(pose(2.5, 6.0, 180), P["REEF_KR"]),
        "ir_to_pickup": lambda: route_between(P["REEF_IR"], pose(2.5, 6.0, 180)),
        "pickup_to_station": lambda: route_between(pose(2.5, 6.0, 180), P["STATION_LEFT"]),
        "ir_to_kr": lambda: route_between(P["REEF_IR"], Translation2d(6.5, 6.5),
                                          Translation2d(2.5, 6.0), P["REEF_KR"]),
        "approach": lambda: route_between(P["START_CENTER"], P["REEF_G"]).reset_odometry(True),
        "to_reef": lambda: route_between(P["START_CENTER"], P["REEF_G"]).reset_odometry(True),
        "taxi_route": lambda: route_between(P["START_CENTER"], Translation2d(6.0, 2.0)),
        "left_3_coral": lambda: route_between(P["START_LEFT"], P["REEF_IR"],
                                              P["STATION_LEFT"], P["REEF_KR"]),
        "park_route": lambda: route_between(pose(8.3, 5.0, 0)),
        "reef_route": lambda: route_between(pose(5.8, 3.0, 90)),
        "local_route": lambda: route_between(pose(6.5, 3.0, 90)),
        "LEFT_CORAL": lambda: Setlist.named("Left coral").drive(
            route_between(P["START_LEFT"], P["REEF_IR"]).reset_odometry(True)),
        "left_coral": lambda: Setlist.named("Left coral").drive(
            route_between(P["START_LEFT"], P["REEF_IR"]).reset_odometry(True)),
        "two_piece": lambda: Setlist.named("Two Piece").drive(
            route_between(P["START_CENTER"], P["REEF_G"]).reset_odometry(True)),
    }

    class RobotState:
        def reef_target(self):
            return Translation2d(4.489, 4.026)

        def target_angle(self):
            return math.radians(30)

    class Reef:
        def nearest_branch(self, _pose):
            return P["REEF_G"]

    class Logger:
        def __init__(self):
            self.records = {}

        def record(self, key, value):
            self.records[key] = value

    class MyFollower(PathFollower):
        def compute(self, ctx):
            return ctx.suggested

    def sink(_key, _value):
        pass

    def runtime():
        auto = route_between(P["START_LEFT"], P["REEF_IR"])._new_runtime_for_testing()
        return auto

    made: Dict[str, object] = {}
    own = dict(page_routes.get(getattr(robot, "page", ""), {}))
    for (page, line), values in block_names.items():
        if page == getattr(robot, "page", "") and line in getattr(robot, "code", ""):
            own.update(values)
    for name in names:
        if name in own:
            made[name] = own[name]()
        elif name in poses:
            made[name] = poses[name]
        elif name in routes:
            made[name] = routes[name]()
        elif name in ("superstructure", "intake", "leds", "coral", "vision", "arm",
                      "intake_subsystem"):
            made[name] = robot.subsystem(name)
        elif name == "drive":
            made[name] = robot.drive
        elif name in ("deploy_intake", "stow_intake", "score_arm", "shoot", "score_preload",
                      "collect_coral", "score_second", "score_command"):
            made[name] = robot.subsystem("Robot").__getattr__(name)()
        elif name == "Goal":
            made[name] = Goal
        elif name == "Color":
            made[name] = wpilib.Color
        elif name == "robot_state":
            made[name] = RobotState()
        elif name == "reef":
            made[name] = Reef()
        elif name in ("driver", "controller"):
            made[name] = commands2.button.CommandXboxController(0)
        elif name == "auto_chooser":
            from tempo import _wpi_compat
            made[name] = _wpi_compat.sendable_chooser()
        elif name == "logger":
            made[name] = Logger()
        elif name == "MyFollower":
            made[name] = MyFollower
        elif name == "follower":
            made[name] = lambda ctx: ctx.suggested
        elif name in ("sink", "network_tables_sink"):
            made[name] = sink
        elif name == "NetworkTablesSink":
            # the ready-made sink the logging guide prints, as a team copies it.
            copied: Dict[str, object] = {}
            exec(next(block.code for block in snippets()
                      if block.page == "robot-code/logging-sink.mdx"
                      and "class NetworkTablesSink" in block.code), copied)
            made[name] = copied["NetworkTablesSink"]
        elif name == "auto_factory":
            made[name] = runtime
        elif name in ("auto",):
            made[name] = runtime()
        elif name in ("now_s", "now"):
            made[name] = wpilib.Timer.getTimestamp()
        elif name == "pose":
            made[name] = robot.drive.get_pose()
        elif name == "AllianceFlipUtil":
            made[name] = type("AllianceFlipUtil", (), {"should_flip": staticmethod(lambda: False)})
        elif name in ("swerve",):
            from swerve import swerve_config
            made[name] = swerve_config()
        elif name == "footprint":
            from tempo import RobotFootprint
            made[name] = RobotFootprint.square(0.89)
        elif name == "differential_config":
            from tempo.config import TankConfigs, TankSideConfigs
            from wpimath.system.plant import DCMotor
            side = (TankSideConfigs().motor(DCMotor.krakenX60FOC(1)).motor_count(2).ratio(8.45)
                    .wheel_radius(0.0762).stator_current_limit(60.0))
            made[name] = TankConfigs().left(side).right(side).top_speed(5.2).track_width(0.6)
        elif name == "DCMotor":
            from wpimath.system.plant import DCMotor
            made[name] = DCMotor
        elif name == "pack":
            from tempo import GamePack, GamePacks
            made[name] = GamePack.bundled(GamePacks.REBUILT_2026)
        elif name == "replanner":
            from tempo import Replanner, Tempo
            made[name] = Replanner.build(Tempo.pack(), Tempo.config(), Alliance.BLUE, None,
                                         robot.drive.get_pose(), Translation2d(3.0, 6.0),
                                         wpilib.Timer.getTimestamp())
        elif name == "PACK_PATH":
            made[name] = REEFSCAPE
        elif name.startswith("set_") and name.endswith("_velocity"):
            made[name] = lambda _speed: None
        elif name == "self":
            made[name] = robot
        elif name in tempo.__all__ or name in ("Setlist", "Step", "DriveStep"):
            made[name] = getattr(tempo, name)
        elif name in ("Pose2d", "Rotation2d", "Translation2d"):
            made[name] = {"Pose2d": Pose2d, "Rotation2d": Rotation2d,
                          "Translation2d": Translation2d}[name]
        elif name == "deg":
            made[name] = deg
        elif name == "deg_per_sec":
            made[name] = deg_per_sec
        elif name == "math":
            made[name] = math
        elif name == "commands2":
            made[name] = commands2
        elif name == "TempoAutos":
            made[name] = TempoAutos
    return made
