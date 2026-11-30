"""which route steps of a Setlist link to the route step after them, by the
shapes of ``tests/fixtures/api/setlistLinks.json``, and which joins end at rest
for the next route's first crossing, by the ``exitStops`` cases of
``tests/fixtures/sequencing/routeJoins.json``. Mirrors the Java
``SetlistLinksTest`` and the C++ ``SetlistLinks`` tests."""

import json
import math
import pathlib

import pytest

# the robotpy stack is optional; CI installs pytest only.
pytest.importorskip("commands2")

from tempo import Composer, GamePack, Setlist, Tempo, Terrain
from tempo._geometry import _Pose

from ._robotpy import UserCommand  # noqa: E402
from ._setlist_harness import harness  # noqa: F401  (fixture)

_FIXTURES = pathlib.Path(__file__).resolve().parents[2] / "tests" / "fixtures"


class _Step(UserCommand):
    """a command that is no drive: it ends on its second loop."""

    def __init__(self):
        super().__init__()
        self.loops = 0

    def initialize(self):
        self.loops = 0

    def execute(self):
        self.loops += 1

    def isFinished(self):
        return self.loops >= 2


class _Shapes:
    """builds a Setlist from a fixture shape, each drive a route of its own."""

    def __init__(self):
        self.drives = 0

    def path(self):
        y = 2.0 + self.drives
        self.drives += 1
        return Composer.start_at(_Pose(2, y, 0)).to(_Pose(4, y, 0))

    def member(self, shape):
        if shape == "path":
            return self.path()
        if shape == "cmd":
            return _Step()
        if "nested" in shape:
            return self.nested(shape)
        piece = Setlist()
        self.add(piece, shape)
        return piece

    def nested(self, shape):
        piece = Setlist()
        for step in shape["nested"]:
            self.add(piece, step)
        if shape["finally"]:
            piece.finally_do(lambda: None)
        return piece

    def add(self, setlist, shape):
        if shape == "path":
            setlist.drive(self.path())
        elif shape == "cmd":
            setlist.then(_Step())
        elif shape == "wait":
            setlist.wait(0.1)
        elif "nested" in shape:
            setlist.then(self.nested(shape))
        elif "when" in shape:
            yes, no = shape["when"]
            setlist.when(lambda: True, self.member(yes)).otherwise(self.member(no))
        else:
            (kind, members), = shape.items()
            getattr(setlist, kind)(*[self.member(member) for member in members])


def test_every_shape_links_the_drives_the_table_says(harness):
    cases = json.loads((_FIXTURES / "api" / "setlistLinks.json").read_text())["cases"]
    assert len(cases) >= 20
    for case in cases:
        shapes = _Shapes()
        setlist = Setlist.named(case["name"])
        for step in case["shape"]:
            shapes.add(setlist, step)
        assert setlist._links_for_testing() == [tuple(link) for link in case["links"]], \
            case["name"]


def test_a_route_ends_at_rest_before_a_first_leg_that_stops_for_a_crossing_heading(
        harness, monkeypatch):
    stops = json.loads((_FIXTURES / "sequencing" / "routeJoins.json").read_text())["exitStops"]
    terrain = stops["terrain"]
    toml = ("[meta]\nname = \"SetlistLinks\"\nyear = 2026\nversion = 1\n"
            "tempoVersion = \"^1.0\"\n[field]\nlengthM = 20.0\nwidthM = 20.0\n"
            "origin = \"alwaysBlue\"\nsymmetry = \"none\"\n[[terrain]]\nid = \"%s\"\n"
            "shape = \"rectangle\"\nminM = %s\nmaxM = %s\n"
            % (terrain["id"], terrain["minM"], terrain["maxM"]))
    with GamePack.from_toml(toml) as pack:
        monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: pack))
        monkeypatch.setattr(Tempo, "_active_pack", pack)
        first_start, first_target = stops["first"]["start"], stops["first"]["target"]
        next_start, next_target = stops["next"]["start"], stops["next"]["target"]
        for case in stops["cases"]:
            harness.ticks.clear()
            harness.writes.clear()
            first = (Composer.start_at(_Pose(*first_start)).to(*first_target)
                     .reset_odometry(True))
            heading = case["legHeading"]
            start = Composer.start_at(_Pose(*next_start))
            leg = (start.to(*next_target) if heading is None
                   else start.to(_Pose(next_target[0], next_target[1], heading)))
            crossing = case["crossing"]
            if crossing is not None:
                named = Terrain.named(terrain["id"])
                if crossing["target"] is not None:
                    named = named.target(*crossing["target"], heading_rad=crossing["heading"])
                leg = leg.cross(named)
            harness.place(_Pose(*first_start))
            root = Setlist.named(case["name"]).drive(first).drive(leg).command()
            assert harness.run(root, max_s=30.0), case["name"]
            near = [math.hypot(tick.speeds.vx, tick.speeds.vy) for tick in harness.ticks
                    if abs(tick.pose.x - next_start[0]) < 0.1]
            assert near, f"{case['name']}: the robot never reached the join"
            if case["flows"]:
                assert min(near) > 0.5, f"{case['name']}: the robot slowed to {min(near)} m/s"
            else:
                assert min(near) < 0.05, f"{case['name']}: the robot passed at {min(near)}"
