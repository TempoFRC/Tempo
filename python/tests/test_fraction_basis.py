"""``tests/fixtures/api/fractionBasis.json``: an aim started at a fraction arms
where the robot has covered that fraction of the distance along the planned
path, the point the core, the other bindings and the editor place it at. The
straight leg accelerates from rest and brakes to a stop, so a fraction of its
duration would arm 0.25 and 0.75 well inside the slow ends. Mirrors the Java
``FractionBasisTest`` and the C++ ``FractionBasisTest``."""

from __future__ import annotations

import json
import math
from pathlib import Path

from .conftest import requires_native

_FIXTURE = Path(__file__).resolve().parents[2] / "tests/fixtures/api/fractionBasis.json"
_TICK_S = 0.002
_TURNED_RAD = 1.0


@requires_native
def test_aims_arm_where_the_shared_fractions_of_the_path_land():
    from tempo._heading_spec import HeadingSpec
    from tempo._aim import Aim
    from tempo.alliance import Alliance
    from tempo.config import _ResolvedConfig
    from tempo.game_pack import GamePack
    from tempo.replanner import Replanner
    from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints
    from tempo._geometry import _Point, _Pose, as_pose

    fixture = json.loads(_FIXTURE.read_text())
    tolerance = fixture["toleranceM"]
    leg = fixture["leg"]
    start = _Pose(leg["start"][0], leg["start"][1], 0.0)
    end = _Point(leg["end"][0], leg["end"][1])
    config = _ResolvedConfig(
        replan_settings=ReplanSettings.defaults().disabled(),
        constraints=TrajectoryConstraints(4.0, 2.0, 8.0, 0.0, 0.0),
        gains=FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1),
        robot_radius_m=0.3,
    )
    with GamePack.from_toml(leg["packToml"]) as pack:
        for case in leg["cases"]:
            fraction = case["fraction"]
            aims = [Aim.heading(_TURNED_RAD).from_(fraction)]
            with Replanner.build(pack, config, Alliance.NEUTRAL, HeadingSpec.hold(0.0),
                                 start, end, 0.0, aims=aims) as replanner:
                armed = None
                t = 0.0
                while t < 20.0 and armed is None:
                    pose = replanner.target_pose(t)
                    assert pose is not None
                    if abs(replanner.tick(pose, t).omega) > 1e-6:
                        armed = pose
                        assert replanner._leg_distance_fraction(as_pose(pose), t) >= fraction
                    t += _TICK_S
                assert armed is not None, f"the aim at {fraction} never armed"
                off = math.hypot(armed.x - case["point"][0], armed.y - case["point"][1])
                assert off <= tolerance, (
                    f"the aim at {fraction} armed at ({armed.x}, {armed.y}), "
                    f"{off} m from {case['point']}")
