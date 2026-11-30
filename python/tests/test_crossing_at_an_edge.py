"""a crossing whose terrain lies off the leg's straight line is planned through
the edge point nearest that line, so the robot's center passes the terrain's
corner without standing inside it. ``SimRun`` ends that leg on arrival, as the
robot does, instead of waiting out the settle watchdog. Mirrors the Rust
``crossing_at_an_edge`` case and the Java ``TerrainCrossingTest`` case."""

import math
from dataclasses import replace

from .conftest import _make_test_config, _setup_facade, requires_native

# a pad at [4, 6] x [4, 6]; the leg from (2, 7) to (8, 6.5) passes about 0.65 m above
# it, so its crossing point is the corner at (6, 6).
_PACK = """
[meta]
name = "edge"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"

[[terrain]]
id = "pad"
shape = "rectangle"
minM = [4.0, 4.0]
maxM = [6.0, 6.0]
"""


@requires_native
def test_a_crossing_at_the_terrain_edge_ends_on_arrival():
    from tempo import Composer, Terrain, Tempo
    from tempo._geometry import _Point, _Pose
    from tempo.game_pack import GamePack
    from tempo.sim import SimRun
    from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints

    pack = GamePack.from_toml(_PACK)
    # a krakenX60 swerve's derived limits and lag, with which the robot stays
    # off the pad's corner; the plain test config tracks onto it
    _setup_facade(replace(
        _make_test_config(),
        robot_radius_m=0.476,
        constraints=TrajectoryConstraints(4.8, 4.0, 11.772, 0.0, 0.0),
        gains=FollowerGains(8.0, 0.0, 0.0, 6.0, 0.0, 0.0),
        follower_latency_s=0.0314,
        replan_settings=replace(ReplanSettings.defaults(), tracking_error_threshold_m=0.19),
    ), pack)
    try:
        route = (Composer.start_at(_Pose(2.0, 7.0, 0.0))
                 .to(_Point(8.0, 6.5))
                 .cross(Terrain.named("pad")))
        run = SimRun.of(route).go()
        on_pad = [f for f in run.frames if 4.0 <= f._pose.x_m <= 6.0 and 4.0 <= f._pose.y_m <= 6.0]
        assert not on_pad, "the case needs a robot whose center never stands on the pad"
        arrived = next(f.time_s for f in run.frames
                       if math.hypot(f._pose.x_m - 8.0, f._pose.y_m - 6.5) <= 0.05)
        # owing the crossing, the leg ended 1 s after its last centimetre of
        # progress, on the settle watchdog
        assert run.duration_s - arrived <= 0.3, (run.duration_s, arrived)
    finally:
        if pack._handle:
            pack.close()
        Tempo.reset_for_testing()
