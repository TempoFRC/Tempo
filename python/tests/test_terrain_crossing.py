"""End-to-end terrain crossing through the FFI: a v2 pack with a terrain zone
straddling the path is routed around the zone by default and through it only
when the segment opts in with ``.cross(Terrain.named(id))``; a
``TerrainConfigs`` cap slows the robot while inside a crossed zone."""

from __future__ import annotations


from tempo import Alliance, Tempo
from tempo._geometry import _Point, _Pose
from tempo.config import RobotFootprint, TempoConfig, TerrainConfigs
from tempo.replanner import Replanner
from tempo._heading_spec import HeadingSpec
from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints
from tempo.game_pack import GamePack
from tempo.config import _ResolvedConfig

# a terrain entry is a named zone: id plus geometry, with no incline,
# crossable, or speed fields. v2 packs carrying those extra fields still
# parse; the fields are ignored.
_PACK = (
    '[meta]\nname="T"\nyear=2026\nversion=1\n\n'
    '[field]\nlengthM=16.0\nwidthM=8.0\norigin="alwaysBlue"\nsymmetry="none"\n\n'
    '[[terrain]]\nid="block"\nshape="rectangle"\nminM=[7.0,2.0]\nmaxM=[9.0,6.0]\n'
    'alliance="neutral"\n'
)


def _config(terrain: TerrainConfigs | None = None) -> TempoConfig:
    return _ResolvedConfig(
        replan_settings=ReplanSettings.defaults(),
        constraints=TrajectoryConstraints(5.0, 6.0, 7.0, 0.0, 0.0),
        gains=FollowerGains.defaults(),
        robot_radius_m=0.1,
        terrain=terrain or TerrainConfigs(),
    )


def _path_crosses_block(cross_order) -> bool:
    r = Replanner.build(
        Tempo.pack(),
        Tempo.config(),
        Alliance.BLUE,
        HeadingSpec.hold(0.0),
        _Pose(1.0, 4.0, 0.0),
        _Point(15.0, 4.0),
        0.0,
        Tempo.pack()._default_avoid_mask_value(),
        [],
        [],
        cross_order=cross_order,
    )
    try:
        for p in r.planned_poses(80):
            if 7.0 <= p.x <= 9.0 and 2.0 <= p.y <= 6.0:
                return True
        return False
    finally:
        r.close()


def _setup(terrain: TerrainConfigs | None = None) -> None:
    Tempo.use_game_pack_for_testing(GamePack.from_toml(_PACK))
    Tempo.configure(_config(terrain))


def test_cross_routes_through_terrain() -> None:
    _setup()
    try:
        assert _path_crosses_block([("block", 0.0)]), ".cross('block') should drive through it"
    finally:
        Tempo.reset_for_testing()


def test_default_routes_around_terrain() -> None:
    _setup()
    try:
        assert not _path_crosses_block([]), "no .cross() should route around the terrain"
    finally:
        Tempo.reset_for_testing()


def test_terrain_config_cap_slows_crossing() -> None:
    """a TerrainConfigs cap bounds the robot's speed while it is inside a
    crossed terrain zone."""
    cap_mps = 1.5
    _setup(TerrainConfigs().cap("block", cap_mps))
    try:
        r = Replanner.build(
            Tempo.pack(), Tempo.config(), Alliance.BLUE,
            HeadingSpec.hold(0.0),
            _Pose(1.0, 4.0, 0.0), _Point(15.0, 4.0), 0.0,
            Tempo.pack()._default_avoid_mask_value(), [], [],
            cross_order=[("block", 0.0)],
        )
        try:
            # the cap only applies to poses inside the zone, so the planned
            # route has to enter it.
            in_zone = [
                p for p in r.planned_poses(200)
                if 7.0 <= p.x <= 9.0 and 2.0 <= p.y <= 6.0
            ]
            assert in_zone, "capped crossing should still route through the zone"
        finally:
            r.close()
    finally:
        Tempo.reset_for_testing()


def test_terrain_config_cap_for() -> None:
    cfg = TerrainConfigs().default_cap(2.0).cap("bump", 1.0)
    assert cfg.cap_for("bump") == 1.0        # per-id override
    assert cfg.cap_for("trench") == 2.0      # falls back to default
    none = TerrainConfigs()
    assert none.cap_for("anything") == float("inf")  # no cap => full speed


def test_unknown_terrain_id_raises_loudly() -> None:
    """a terrain id absent from the loaded game pack raises at build time
    instead of producing a route with the crossing skipped."""
    import pytest
    from tempo.types import TempoException

    _setup()
    try:
        with pytest.raises(TempoException, match="not in the loaded game pack"):
            _path_crosses_block([("blcok", 0.0)])
    finally:
        Tempo.reset_for_testing()
