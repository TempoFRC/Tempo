"""the terrain caps of ``tests/fixtures/api/terrainCaps.json``, which the Java
and C++ bindings replay too (RouteConfigHandleTest, test_terrain_crossing.cpp):
``cap_for`` and the ``capMps`` the core writes for each crossing."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from .conftest import _make_test_config, _native_available, _setup_facade

_TABLE = json.loads((Path(__file__).parent.parent.parent / "tests" / "fixtures" / "api"
                     / "terrainCaps.json").read_text())

# "block" and "small" on the (1,4) -> (15,4) line, one leg crossing each
_PACK = """
[meta]
name = "T"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"

[[terrain]]
id = "block"
shape = "rectangle"
minM = [7.0, 2.0]
maxM = [9.0, 6.0]
alliance = "neutral"

[[terrain]]
id = "small"
shape = "rectangle"
minM = [11.0, 3.5]
maxM = [11.5, 4.5]
alliance = "neutral"
"""


def _number(value) -> float:
    return float(value) if isinstance(value, str) else value


def _terrain(case):
    from tempo import TerrainConfigs
    terrain = TerrainConfigs()
    if case["default"] is not None:
        terrain = terrain.default_cap(_number(case["default"]))
    for key in ("caps", "then"):
        for terrain_id, cap in case.get(key, {}).items():
            terrain = terrain.cap(terrain_id, _number(cap))
    return terrain


@pytest.mark.parametrize("case", _TABLE["cases"], ids=lambda c: c["name"])
def test_cap_for_resolves_as_the_fixture(case):
    terrain = _terrain(case)
    for terrain_id, cap in case["expected"].items():
        resolved = terrain.cap_for(terrain_id)
        if cap is None:
            assert resolved == math.inf, terrain_id
        else:
            assert resolved == cap, terrain_id


@pytest.fixture
def caps_pack():
    if not _native_available():
        pytest.skip("libtempo_core not available")
    from tempo.game_pack import GamePack
    from tempo.tempo_facade import Tempo
    pack = GamePack.from_toml(_PACK)
    yield pack
    if pack._handle:
        pack.close()
    Tempo.reset_for_testing()


@pytest.mark.parametrize("case", _TABLE["cases"], ids=lambda c: c["name"])
def test_routes_carry_the_fixture_caps(case, caps_pack):
    import dataclasses
    from tempo import Alliance, Tempo, Terrain
    from tempo._geometry import _Point, _Pose

    _setup_facade(dataclasses.replace(_make_test_config(), terrain=_terrain(case)), caps_pack)
    composer = Tempo.composer(_Pose(1.0, 4.0, 0.0)).origin_alliance(Alliance.NEUTRAL)
    composer.to(_Point(10.0, 4.0)).cross(Terrain.named("block"))
    composer.to(_Point(15.0, 4.0)).cross(Terrain.named("small"))
    route = json.loads(composer._new_runtime_for_testing()._serialized_route())
    for leg in route["segments"]:
        crossing = leg["crossings"][0]
        cap = case["expected"][crossing["id"]]
        if cap is None:
            assert "capMps" not in crossing, crossing
        else:
            assert crossing["capMps"] == cap, crossing


# values a TerrainConfigs constructed directly can hold that the copy
# methods never store: a None entry or default is unset, and a bool reads as its number,
# in cap_for and in the caps the core reads alike.
_DIRECT = [
    ("noneEntry", (0.5, {"block": None}), {"block": 0.5, "small": 0.5}),
    ("boolEntry", (0.5, {"block": True}), {"block": 1.0, "small": 0.5}),
    ("noneDefault", (None, {"small": 1.5}), {"block": None, "small": 1.5}),
    ("boolDefault", (True, {"small": 1.5}), {"block": 1.0, "small": 1.5}),
]


@pytest.mark.parametrize("name,args,expected", _DIRECT, ids=[d[0] for d in _DIRECT])
def test_a_directly_built_config_resolves_alike_on_every_path(name, args, expected, caps_pack):
    import dataclasses
    from tempo import Alliance, Tempo, Terrain, TerrainConfigs
    from tempo._geometry import _Point, _Pose

    terrain = TerrainConfigs(*args)
    for terrain_id, cap in expected.items():
        assert terrain.cap_for(terrain_id) == (math.inf if cap is None else cap), terrain_id
    _setup_facade(dataclasses.replace(_make_test_config(), terrain=terrain), caps_pack)
    composer = Tempo.composer(_Pose(1.0, 4.0, 0.0)).origin_alliance(Alliance.NEUTRAL)
    composer.to(_Point(10.0, 4.0)).cross(Terrain.named("block"))
    composer.to(_Point(15.0, 4.0)).cross(Terrain.named("small"))
    route = json.loads(composer._new_runtime_for_testing()._serialized_route())
    for leg in route["segments"]:
        crossing = leg["crossings"][0]
        cap = expected[crossing["id"]]
        if cap is None:
            assert "capMps" not in crossing, crossing
        else:
            assert crossing["capMps"] == cap, crossing
