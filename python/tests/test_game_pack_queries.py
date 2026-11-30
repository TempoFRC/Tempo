"""Spatial queries on GamePack: field dims, point-in-obstacle/zone."""

from __future__ import annotations

import math

from tempo import GamePack, Alliance
from tempo._geometry import _Point

_PACK = """
[meta]
name = "Queries"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 16.54
widthM = 8.07
origin = "alwaysBlue"

[[field.obstacles]]
id = "hubBlue"
type = "rectangle"
minM = [2.0, 3.0]
maxM = [2.6, 5.07]
alliance = "blue"

[[field.obstacles]]
id = "pole"
type = "circle"
centerM = [8.27, 4.035]
radiusM = 0.2
alliance = "neutral"

[[field.zones]]
id = "allianceZoneBlue"
type = "rectangle"
minM = [0.0, 0.0]
maxM = [4.0, 8.07]

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [8.27, 4.035]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"""


def test_field_dimensions():
    with GamePack.from_toml(_PACK) as pack:
        assert pack.field_length_m() == 16.54
        assert pack.field_width_m() == 8.07


def test_point_in_obstacle():
    with GamePack.from_toml(_PACK) as pack:
        assert pack.point_in_obstacle(_Point(2.3, 4.0), Alliance.BLUE)
        # physical structures are always active (§5.1): the planner
        # routes every alliance around the blue hub, and this query agrees.
        assert pack.point_in_obstacle(_Point(2.3, 4.0), Alliance.RED)  # blue hub
        assert pack.point_in_obstacle(_Point(8.27, 4.035), Alliance.RED)  # neutral pole
        assert not pack.point_in_obstacle(_Point(12.0, 1.0), Alliance.BLUE)


def test_point_in_zone():
    with GamePack.from_toml(_PACK) as pack:
        assert pack.point_in_zone(_Point(1.0, 4.0), "allianceZoneBlue")
        assert not pack.point_in_zone(_Point(10.0, 4.0), "allianceZoneBlue")
        assert not pack.point_in_zone(_Point(1.0, 4.0), "noSuchZone")
