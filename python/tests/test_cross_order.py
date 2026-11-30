"""ordered, stackable ``cross(Terrain)`` terrain crossings.

crossings accumulate in call order per segment and reset after segment commit."""

from __future__ import annotations

import pytest

from tempo import Tempo, Alliance, Terrain
from tempo._geometry import _Point, _Pose
from tempo.units import inches


def test_cross_accumulates_ordered(terrain_pack):
    c = Tempo.composer(_Pose(1.0, 5.0, 0.0)).origin_alliance(Alliance.BLUE)
    c.to(_Point(9.0, 5.0)) \
        .cross(Terrain.named("bumpLeft")) \
        .cross(Terrain.named("bumpRight").crossing_depth(inches(3)))
    auto = c._new_runtime_for_testing()
    seg = auto._segments_view()[0]
    assert len(seg.crossings) == 2
    assert seg.crossings[0][0] == "bumpLeft"
    assert seg.crossings[0][1] == pytest.approx(0.0, abs=1e-9)
    assert seg.crossings[1][0] == "bumpRight"
    assert seg.crossings[1][1] == pytest.approx(0.1524, abs=1e-4)  # 6 in


def test_cross_resets_after_to(terrain_pack):
    c = Tempo.composer(_Pose(1.0, 5.0, 0.0)).origin_alliance(Alliance.BLUE)
    c.to(_Point(9.0, 5.0)).cross(Terrain.named("bumpLeft"))
    c.to(_Point(15.0, 5.0))
    auto = c._new_runtime_for_testing()
    segs = auto._segments_view()
    assert len(segs[0].crossings) == 1
    assert segs[1].crossings == [], "crossings must not carry over to the next segment"
