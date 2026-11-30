"""Route coordinates are bounds-checked against the pack at authoring.

left unchecked they plan and drive: ``.to(field_length + 12, 4.03)`` plans,
drives into the east wall and reports the leg "completed" metres from its
target, and ``start_at(-2.0, -1.0)`` drives to a metres-wide final error
against the west wall. The slack is one robot circumradius, because a robot
legitimately starts with its bumpers over the line.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from tempo.composer import Composer
from tempo.tempo_facade import Tempo
from tempo._geometry import _Point, _Pose

from .conftest import _make_test_config, _native_available, _setup_facade

ROUTE_BOUNDS = json.loads(
    (Path(__file__).resolve().parents[2] / "tests/fixtures/api/routeBounds.json").read_text())


def test_off_field_route_poses_are_rejected_at_authoring(minimal_pack):
    length_m = Tempo.pack().field_length_m()
    width_m = Tempo.pack().field_width_m()

    off_target = Composer.start_at(_Pose(1, 2, 0))
    with pytest.raises(ValueError, match="off the field") as target:
        off_target.to(length_m + 12.0, 4.03)
    assert "target x" in str(target.value)
    # the rejected target must not have opened a leg for the next to(...) to commit.
    off_target.to(6, 2)
    assert len(off_target._new_runtime_for_testing()._segments_view()) == 1

    with pytest.raises(ValueError, match="start pose x"):
        Composer.start_at(_Pose(-2.0, -1.0, 0))

    with pytest.raises(ValueError, match="target y"):
        Composer.start_at(_Pose(1, 2, 0)).to(4.0, width_m + 3.0)
    with pytest.raises(ValueError, match="off the field"):
        Composer.start_at(_Pose(1, 2, 0)).to(math.nan, 2.0)
    with pytest.raises(ValueError, match="off the field"):
        Composer.start_at(_Pose(1, 2, 0)).to(_Point(4.0, -math.inf))

    # the slack is one robot circumradius (0.46 m in this fixture's config).
    # Just inside it authors; just outside it does not.
    slack = Tempo.config().resolved_footprint().circumradius_m
    inside = slack - 0.05
    (Composer.start_at(_Pose(-inside, 2, 0))
        .to(length_m + inside, width_m + inside)
        ._new_runtime_for_testing())
    with pytest.raises(ValueError, match="start pose x"):
        Composer.start_at(_Pose(-(slack + 0.05), 2, 0))


def test_a_pack_less_tempo_does_not_bound_check():
    """with no pack there is nothing to measure against, so a route composed
    between configure(...) and the pack load is unchecked; the serializer
    refuses at freeze."""
    from .conftest import _make_test_config

    Tempo.reset_for_testing()
    Tempo._active_config = _make_test_config()
    try:
        assert not Tempo.is_ready()
        Composer.start_at(_Pose(-5.0, -5.0, 0)).to(100.0, 100.0).to(120.0, 120.0)
    finally:
        Tempo.reset_for_testing()


def test_composing_without_a_config_is_refused_on_the_first_verb():
    """Speed.FULL is a fraction of the robot's own limits, so no leg can be
    committed without them. Java refuses in startAt; refuse there too, rather
    than on whichever later verb happens to close the first leg."""
    Tempo.reset_for_testing()
    with pytest.raises(RuntimeError, match=r"call Tempo\.configure\(\.\.\.\) first"):
        Composer.start_at(_Pose(1.0, 2.0, 0))


@pytest.mark.parametrize("case", ROUTE_BOUNDS["cases"], ids=lambda case: case["name"])
def test_every_shared_route_bounds_case_is_decided_as_recorded(case):
    """the field is the pack's coordinate bounds, so a fieldCenter pack takes
    negative coordinates. The cases are tests/fixtures/api/routeBounds.json,
    which the Java and C++ suites read too."""
    if not _native_available():
        pytest.skip("libtempo_core not available")
    from dataclasses import replace

    from tempo.game_pack import GamePack

    Tempo.reset_for_testing()
    pack = GamePack.from_toml("\n".join(ROUTE_BOUNDS["packs"][case["pack"]]) + "\n")
    _setup_facade(replace(_make_test_config(), robot_radius_m=ROUTE_BOUNDS["robotRadiusM"]), pack)
    try:
        def author():
            route = Composer.start_at(_Pose(case["start"][0], case["start"][1], 0))
            if "target" in case:
                route.to(case["target"][0], case["target"][1])

        if case["refused"] is None:
            author()
            return
        with pytest.raises(ValueError) as refused:
            author()
        message = str(refused.value)
        assert f"route {case['refused']} = " in message
        assert "off the field" in message
        center_phrase = ROUTE_BOUNDS["messages"]["fieldCenter"]
        assert (center_phrase in message) == (case["pack"] == "fieldCenter"), message
    finally:
        pack.close()
        Tempo.reset_for_testing()
