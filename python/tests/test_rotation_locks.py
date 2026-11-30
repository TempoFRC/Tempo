"""Rotation Lock and Key authoring, read from tests/fixtures/api/rotationLocks.json."""

import json
import math
from pathlib import Path

import pytest

from tempo.composer import Composer
from tempo._geometry import _Pose, _Point

from .conftest import _resolved_segments


@pytest.fixture(autouse=True)
def _configured():
    import tempo.tempo_facade as facade
    from .conftest import _make_test_config
    previous = facade.Tempo._active_config
    facade.Tempo._active_config = _make_test_config()
    yield
    facade.Tempo._active_config = previous


def _fixture() -> dict:
    return json.loads((Path(__file__).resolve().parents[2]
                       / "tests/fixtures/api/rotationLocks.json").read_text())


def test_a_waypoint_that_names_no_heading_serializes_free_heading_only_there():
    composer = (Composer.start_at(_Pose(2, 4, 0)).to(5, 4).to(_Point(8, 4))
                .to(10, 4, math.pi / 2))
    encoded = [segment["rotation"] for segment in _resolved_segments(composer)]
    assert encoded[0]["freeHeading"] is True and encoded[1]["freeHeading"] is True
    assert "freeHeading" not in encoded[2]
    rotation = composer._segments[0].rotation
    assert rotation.flipped(math.pi, lambda a: a + math.pi).free_heading


@pytest.mark.parametrize(
    "row", json.loads((Path(__file__).resolve().parents[2]
                       / "tests/fixtures/sequencing/routeJoins.json").read_text())["waypointHeadings"],
    ids=lambda row: row["name"])
def test_every_shared_waypoint_heading_classifies_as_recorded(row):
    from tempo.composer import _entry_heading_free

    leg = row["leg"]
    composer = Composer.start_at(_Pose(2, 4, 0))
    if leg["heading"] is None:
        composer.to(5, 4)
    else:
        composer.to(5, 4, leg["heading"])
    if "rotationTarget" in leg:
        composer.rotation_target(*leg["rotationTarget"])
    composer._close_open_leg()
    assert _entry_heading_free(composer._segments) is (row["classify"] == "free")


def test_markers_serialize_per_leg_in_authored_order_and_survive_mirroring():
    route = _fixture()["route"]
    composer = Composer.start_at(_Pose(*route["startPose"]))
    for leg in route["legs"]:
        composer.to(_Point(*leg["target"]))
        for kind, at in leg["markers"]:
            if kind == "lock":
                composer.rotation_lock(at)
            else:
                composer.rotation_key(at)
    resolved = _resolved_segments(composer)
    for segment, encoded, expected in zip(composer._segments, resolved, route["rotationLocks"]):
        if expected is None:
            assert "rotationLocks" not in encoded
        else:
            assert encoded["rotationLocks"] == expected
        flipped = segment.rotation.flipped(math.pi, lambda a: a + math.pi)
        assert flipped.rotation_locks == segment.rotation.rotation_locks


def test_positions_outside_the_leg_and_markers_before_a_leg_are_refused():
    fixture = _fixture()
    template = fixture["errors"]["position"]
    for bad in fixture["badPositions"]:
        value = float(bad["value"])
        expected = template.replace("{value}", bad["text"])
        for verb in ("rotation_lock", "rotation_key"):
            composer = Composer.start_at(_Pose(2, 4, 0)).to(_Point(5, 4))
            with pytest.raises(ValueError) as refused:
                getattr(composer, verb)(value)
            assert str(refused.value) == expected
    with pytest.raises(TypeError):
        Composer.start_at(_Pose(2, 4, 0)).to(_Point(5, 4)).rotation_lock("half")
    for verb in ("rotation_lock", "rotation_key"):
        with pytest.raises(RuntimeError) as refused:
            getattr(Composer.start_at(_Pose(2, 4, 0)), verb)(0.5)
        assert str(refused.value) == fixture["errors"]["noLeg"]


def _exit(composer: Composer):
    from tempo.composer import _static_exit_heading_rad
    composer._close_open_leg()
    return _static_exit_heading_rad(composer._segments)


def test_exit_headings_follow_the_cores_lock_resolution():
    for case in _fixture()["exitHeadings"]:
        composer = Composer.start_at(_Pose(2, 4, 0))
        for leg in case["legs"]:
            x, y = leg["to"]
            composer.to(_Pose(x, y, leg["heading"]) if "heading" in leg else _Point(x, y))
            for at, heading in leg.get("targets", []):
                composer.rotation_target(at, heading)
            if "aim" in leg:
                composer.aim_target(leg["aim"]["from"], _Point(*leg["aim"]["at"]))
            for kind, at in leg.get("markers", []):
                (composer.rotation_lock if kind == "lock" else composer.rotation_key)(at)
            if leg.get("facingTravel"):
                composer.facing_travel()
        exit_heading = _exit(composer)
        if case["exit"] is None:
            assert exit_heading is None, case["name"]
        else:
            assert exit_heading == pytest.approx(case["exit"]), case["name"]
