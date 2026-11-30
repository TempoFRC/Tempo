"""the join test a later route runs as it starts. The cases are shared with the
Java and C++ bindings, so the three decide every join the same way."""

import json
from pathlib import Path
from typing import NamedTuple

import pytest

# tempo.wpi imports the robotpy stack; CI installs pytest only.
pytest.importorskip("commands2")

from tempo.wpi._route_join import compares_heading, needs_connector

_CASES = (Path(__file__).resolve().parents[2]
          / "tests" / "fixtures" / "sequencing" / "routeJoins.json")
_FIXTURE = json.loads(_CASES.read_text())


class _Pose(NamedTuple):
    """a pose as the join test reads it; unlike Pose2d it holds a non-finite
    heading, which the table's non-finite rows need."""
    x_m: float
    y_m: float
    heading_rad: float


def _pose(values) -> _Pose:
    # "inf", "-inf" and "nan" stand for the values JSON cannot spell.
    return _Pose(*(float(value) for value in values))


@pytest.mark.parametrize("case", _FIXTURE["cases"], ids=lambda case: case["name"])
def test_every_shared_case_decides_as_recorded(case):
    # no route before the join: the default arrival tolerance applies.
    translation, rotation = (case["previous"] if case["previous"] is not None
                             else _FIXTURE["defaultTolerance"])
    flow = case.get("flow")
    if flow is not None:
        vx, vy = (float(value) for value in flow["travel"])
        flow = (vx, vy, 0.0, flow["reachM"])
    assert needs_connector(_pose(case["live"]), _pose(case["start"]), case["compareHeading"],
                           case["differential"], translation, rotation, flow) is case["connect"]


@pytest.mark.parametrize("case", _FIXTURE["headingCompared"],
                         ids=lambda case: f"{case['previousEnd']}-{case['nextStart']}")
def test_every_shared_heading_case_decides_as_recorded(case):
    assert compares_heading(case["previousEnd"] != "dynamic",
                            case["nextStart"] == "free") is case["compareHeading"]
