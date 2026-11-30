"""the ``to(...)`` step of a Setlist: ``Setlist.to(target)`` and
``Step.to(target)`` drive one leg from wherever the robot is to a target, as
``drive(Tempo.to(target))`` does. The cases, the fields and the messages are
tests/fixtures/api/setlistTo.json, which the Java and C++ suites read too.
Mirrors Java ``SetlistToTest``."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

pytest.importorskip("commands2")

from tempo import Alliance, Bias, Composer, GamePack, Setlist, Step, Tempo  # noqa: E402
from tempo._geometry import _Pose  # noqa: E402

from ._robotpy import Pose2d, Rotation2d, Translation2d, UserCommand  # noqa: E402
from ._setlist_harness import distance, harness  # noqa: E402,F401  (fixture)

FIXTURE = json.loads(
    (Path(__file__).resolve().parents[2] / "tests/fixtures/api/setlistTo.json").read_text())
TOLERANCE_M = FIXTURE["toleranceM"]
HEADING_TOLERANCE_RAD = FIXTURE["headingToleranceRad"]
KINDS = {"argument": ValueError}


def _use(monkeypatch, harness, scenario) -> None:
    """the fixture's pack and alliance for ``scenario``, with the robot at its
    live pose."""
    alliance = Alliance[scenario.get("alliance", "BLUE")]
    monkeypatch.setattr(Tempo, "_alliance_source", lambda: alliance)
    pack = GamePack.from_toml("\n".join(FIXTURE["packs"][scenario.get("pack", "rotational")]) + "\n")
    monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: pack))
    monkeypatch.setattr(Tempo, "_active_pack", pack)
    harness.place(_Pose(*scenario["livePose"]))
    harness.resets.clear()
    harness.ticks.clear()


def _to(setlist: Setlist, target) -> Setlist:
    """add the to step for a target of two numbers (a point) or three (a pose)."""
    return setlist.to(*(float(value) for value in target))


def _facing(pose, expected: float) -> float:
    error = pose.rotation().radians() - expected
    return math.atan2(math.sin(error), math.cos(error))


def _form_arguments(form, reads):
    x, y = form["target"][0], form["target"][1]
    heading = form["target"][2] if len(form["target"]) > 2 else None
    bias = [Bias.toward(*form["bias"])] if "bias" in form else []
    kind = form["form"]
    if kind == "pose":
        return [Pose2d(x, y, Rotation2d(heading)), *bias]
    if kind == "point":
        return [Translation2d(x, y), *bias]
    if kind == "xy":
        return [x, y, *bias]
    if kind == "xyHeading":
        return [x, y, heading, *bias]
    if kind == "poseSupplier":
        def pose():
            reads.append(1)
            return Pose2d(x, y, Rotation2d(heading))
        return [pose]
    if kind == "pointSupplier":
        def point():
            reads.append(1)
            return Translation2d(x, y)
        return [point]
    raise AssertionError(f"unknown form {kind}")


@pytest.mark.parametrize("form", FIXTURE["forms"], ids=lambda form: form["name"])
def test_every_form_drives_from_the_live_pose_to_its_target(harness, form):
    for in_group in (False, True):
        reads: list = []
        arguments = _form_arguments(form, reads)
        harness.place(_Pose(*FIXTURE["formsLivePose"]))
        if in_group:
            harness.run_top_steps(Setlist().sequence(Step.to(*arguments), lambda: None))
        else:
            harness.run_steps(Setlist().to(*arguments))
        assert distance(harness.pose(), *form["expected"]) <= TOLERANCE_M
        assert _facing(harness.pose(), form["expectedHeading"]) == pytest.approx(
            0.0, abs=HEADING_TOLERANCE_RAD)
        if "reads" in form:
            assert len(reads) == form["reads"]


@pytest.mark.parametrize("refusal", FIXTURE["refusals"], ids=lambda refusal: refusal["name"])
def test_a_target_that_is_not_finite_or_off_the_field_is_refused_at_the_call(harness, refusal):
    expected = FIXTURE["messages"][refusal["message"]]
    target = [float(value) for value in refusal["target"]]
    for build in (lambda: Setlist().to(*target), lambda: Step.to(*target)):
        with pytest.raises(KINDS[expected["error"]]) as raised:
            build()
        if "message" in expected:
            assert str(raised.value) == expected["message"].replace("{value}", refusal["value"])
        else:
            for part in expected["contains"]:
                assert part.replace("{axis}", refusal["axis"]) in str(raised.value)


def test_a_setlist_of_to_steps_and_routes_joins_by_the_shared_rule(harness, monkeypatch):
    sequence = FIXTURE["sequence"]
    _use(monkeypatch, harness, sequence)
    live = harness.pose()
    setlist = Setlist()
    for step in sequence["steps"]:
        if "to" in step:
            _to(setlist, step["to"])
        else:
            route = step["route"]
            setlist.drive(Composer.start_at(_Pose(*route["start"])).to(*route["to"]))
    harness.run_steps(setlist)
    assert sequence["firstPlanStart"] == "livePose"
    first = next(tick.reference for tick in harness.ticks if tick.reference is not None)
    assert distance(first, live.x, live.y) < 0.05, "the first plan starts at the robot"
    assert len(harness.resets) == sequence["resets"]
    for index, step in enumerate(sequence["steps"]):
        assert distance(harness.last_pose(index), *step["end"]) <= TOLERANCE_M, index
        connected = any(tick.connecting for tick in harness.ticks if tick.step == index)
        assert connected == step["connects"], index


def test_a_to_step_takes_the_commands_of_a_drive(harness, monkeypatch):
    hooks = FIXTURE["hooks"]
    _use(monkeypatch, harness, hooks)
    events: list = []
    setlist = (_to(Setlist(), hooks["to"])
        .run_before(lambda: events.append("runBefore"))
        .run(0.5, lambda: events.append("run 0.5"))
        .run_after(lambda: events.append("runAfter"))
        .at(1)
            .run(0.25, lambda: events.append("at(1) run 0.25"))
            .run_after(lambda: events.append("at(1) runAfter")))
    harness.run_steps(setlist)
    assert events == hooks["events"]
    assert distance(harness.pose(), *hooks["end"]) <= TOLERANCE_M


def test_a_to_step_has_one_waypoint(harness):
    expected = FIXTURE["messages"]["atOutOfRange"]
    with pytest.raises(KINDS[expected["error"]]) as raised:
        Setlist().to(6.0, 3.0).at(2).run_after(lambda: None).command()
    assert str(raised.value) == expected["message"]


def test_a_target_with_no_route_is_skipped_with_its_recovery(harness, monkeypatch):
    no_route = FIXTURE["noRoute"]
    _use(monkeypatch, harness, no_route)
    live = harness.pose()
    recoveries: list = []
    after: list = []
    setlist = (_to(Setlist(), no_route["to"])
        .run_on_failure(lambda: recoveries.append(1))
        .run_after(lambda: after.append(1)))
    _to(setlist, no_route["next"])
    harness.run_steps(setlist)
    assert len(recoveries) == no_route["recoveries"]
    assert after == []
    assert distance(harness.last_pose(0), live.x, live.y) <= no_route["movesM"]
    assert distance(harness.pose(), *no_route["end"]) <= TOLERANCE_M


def test_a_to_step_gives_up_after_its_time(harness, monkeypatch):
    give_up = FIXTURE["giveUp"]
    _use(monkeypatch, harness, give_up)
    recoveries: list = []
    after: list = []
    setlist = (_to(Setlist(), give_up["to"])
        .give_up_after(give_up["giveUpAfterS"])
        .run_on_failure(lambda: recoveries.append(1))
        .run_after(lambda: after.append(1)))
    harness.run_steps(setlist)
    assert len(recoveries) == give_up["recoveries"]
    assert after == []
    assert distance(harness.pose(), *give_up["to"]) >= give_up["shortByAtLeastM"]


@pytest.mark.parametrize("flip", FIXTURE["flips"], ids=lambda flip: flip["name"])
def test_a_fixed_target_mirrors_once_on_red(harness, monkeypatch, flip):
    _use(monkeypatch, harness, flip)
    harness.run_steps(_to(Setlist(), flip["to"]))
    assert distance(harness.pose(), *flip["expected"]) <= TOLERANCE_M
    assert _facing(harness.pose(), flip["expectedHeading"]) == pytest.approx(
        0.0, abs=HEADING_TOLERANCE_RAD)
    assert harness.resets == []


class _Companion(UserCommand):
    """the companion of a group: ends at once or never, and records how it ended."""

    def __init__(self, ends_at_once: bool) -> None:
        super().__init__()
        self._ends_at_once = ends_at_once
        self.interrupted = None

    def isFinished(self):
        return self._ends_at_once

    def end(self, interrupted):
        self.interrupted = interrupted


@pytest.mark.parametrize("group", FIXTURE["groups"], ids=lambda group: group["name"])
def test_a_to_step_is_a_member_of_a_group(harness, monkeypatch, group):
    _use(monkeypatch, harness, group)
    step = Step.to(*group["to"])
    companion = _Companion(group["companion"] == "ends at once")
    setlist = Setlist()
    getattr(setlist, group["group"])(step, companion)
    assert setlist._shape_for_testing() == group["shape"]
    harness.run_top_steps(setlist)
    assert distance(harness.pose(), *group["end"]) <= TOLERANCE_M
    assert companion.interrupted == group["companionInterrupted"]
