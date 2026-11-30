"""the logging surface against ``tests/fixtures/api/logging.json``, which Java
and C++ read too: the items in bit order, the names each enum logs, and the
keys ``TempoLogging.everything`` writes for every item. Mirrors the Java
``TempoLoggingTest``."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from tempo import TempoAuto, TempoCalibrationResult
from tempo import logging as tempo_logging
from tempo.logging import (
    TempoArrival, TempoCommandEvent, TempoConnect, TempoGiveUp, TempoLogging,
    TempoPrePlan, TempoReplan, TempoRotationEvent, TempoState, TempoTiming,
    TempoWarning, TempoZone)

_TABLE = json.loads(
    (Path(__file__).parent.parent.parent / "tests" / "fixtures" / "api" / "logging.json")
    .read_text(encoding="utf-8"))


def _camel(upper_snake: str) -> str:
    head, *rest = upper_snake.lower().split("_")
    return head + "".join(word.capitalize() for word in rest)


def test_the_items_are_the_fixtures_in_bit_order():
    names = [item["name"] for item in _TABLE["items"]]
    assert [_camel(item.name) for item in TempoLogging.Item] == names
    assert [int(item) for item in TempoLogging.Item] == list(range(len(names)))
    for item in TempoLogging.Item:
        assert getattr(TempoLogging, item.name) is item


def test_each_enum_logs_the_fixtures_names():
    assert [r.value for r in TempoReplan.Reason] == _TABLE["replanReasons"]
    assert [c.value for c in TempoGiveUp.Cause] == _TABLE["giveUpCauses"]
    assert [c.value for c in TempoWarning.Code] == _TABLE["warningCodes"]
    assert [k.value for k in TempoRotationEvent.Kind] == _TABLE["rotationKinds"]
    assert [k.value for k in TempoZone.Kind] == _TABLE["zoneKinds"]
    assert [tempo_logging._phase_text(p) for p in TempoAuto.Phase] == _TABLE["phases"]


def _sample(item):
    from ._robotpy import Pose2d, Rotation2d, Transform2d, Translation2d
    from ._robotpy import ChassisSpeeds

    pose = Pose2d(1, 2, Rotation2d(0.5))
    item = TempoLogging.Item(item)
    samples = {
        TempoLogging.POSE: pose,
        TempoLogging.PLANNED_POSE: pose,
        TempoLogging.TARGET: pose,
        TempoLogging.PATH: [pose, pose],
        TempoLogging.ERROR: Transform2d(0.1, 0.2, Rotation2d(0.3)),
        TempoLogging.SPEEDS: ChassisSpeeds(1, 2, 3),
        TempoLogging.PLANNED_SPEEDS: ChassisSpeeds(1, 2, 3),
        TempoLogging.REPLANS: TempoReplan(0, TempoReplan.Reason.OFF_PATH, True, 0.4),
        TempoLogging.CONNECTS: TempoConnect(1, pose, pose),
        TempoLogging.GIVE_UPS: TempoGiveUp(0, TempoGiveUp.Cause.TIMEOUT, pose),
        TempoLogging.COMMANDS: TempoCommandEvent("Intake", 0),
        TempoLogging.ROTATION_EVENTS: TempoRotationEvent(
            0, TempoRotationEvent.Kind.AIM, 0, Rotation2d(1)),
        TempoLogging.ARRIVALS: TempoArrival(0, True, 0.01, 0.02),
        TempoLogging.WARNINGS: TempoWarning(TempoWarning.Code.COAST, "line"),
        TempoLogging.STATE: TempoState("Auto", 0, 1, TempoAuto.Phase.DRIVING),
        TempoLogging.ZONES: [TempoZone(TempoZone.Kind.OBSTACLE, "hub",
                                       (Translation2d(), Translation2d(1, 0)))],
        TempoLogging.TIMING: TempoTiming(0.001, 0.002, 1, 0.0, 0),
        TempoLogging.PRE_PLAN: TempoPrePlan("Auto", True, 3, 3),
        TempoLogging.CALIBRATION: TempoCalibrationResult(
            "rotation", True, 3.4, 6.6, 7.2, 9.0, 21.0, 0.05, 0.03, 0.0495, ((1.0, 6.6),),
            ((1.0, 6.0, 20.0),), (), float("nan"), "", "{}"),
    }
    return samples[item]


def test_everything_after_another_consumer_is_refused():
    # Java and C++ have no everything on the builder a consumer returns, so the
    # chain does not compile there; here it would drop the consumer before it
    with pytest.raises(TypeError) as refused:
        TempoLogging.pose(lambda pose: None).everything("Tempo", lambda key, value: None)
    assert str(refused.value) == (
        "[Tempo] everything(...) starts a set of consumers and would drop the ones added"
        " before it; write TempoLogging.everything(...) first and add the other consumers"
        " after it")
    seen = []
    TempoLogging.everything("Tempo", lambda key, value: None).pose(seen.append)


def test_everything_writes_the_fixtures_keys_for_every_item():
    pytest.importorskip("wpimath")
    keys = []
    TempoLogging.everything("Auto/Tempo/", lambda key, value: keys.append(key)).apply()
    wiring = tempo_logging._active_wiring()
    assert wiring.mask == (1 << len(TempoLogging.Item)) - 1
    for index, item in enumerate(_TABLE["items"]):
        keys.clear()
        wiring.consumer(index)(_sample(index))
        expected = sorted("Auto/Tempo/" + key[0].replace("<i>", "0") for key in item["keys"])
        assert sorted(keys) == expected, item["name"]


def test_the_sink_takes_floats_text_flags_and_poses():
    pytest.importorskip("wpimath")
    seen = {}
    TempoLogging.everything("P", seen.__setitem__).apply()
    wiring = tempo_logging._active_wiring()
    wiring.consumer(TempoLogging.REPLANS)(_sample(TempoLogging.REPLANS))
    assert seen["P/Replans/Count"] == 1.0 and isinstance(seen["P/Replans/Count"], float)
    assert seen["P/Replans/Reason"] == "offPath" and type(seen["P/Replans/Reason"]) is str
    assert seen["P/Replans/Installed"] is True
    wiring.consumer(TempoLogging.ZONES)(_sample(TempoLogging.ZONES))
    outline = seen["P/Zones/0"]
    assert len(outline) == 3, "the outline is closed"
    assert seen["P/Zones/Names"] == "obstacle:hub"
    wiring.consumer(TempoLogging.ZONES)([])
    assert seen["P/Zones/0"] == [], "a zone the next leg lacks is emptied"
    wiring.consumer(TempoLogging.ROTATION_EVENTS)(
        TempoRotationEvent(0, TempoRotationEvent.Kind.AIM, 0, None))
    assert math.isnan(seen["P/RotationEvents/Heading"])


def test_an_item_given_two_consumers_runs_both_and_except_keeps_them_off_the_sink():
    calls = []
    keys = []
    (TempoLogging.everything("P", lambda key, value: keys.append(key))
     .except_(TempoLogging.POSE)
     .pose(lambda p: calls.append("first")).pose(lambda p: calls.append("second"))
     .apply())
    tempo_logging._active_wiring().consumer(TempoLogging.POSE)(object())
    assert calls == ["first", "second"]
    assert keys == []


def test_off_and_an_empty_set_install_nothing():
    TempoLogging.pose(lambda p: None).apply()
    assert tempo_logging._active_wiring().mask == 1
    TempoLogging.off()
    assert tempo_logging._active_wiring().mask == 0
    TempoLogging().apply()
    assert tempo_logging._active_wiring().mask == 0


def test_a_missing_consumer_or_sink_is_refused():
    with pytest.raises(ValueError):
        TempoLogging.pose(None)
    with pytest.raises(ValueError):
        TempoLogging.everything("P", None)
    with pytest.raises(ValueError):
        TempoLogging.everything("P", lambda k, v: None).except_(None)


def test_the_frame_and_event_lengths_are_the_fixtures():
    from tempo import _native_auto
    assert _native_auto._LOG_FRAME_LEN == _TABLE["frameLength"]
    assert _native_auto.LOG_EVENT_LEN == _TABLE["eventLength"]
    pytest.importorskip("wpimath")
    from tempo.wpi import _route_log
    assert _route_log._FRAME_LEN == _TABLE["frameLength"]


def test_dropped_events_are_said_once_in_a_few_seconds_as_their_count_grows(capsys):
    pytest.importorskip("wpimath")
    from tempo.wpi._route_log import RouteLog
    log = RouteLog(tempo_logging._LogWiring([None] * len(TempoLogging.Item)), "Test", 0)
    for count in (0, 3, 3, 5, 5):
        log.note_dropped(count)
    lines = [line for line in capsys.readouterr().err.splitlines()
             if line.startswith("[Tempo] logging dropped")]
    assert len(lines) == 1
    assert "dropped 3 events" in lines[0]
    assert log.dropped == 5
