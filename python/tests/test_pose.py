"""
tests for the wpi.Pose helper (builder, unit literals, named-pose registry).
requires robotpy (wpimath); skipped if not installed.
"""

from __future__ import annotations

import json
import math
import struct

import pytest

wpimath = pytest.importorskip("wpimath")

from tempo.wpi.pose import Pose, _PoseRegistry


def test_builder_and_duck_typing():
    p = Pose.at(3.3, 4.03).heading_deg(90)
    assert math.isclose(p.getX(), 3.3)
    assert math.isclose(p.getY(), 4.03)
    assert math.isclose(p.getRotation().radians(), math.pi / 2)


def test_unit_literals():
    """unit conversions use literal factors / math.radians; there are no module helpers."""
    assert math.isclose(10 * 0.0254, 0.254)       # 10 inches in meters
    assert math.isclose(1 * 0.3048, 0.3048)        # 1 foot in meters
    assert math.isclose(math.radians(180), math.pi) # 180 deg in radians


def test_facing_points_at_target():
    p = Pose.at(0.0, 0.0).facing(Pose.at(1.0, 1.0))
    assert math.isclose(p.getRotation().radians(), math.pi / 4)


def test_composer_accepts_pose(monkeypatch, tmp_path):
    # Pose quacks like a WPILib Pose2d, so Composer.start_at takes it.
    from tempo.composer import Composer
    from tempo.tempo_facade import Tempo

    from .conftest import _make_test_config

    monkeypatch.setattr(Tempo, "_active_config", _make_test_config())
    c = Composer.start_at(Pose.at(1.5, 6.5).heading_deg(0))
    assert c._start_pose.x_m == 1.5
    assert c._start_pose.y_m == 6.5


def test_named_pose_round_trip(monkeypatch, tmp_path):
    # Redirect the registry to a temp file and reset its cache.
    reg_file = tmp_path / "tempo-poses.json"
    monkeypatch.setattr(_PoseRegistry, "file_location", classmethod(lambda cls: reg_file))
    monkeypatch.setattr(_PoseRegistry, "_cache", None)

    Pose.capture("hubLeftScore", Pose.at(3.3, 4.03).heading_deg(90))
    assert reg_file.exists()

    # force a reload from disk.
    monkeypatch.setattr(_PoseRegistry, "_cache", None)
    loaded = Pose.named("hubLeftScore")
    assert math.isclose(loaded.getX(), 3.3)
    assert math.isclose(loaded.getRotation().radians(), math.pi / 2)


def test_registry_reads_the_file_once_per_process(monkeypatch, tmp_path):
    reg_file = tmp_path / "tempo-poses.json"
    monkeypatch.setattr(_PoseRegistry, "file_location", classmethod(lambda cls: reg_file))
    monkeypatch.setattr(_PoseRegistry, "_cache", None)
    reg_file.write_text(json.dumps({
        "schemaVersion": 1,
        "poses": {"start": {"x": 1.0, "y": 2.0, "headingRad": 0.0}},
    }), encoding="utf-8")

    assert math.isclose(Pose.named("start").getX(), 1.0)

    # an edit made after that first read stays invisible for the life of the
    # process, and the next capture writes the cache back over it.
    reg_file.write_text(json.dumps({
        "schemaVersion": 1,
        "poses": {
            "start": {"x": 9.0, "y": 2.0, "headingRad": 0.0},
            "added": {"x": 5.0, "y": 5.0, "headingRad": 0.0},
        },
    }), encoding="utf-8")
    assert math.isclose(Pose.named("start").getX(), 1.0)
    with pytest.raises(ValueError, match="no pose named"):
        Pose.named("added")

    Pose.capture("captured", Pose.at(7.0, 8.0))
    assert set(json.loads(reg_file.read_text())["poses"]) == {"start", "captured"}


def test_named_pose_missing_raises(monkeypatch, tmp_path):
    monkeypatch.setattr(_PoseRegistry, "file_location", classmethod(lambda cls: tmp_path / "none.json"))
    monkeypatch.setattr(_PoseRegistry, "_cache", None)
    with pytest.raises(ValueError, match="no pose named"):
        Pose.named("doesNotExist")


def test_file_location_no_robot_prefers_deploy_dir(monkeypatch, tmp_path):
    import sys

    monkeypatch.setitem(sys.modules, "wpilib", None)
    monkeypatch.chdir(tmp_path)
    deploy = tmp_path / "deploy" / "tempo-poses.json"
    legacy = tmp_path / "tempo-poses.json"
    # fresh project: nothing on disk yet; captures land in deploy/.
    assert _PoseRegistry.file_location() == deploy
    # a pre-existing bare registry keeps working...
    legacy.write_text("{}", encoding="utf-8")
    assert _PoseRegistry.file_location() == legacy
    # ...until a deploy/ registry exists; then deploy wins.
    deploy.parent.mkdir()
    deploy.write_text("{}", encoding="utf-8")
    assert _PoseRegistry.file_location() == deploy


def test_facing_takes_the_cores_atan2():
    # atan2(4, 5): Java's StrictMath returns the next double up
    p = Pose.at(0.0, 0.0).facing(Pose.at(5.0, 4.0))
    bits = struct.unpack("<Q", struct.pack("<d", p.getRotation().radians()))[0]
    assert bits == 0x3FE5977A5103EA92
