"""Shared startup-selection cases and route coverage for every registered game."""

import json
from pathlib import Path

import pytest

from .test_config_parts import _swerve
from .test_field_prebake import _robot

FIXTURE = json.loads((Path(__file__).resolve().parents[2] / "tests/fixtures/api/packSelection.json").read_text())


def _assembled(*pack):
    """a config assembled from parts, as robot code writes it, on a 0.1 m robot."""
    from tempo.config import RobotFootprint
    config = _swerve().with_footprint(RobotFootprint.circle(0.1))
    for chosen in pack:
        config.with_game_pack(chosen)
    return config


def _without_gradle_advice(text):
    """a shared message as Python prints it (``gradleAdvice`` in the fixture)."""
    for sentence in FIXTURE["gradleAdvice"]["sentences"]:
        text = text.replace(sentence, "")
    return text


def test_no_message_names_build_gradle():
    told = [_without_gradle_advice(case[kind]) for case in FIXTURE["cases"]
            for kind in ("warning", "error") if case[kind] and case[kind] != "parse"]
    assert told and not any("gradle" in text or "deleteOldFiles" in text for text in told)


@pytest.mark.parametrize("case", FIXTURE["cases"], ids=lambda case: case["name"])
def test_shared_selection_matrix(case, tmp_path, monkeypatch):
    from tempo import Tempo, GamePack, GamePacks
    from tempo import _pack_selection
    from tempo.types import TempoException
    Tempo.reset_for_testing()
    directory = tmp_path / "tempo"
    directory.mkdir()
    for name, kind in case["files"].items():
        path = directory / name
        if kind == "directory":
            path.mkdir()
        else:
            path.write_text(FIXTURE["pack"] if kind == "valid" else "not = [valid")
    def deploy():
        assert case["explicit"] == "none", "explicit packs must bypass discovery"
        return tmp_path
    monkeypatch.setattr(_pack_selection, "deploy_directory", deploy)
    warnings = []
    monkeypatch.setattr(_pack_selection, "_say", warnings.append)
    config = _assembled()
    if case["explicit"] == "enum":
        config = _assembled(next(iter(GamePacks)))
    elif case["explicit"] == "custom":
        config = _assembled(GamePack.from_toml(FIXTURE["customPack"]))
    elif case["explicit"] == "installed":
        Tempo.use_game_pack_for_testing(GamePack.from_toml(FIXTURE["customPack"]))
    try:
        if case["error"]:
            with pytest.raises(TempoException) as error:
                Tempo.configure(config)
            if case["error"] != "parse":
                assert str(error.value) == _without_gradle_advice(case["error"])
        else:
            Tempo.configure(config)
            with Tempo.bundled_game_pack() as default, GamePack.bundled(next(iter(GamePacks))) as named:
                expected = {"deploy": 6.0, "custom": 7.0, "bundled": default.field_width_m(),
                            "named": named.field_width_m()}[case["expected"]]
            assert Tempo.pack().field_width_m() == expected
        assert warnings == (
            [_without_gradle_advice(case["warning"])] if case["warning"] else [])
    finally:
        Tempo.reset_for_testing()


def test_every_registered_pack_loads_and_plans():
    from tempo import GamePack, GamePacks, Alliance
    from tempo._geometry import _Point, _Pose
    from tempo.replanner import Replanner
    from tempo._heading_spec import HeadingSpec
    from tempo.types import TempoException
    for selected in GamePacks:
        with GamePack.bundled(selected) as pack, GamePack.bundled(selected.id) as alias:
            assert alias.field_width_m() == pack.field_width_m()
            planned = False
            # Search a bounded grid so a new game's obstacles need no smoke-test coordinates.
            for ix in range(1, 10):
                for iy in range(1, 10):
                    x = pack.field_length_m() * ix / 10
                    y = pack.field_width_m() * iy / 10
                    try:
                        with Replanner.build(pack, _robot(0.05), Alliance.BLUE, HeadingSpec.hold(0.0),
                                             _Pose(x, y, 0.0), _Point(x + 0.1, y), 0.0) as route:
                            poses = route.planned_poses(5)
                            assert len(poses) == 5
                            assert abs(poses[-1].x - x - 0.1) < 1e-6
                            planned = True
                    except TempoException:
                        continue
                    if planned:
                        break
                if planned:
                    break
            assert planned, f"No short route could be planned on {selected.id}"


def test_explicit_config_override_keeps_the_installed_pack_alive():
    from tempo import Tempo, GamePack, GamePacks
    from tempo.types import TempoException
    Tempo.reset_for_testing()
    installed = GamePack.from_toml(FIXTURE["customPack"])
    try:
        Tempo.use_game_pack_for_testing(installed)
        Tempo.configure(_assembled(next(iter(GamePacks))))
        assert installed.field_width_m() == 7.0
        Tempo.configure(_assembled())
        assert Tempo.pack() is installed
    finally:
        Tempo.reset_for_testing()
    with pytest.raises(TempoException, match="closed"):
        installed.field_width_m()
