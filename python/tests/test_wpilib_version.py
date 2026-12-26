"""the WPILib version check against tests/fixtures/api/wpilibVersionGuard.json,
the table the Java and C++ checks read too, and the RobotPy year check."""

import json
from pathlib import Path

import pytest

from tempo import _wpilib_version as guard
from tempo.types import TempoException

FIXTURE = json.loads(
    (Path(__file__).resolve().parents[2] / "tests/fixtures/api/wpilibVersionGuard.json").read_text())


@pytest.mark.parametrize("row", FIXTURE["parse"], ids=lambda row: repr(row["text"]))
def test_parses_every_fixture_version(row):
    parsed = guard.parse(row["text"])
    if row["version"] is None:
        assert parsed is None
        return
    assert parsed is not None
    assert parsed.release() == row["version"]
    assert parsed.dev_build == row["devBuild"]


@pytest.mark.parametrize("row", FIXTURE["compare"],
                         ids=lambda row: f"{row['built']} built, {row['running']!r} running")
def test_compares_every_fixture_pair(row):
    supported = [guard.Line(line["version"], line["vendordep"]) for line in FIXTURE["supported"]]
    verdict = guard.compare(row["built"], row["running"], supported)
    assert verdict.kind == row["verdict"]
    assert verdict.message == row["message"]


def test_robotpy_of_a_supported_year_matches():
    assert guard.SUPPORTED_YEARS == (2026, 2027)
    assert guard.check_robotpy("2026.2.2") == guard.Verdict("match", None)
    assert guard.check_robotpy("2027.0.0a7") == guard.Verdict("match", None)
    assert guard.check_robotpy("2027.0.0a6.post1") == guard.Verdict("match", None)
    assert guard.check_robotpy("2027.0.0a8") == guard.Verdict("match", None)
    assert guard.check_robotpy("2027.1.0b1") == guard.Verdict("match", None)
    assert guard.check_robotpy("2027.1.0b1.post1") == guard.Verdict("match", None)


def test_robotpy_of_another_year_is_refused():
    verdict = guard.check_robotpy("2028.0.0a1")
    assert verdict.kind == "mismatch"
    assert verdict.message == (
        "[Tempo] This robotpy-tempo runs on RobotPy 2026 and 2027; the robot runs RobotPy "
        "2028.0.0a1. Move the robot project to RobotPy 2026 or "
        "2027, or install a robotpy-tempo release for WPILib 2028. Tempo does not run on "
        "this RobotPy.")
    assert guard.check_robotpy("2025.3.2.4").kind == "mismatch"
    assert guard.check_robotpy("2027.0.0a7", (2026,)).kind == "mismatch"


def test_an_unchecked_2027_prerelease_runs_with_a_note():
    verdict = guard.check_robotpy("2027.0.0a9")
    assert verdict.kind == "note"
    assert verdict.message == (
        "[Tempo] This robotpy-tempo was checked against RobotPy 2027.0.0a6, "
        "2027.0.0a7, 2027.0.0a8 and 2027.1.0b1; the robot runs RobotPy 2027.0.0a9. "
        "Tempo looks up RobotPy's names at runtime and reports any it cannot find.")


def test_an_unreadable_robotpy_version_runs_unchecked():
    assert guard.check_robotpy("nightly").kind == "unreadable"


def test_the_robotpy_requirement_spans_the_supported_years():
    """pyproject.toml's robotpy range admits exactly the years the check accepts."""
    import re
    pyproject = Path(__file__).resolve().parents[1] / "pyproject.toml"
    # tomllib is Python 3.11 and later, and the package supports 3.10.
    found = re.findall(r'^dependencies = (\[.*\])$', pyproject.read_text(), re.M)
    years = guard.SUPPORTED_YEARS
    assert found == [f'["robotpy>={years[0]},<{years[-1] + 1}"]']
    assert list(years) == list(range(years[0], years[-1] + 1))


def test_the_running_year_is_the_installed_robotpys(monkeypatch):
    monkeypatch.setattr(guard, "_robotpy_version", lambda: "2027.0.0a8")
    assert guard.running_year() == 2027
    monkeypatch.setattr(guard, "_robotpy_version", lambda: None)
    assert guard.running_year() is None
    monkeypatch.setattr(guard, "_robotpy_version", lambda: "nightly")
    assert guard.running_year() is None


@pytest.mark.parametrize("running, year, center", [
    ("2026.2.2", 2026, False), ("2026.2.2.dev1", 2026, False),
    ("2026.2.2+team.1", 2026, False), ("2026.2.2.post1.dev3+g12ab", 2026, False),
    ("2027.0.0a8", 2027, False), ("2027.0.0a8.dev2", 2027, False),
    ("2027.0.0a8+team.1", 2027, False), ("2027.0.0-alpha-8", 2027, False),
    ("2027.1.0b1", 2027, True), ("2027.1.0b2.dev1", 2027, True),
    ("2027.424242.0.0", 2027, True), ("nightly", None, True), (None, None, True),
])
def test_a_build_of_a_release_keeps_that_releases_field_frame(monkeypatch, running, year, center):
    monkeypatch.setattr(guard, "_robotpy_version", lambda: running)
    assert (guard.running_year(), guard.poses_from_field_center()) == (year, center)


def _wheel(monkeypatch, supported, running):
    """a robotpy-tempo that runs on the years ``supported``, on a robot whose RobotPy
    reports ``running``."""
    monkeypatch.setattr(guard, "_robotpy_version", lambda: running)
    monkeypatch.setattr(guard, "SUPPORTED_YEARS", supported)
    guard._reset_for_testing()


def test_require_refuses_every_call_after_a_mismatch(monkeypatch, capsys):
    _wheel(monkeypatch, (2026,), "2027.0.0a7")
    reported = []
    monkeypatch.setattr(guard, "_report", reported.append)
    try:
        for _ in range(3):
            with pytest.raises(TempoException, match="runs on RobotPy 2026;"):
                guard.require()
        assert capsys.readouterr().out.count("[Tempo] This robotpy-tempo runs on") == 1
        assert len(reported) == 1
    finally:
        guard._reset_for_testing()


def test_require_is_silent_on_a_match(monkeypatch, capsys):
    _wheel(monkeypatch, (2026,), "2026.2.2")
    try:
        guard.require()
        assert capsys.readouterr().out == ""
    finally:
        guard._reset_for_testing()


def test_the_bundled_pack_follows_the_installed_robotpy(monkeypatch):
    from tempo import GamePack, GamePacks, Tempo
    from tempo._pack_defaults import DEFAULTS
    packs = Path(__file__).resolve().parents[1] / "tempo" / "packs"
    # the pack measures from where that WPILib puts a pose's origin: the blue corner in
    # 2026 and the 2027 alphas, the field center from 2027 beta 1 on.
    for running, year, frame in (
            ("2026.2.2", 2026, "."), ("2027.0.0a8", 2027, "."), ("2027.1.0b1", 2027, "center"),
            ("2027.1.0", 2027, "center"), ("2027.424242.0.0", 2027, "center"),
            (None, max(DEFAULTS), "center")):
        monkeypatch.setattr(guard, "_robotpy_version", lambda: running)
        assert Tempo._bundled_pack_toml() == (packs / frame / f"{DEFAULTS[year]}.toml").read_text(
            encoding="utf-8")
        for pack in GamePacks:
            with GamePack.bundled(pack) as loaded:
                assert loaded.is_rotationally_symmetric() is (frame == "center"), (running, pack)


def test_every_robotpy_lookup_refuses_after_a_mismatch(monkeypatch, capsys):
    from tempo import _wpi_compat
    _wheel(monkeypatch, (2026,), "2027.0.0a7")
    monkeypatch.setattr(guard, "_report", lambda message: None)
    try:
        for lookup in (_wpi_compat.alliance, _wpi_compat.robot_disabled, _wpi_compat.deploy_directory):
            with pytest.raises(TempoException, match="runs on RobotPy 2026;"):
                lookup()
    finally:
        guard._reset_for_testing()


def test_the_alliance_read_refuses_after_a_mismatch_even_once_reused(monkeypatch, capsys):
    """a reused alliance read never skips a check that has not passed."""
    from tempo import _wpi_compat
    guard._reset_for_testing()
    monkeypatch.setattr(guard, "_robotpy_version", lambda: None)
    try:
        _wpi_compat.alliance()
        _wpi_compat.alliance()
    except Exception:  # noqa: BLE001 - no driver station off a robot
        pass
    _wheel(monkeypatch, (2026,), "2027.0.0a7")
    monkeypatch.setattr(guard, "_report", lambda message: None)
    try:
        with pytest.raises(TempoException, match="runs on RobotPy 2026;"):
            _wpi_compat.alliance()
    finally:
        guard._reset_for_testing()


def test_both_forms_of_tempo_configure_refuse_after_a_mismatch(monkeypatch, capsys):
    from tempo import Tempo
    _wheel(monkeypatch, (2026,), "2027.0.0a7")
    monkeypatch.setattr(guard, "_report", lambda message: None)
    try:
        with pytest.raises(TempoException, match="runs on RobotPy 2026;"):
            Tempo.configure(lambda: None, lambda pose: None, lambda: None,
                            lambda speeds: None, object())
        with pytest.raises(TempoException, match="runs on RobotPy 2026;"):
            Tempo.configure(object())
    finally:
        guard._reset_for_testing()


def test_setlist_configure_refuses_after_a_mismatch(monkeypatch, capsys):
    pytest.importorskip("commands2")
    from tempo.wpi import Setlist
    _wheel(monkeypatch, (2026,), "2027.0.0a7")
    monkeypatch.setattr(guard, "_report", lambda message: None)
    try:
        with pytest.raises(TempoException, match="runs on RobotPy 2026;"):
            Setlist.configure(object(), lambda: None, lambda pose: None, lambda speeds: None)
    finally:
        guard._reset_for_testing()


@pytest.mark.parametrize("cached", [False, True])
def test_geometry_lookup_refuses_before_importing_or_returning_cached_robotpy(monkeypatch, cached):
    from tempo import _geometry
    monkeypatch.setattr(_geometry, "_wpimath_cache",
                        object() if cached else _geometry._UNRESOLVED)
    _wheel(monkeypatch, (2026,), "2027.0.0a7")
    monkeypatch.setattr(guard, "_report", lambda message: None)
    try:
        for _ in range(2):
            with pytest.raises(TempoException, match="runs on RobotPy 2026;"):
                _geometry.wpimath()
    finally:
        guard._reset_for_testing()


@pytest.mark.parametrize("entry", ["build", "tick", "tracking_error_m", "target_pose", "planned_poses"])
def test_replanner_refuses_before_entering_the_core(monkeypatch, minimal_pack, entry):
    from tempo import replanner as module
    from tempo._geometry import _Pose, _Point
    from tempo._heading_spec import HeadingSpec
    from tempo.alliance import Alliance
    from .conftest import _make_test_config

    args = (minimal_pack, _make_test_config(), Alliance.NEUTRAL,
            HeadingSpec.hold(0.0), _Pose(2.0, 5.0, 0.0), _Point(10.0, 5.0), 0.0)
    with module.Replanner.build(*args) as replanner:
        calls = {
            "build": lambda: module.Replanner.build(*args),
            "tick": lambda: replanner.tick(args[4], 0.0),
            "tracking_error_m": lambda: replanner.tracking_error_m(args[4], 0.0),
            "target_pose": lambda: replanner.target_pose(0.0),
            "planned_poses": lambda: replanner.planned_poses(3),
        }

        class RefusedCore:
            def __getattr__(self, name):
                pytest.fail(f"{entry} reached the core through {name}")

        with monkeypatch.context() as patch:
            patch.setattr(module, "_lib", RefusedCore())
            _wheel(patch, (2026,), "2027.0.0a7")
            patch.setattr(guard, "_report", lambda message: None)
            try:
                for _ in range(2):
                    with pytest.raises(TempoException, match="runs on RobotPy 2026;"):
                        calls[entry]()
            finally:
                guard._reset_for_testing()


def test_importing_tempo_prints_the_refusal(tmp_path):
    """an installed package, in a fresh interpreter whose RobotPy is of a year it does
    not run on, prints the refusal on ``import tempo`` and refuses ``import tempo.wpi``."""
    import shutil
    import subprocess
    import sys
    package = Path(__file__).resolve().parents[1] / "tempo"
    shutil.copytree(package, tmp_path / "tempo",
                    ignore=shutil.ignore_patterns("__pycache__", "*.so", "*.dll", "*.dylib"))
    # a wheel carries the native library beside the package's modules.
    from tempo import _native
    shutil.copy(_native._lib._name, tmp_path / "tempo")
    script = (
        "import importlib.metadata as m\n"
        "real = m.version\n"
        "m.version = lambda name: '2028.0.0a1' if name == 'wpilib' else real(name)\n"
        "import tempo\n"
        "try:\n"
        "    import tempo.wpi\n"
        "    print('wpi imported')\n"
        "except tempo.TempoException as refused:\n"
        "    print('refused: ' + str(refused)[:40])\n")
    result = subprocess.run([sys.executable, "-c", script], cwd=tmp_path, capture_output=True,
                            text=True, timeout=60)
    assert result.returncode == 0, result.stderr
    lines = result.stdout.splitlines()
    assert lines[0].startswith("[Tempo] This robotpy-tempo runs on RobotPy 2026 and 2027; "
                               "the robot runs RobotPy 2028.0.0a1"), result.stdout
    assert lines[-1] == "refused: [Tempo] This robotpy-tempo runs on Robot", result.stdout
