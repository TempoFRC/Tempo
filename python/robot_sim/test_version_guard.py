"""the WPILib version check against the RobotPy actually installed.

``import tempo`` reads RobotPy's version from the ``wpilib`` distribution's
metadata and checks its year against the years robotpy-tempo runs on. On a
supported year it says nothing and Tempo runs; on another year the first call
that reaches WPILib raises the refusal, and the robot program stops in
``robotInit`` with it.
"""

from __future__ import annotations

import importlib.metadata
import pathlib
import subprocess
import sys

import pytest
import wpilib

from _year import YEAR
from swerve import SwerveRobot

import tempo
from tempo import TempoException, _wpilib_version


def test_the_installed_robotpy_version_parses_and_matches_this_tempo():
    installed = importlib.metadata.version("wpilib")
    assert installed == wpilib.__version__
    parsed = _wpilib_version.parse(installed)
    assert parsed is not None, installed
    assert parsed.year == YEAR
    assert _wpilib_version.running_year() == YEAR
    assert _wpilib_version.check_robotpy(installed).kind == "match"
    assert _wpilib_version.check() is None


def test_import_tempo_says_nothing_on_the_matching_robotpy():
    command = [sys.executable]
    if sys.flags.isolated:
        command.append("-I")
    # the directory this session imports tempo from, the checkout's or the install's.
    home = str(pathlib.Path(tempo.__file__).resolve().parents[1])
    script = "import sys; sys.path.insert(0, sys.argv[1]); import tempo, tempo.wpi"
    output = subprocess.run(command + ["-c", script, home], capture_output=True,
                            text=True, check=True)
    assert "[Tempo]" not in output.stdout + output.stderr, output.stdout + output.stderr


def test_another_years_robotpy_refuses_in_robot_set_up(sim_factory, monkeypatch):
    # a robotpy-tempo that runs only on the other WPILib year must refuse this RobotPy.
    running = wpilib.__version__
    other = 2027 if YEAR == 2026 else 2026
    monkeypatch.setattr(_wpilib_version, "SUPPORTED_YEARS", (other,))
    _wpilib_version._reset_for_testing()
    with pytest.raises(AssertionError) as raised:
        sim_factory(SwerveRobot, station="Blue1").start()
    cause = raised.value.__cause__
    assert isinstance(cause, TempoException), repr(cause)
    expected = _wpilib_version.check_robotpy(running, (other,)).message
    assert str(cause) == expected
    assert f"runs on RobotPy {other}; the robot runs RobotPy {running}" in expected
    assert "Tempo does not run on this RobotPy." in expected
