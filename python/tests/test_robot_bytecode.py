"""a robot wheel carries `-O` bytecode its interpreter loads without compiling:
named for that interpreter's optimization level 1, checked against its
source's hash rather than its modification time, which installing a wheel
changes, and loaded from a package the robot's user cannot write."""

from __future__ import annotations

import importlib.util
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

pytest.importorskip("hatchling")

_HOOK = Path(__file__).resolve().parents[1] / "hatch_build.py"
_GUARD = Path(__file__).resolve().parents[2] / "tests/fixtures/api/wpilibVersionGuard.json"
_OWN_PYTHON = "TEMPO_ROBOT_PYTHON_%d%d" % sys.version_info[:2]


def _hook():
    spec = importlib.util.spec_from_file_location("tempo_hatch_build", _HOOK)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_robot_bytecode_is_loaded_under_dash_o_after_install(tmp_path, monkeypatch):
    hook = _hook()
    package = tmp_path / "src" / "probe"
    package.mkdir(parents=True)
    (package / "__init__.py").write_text("VALUE = 7\n")
    monkeypatch.setenv(_OWN_PYTHON, sys.executable)
    compiled = hook.robot_bytecode([(package / "__init__.py", "probe/__init__.py")],
                                   tmp_path / "out", sys.version_info[:2])
    tag = sys.implementation.cache_tag
    assert [name for _, name in compiled] == [f"probe/__pycache__/__init__.{tag}.opt-1.pyc"]

    installed = tmp_path / "site" / "probe"
    (installed / "__pycache__").mkdir(parents=True)
    (installed / "__init__.py").write_text("VALUE = 7\n")
    (installed / "__pycache__" / f"__init__.{tag}.opt-1.pyc").write_bytes(
        compiled[0][0].read_bytes())
    os.utime(installed / "__init__.py", (1, 1))
    for path in (installed / "__pycache__", installed):
        path.chmod(0o555)
    try:
        run = subprocess.run(
            [sys.executable, "-O", "-v", "-c", "import probe; print(probe.VALUE)"],
            env={**os.environ, "PYTHONPATH": str(installed.parent)},
            capture_output=True, text=True, check=True)
    finally:
        for path in (installed, installed / "__pycache__"):
            path.chmod(0o755)
    assert run.stdout.strip() == "7"
    assert f"__init__.{tag}.opt-1.pyc matches" in run.stderr


def test_robot_bytecode_refuses_another_interpreter(tmp_path, monkeypatch):
    hook = _hook()
    source = tmp_path / "m.py"
    source.write_text("X = 1\n")
    other = (sys.version_info[0], sys.version_info[1] + 1)
    monkeypatch.setenv("TEMPO_ROBOT_PYTHON_%d%d" % other, sys.executable)
    with pytest.raises(subprocess.CalledProcessError):
        hook.robot_bytecode([(source, "m.py")], tmp_path / "out", other)


def _robot_python(wpilib_version):
    """the CPython RobotPy installs on the robot for a WPILib version:
    robotpy-installer 2027.0.0a11 `RobotPyProjectToml.python_runtime` picks 3.15
    from RobotPy 2027.0.0a8 on and 3.14 before it, and the RobotPy 2026 roboRIO
    wheels are cp314."""
    year, _, rest = wpilib_version.partition(".")
    if year == "2026":
        return "roborio", (3, 14)
    alpha = rest.rpartition("-alpha-")[2]
    early = "-alpha-" in rest and int(alpha) < 8
    return "systemcore", (3, 14) if early else (3, 15)


def test_each_supported_wpilib_finds_bytecode_for_its_robot_python():
    hook = _hook()
    supported = [row["version"] for row in json.loads(_GUARD.read_text())["supported"]]
    assert supported
    for version in supported:
        robot, python = _robot_python(version)
        assert python in hook.ROBOT_PYTHON[robot], (
            f"WPILib {version} runs CPython {python} on the {robot}; its wheel carries "
            f"bytecode for {hook.ROBOT_PYTHON[robot]}")
    assert (3, 15) in hook.ROBOT_PYTHON["systemcore"], "RobotPy 2027.0.0a8 and later"


def test_a_wheel_carries_one_bytecode_set_per_robot_python(tmp_path, monkeypatch):
    """the sets sit side by side in __pycache__, named by interpreter"""
    hook = _hook()
    source = tmp_path / "m.py"
    source.write_text("X = 1\n")
    seen = []

    def compile_for(command, **kwargs):
        seen.append(tuple(json.loads(command[-1])))

    monkeypatch.setattr(hook.subprocess, "run", compile_for)
    names = []
    for python in hook.ROBOT_PYTHON["systemcore"]:
        monkeypatch.setenv("TEMPO_ROBOT_PYTHON_%d%d" % python, sys.executable)
        names += [name for _, name in hook.robot_bytecode([(source, "pkg/m.py")],
                                                          tmp_path / "out", python)]
    assert seen == hook.ROBOT_PYTHON["systemcore"]
    assert names == ["pkg/__pycache__/m.cpython-314.opt-1.pyc",
                     "pkg/__pycache__/m.cpython-315.opt-1.pyc"]


def _elf(path, machine):
    """a stand-in library: an ELF header carrying ``machine`` as its e_machine."""
    path.write_bytes(b"\x7fELF\x01\x01" + bytes(12) + machine.to_bytes(2, "little") + bytes(44))
    return path


def test_each_robot_wheel_takes_a_tag_pypi_accepts(tmp_path, monkeypatch):
    """the roboRIO library rides in the py3-none-any wheel and the SystemCore one in a
    manylinux AArch64 wheel; a desktop wheel keeps the tag it is given."""
    hook = _hook()
    (tmp_path / "arm").mkdir()
    arm = _elf(tmp_path / "arm" / "libtempo_core.so", 0x28)
    aarch64 = _elf(tmp_path / "libtempo_core.so", 0xB7)
    for platform, library, expected in (
            ("roborio", arm, ("any", "roborio")),
            ("manylinux_2_34_aarch64", aarch64, ("manylinux_2_34_aarch64", "systemcore")),
            ("manylinux_2_34_x86_64", aarch64, ("manylinux_2_34_x86_64", None)),
            ("win_amd64", aarch64, ("win_amd64", None))):
        monkeypatch.setenv("TEMPO_WHEEL_PLATFORM", platform)
        assert hook.wheel_platform(library) == expected
    assert hook.ROBOTS["roborio"][1] == "tempo/native/roborio/libtempo_core.so"


def test_a_robot_wheel_refuses_another_architecture_and_a_tag_pypi_refuses(tmp_path,
                                                                          monkeypatch):
    hook = _hook()
    (tmp_path / "arm").mkdir()
    arm = _elf(tmp_path / "arm" / "libtempo_core.so", 0x28)
    aarch64 = _elf(tmp_path / "libtempo_core.so", 0xB7)
    for platform, library in (("roborio", aarch64), ("manylinux_2_34_aarch64", arm)):
        monkeypatch.setenv("TEMPO_WHEEL_PLATFORM", platform)
        with pytest.raises(ValueError, match="is not a"):
            hook.wheel_platform(library)
    for platform in ("linux_roborio", "linux_systemcore"):
        monkeypatch.setenv("TEMPO_WHEEL_PLATFORM", platform)
        with pytest.raises(ValueError, match="PyPI refuses"):
            hook.wheel_platform(arm)
