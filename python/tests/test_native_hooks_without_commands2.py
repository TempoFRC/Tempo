"""a robot without RobotPy's command library: ``tempo`` and ``tempo.wpi``
import with commands2 blocked, an auto of plain callables runs to its end
through ``start()`` and ``Tempo.update()``, and a ``TempoAutos`` chooser is
built and its pick pre-planned by ``Tempo.update()`` while disabled. Runs in a
fresh interpreter, since this one may have imported commands2 already."""

from __future__ import annotations

import os
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

pytest.importorskip("wpimath")

from .conftest import _MINIMAL_PACK_TOML, _native_available  # noqa: E402

_SCRIPT = textwrap.dedent('''
    import ctypes, importlib.abc, sys

    class _Block(importlib.abc.MetaPathFinder):
        def find_spec(self, name, path=None, target=None):
            if name == "commands2" or name.startswith("commands2."):
                raise ImportError("commands2 is not installed")
            return None

    sys.meta_path.insert(0, _Block())

    import tempo
    import tempo.wpi
    from tempo import Alliance, Composer, GamePack, Setlist, Tempo
    from tempo.tempo_facade import _Drivetrain
    from tempo._geometry import _Point, _Pose
    from tempo._native import _lib
    from tempo.config import _ResolvedConfig
    from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints
    from tempo._geometry import as_pose, out_pose
    assert "commands2" not in sys.modules

    config = _ResolvedConfig(ReplanSettings.defaults(), TrajectoryConstraints(5.0, 6.0, 7.0),
                         FollowerGains.defaults(), 0.2)
    pack = GamePack.from_toml(PACK)
    Tempo.config = classmethod(lambda cls: config)
    Tempo.pack = classmethod(lambda cls: pack)
    Tempo._active_pack = pack
    Tempo._active_config = config
    Tempo._alliance_source = lambda: Alliance.BLUE

    state = {"t": 100.0, "pose": _Pose(0.5, 0.5, 0.0), "speeds": None, "sim": None}

    def place(at):
        state["pose"] = at
        state["sim"] = _lib.tempo_sim_physics_new(
            at.x_m, at.y_m, at.heading_rad, 0.02, 0.0, 0.0, 0.0, 0.0, 0.0, 0)

    def advance():
        speeds = state["speeds"]
        out = (ctypes.c_double * 8)()
        vx, vy, omega = (0.0, 0.0, 0.0) if speeds is None else (speeds.vx, speeds.vy, speeds.omega)
        _lib.tempo_sim_physics_step(state["sim"], vx, vy, omega, out)
        state["pose"] = _Pose(out[3], out[4], out[5])
        state["t"] += 0.02

    place(state["pose"])
    Setlist._set_clock_for_testing(lambda: state["t"])
    Setlist.configure(_Drivetrain(), lambda: out_pose(state["pose"]),
                      lambda pose: place(as_pose(pose)), lambda speeds: state.update(speeds=speeds))

    log = []
    loops = {"n": 0}
    first = (Composer.start_at(_Pose(2.0, 2.0, 0.0)).reset_odometry(True).to(_Point(4.0, 2.0))
             .run_before(lambda: log.append("before"))
             .run_after(wait_until=lambda: loops["n"] > 150))
    second = (Composer.start_at(_Pose(4.5, 2.5, 0.0)).to(_Point(6.0, 2.5))
              .run(0, 1, lambda: log.append("start"), lambda: log.append("end")))
    auto = Setlist.named("no scheduler").drive(first).drive(second).then(lambda: log.append("done"))
    # the robot is enabled, as it is in autonomous.
    import wpilib
    from wpilib.simulation import DriverStationSim
    # RobotPy 2027.0.0a7 spells these in snake_case, and both 2027 alphas keep
    # the robot state on RobotState.
    (getattr(DriverStationSim, "set_enabled", None) or DriverStationSim.setEnabled)(True)
    (getattr(DriverStationSim, "notify_new_data", None) or DriverStationSim.notifyNewData)()
    robot_state = getattr(wpilib, "RobotState", wpilib.DriverStation)
    assert not (getattr(robot_state, "is_disabled", None) or robot_state.isDisabled)()
    # a disabled-loop warm-up of the selected auto asks no scheduler about its routes.
    auto.warmup()
    auto.warmup()
    auto.start()
    while not auto.is_finished() and loops["n"] < 3000:
        loops["n"] += 1
        Tempo.update()
        advance()
    assert auto.is_finished(), "the auto did not finish"
    assert log == ["before", "start", "end", "done"], log
    assert abs(state["pose"].x_m - 6.0) < 0.1 and abs(state["pose"].y_m - 2.5) < 0.1
    assert "commands2" not in sys.modules
    print("NATIVE AUTO OK", loops["n"])
''')


def test_an_auto_runs_without_commands2_installed():
    if not _native_available():
        pytest.skip("libtempo_core not built; run: cd rust && cargo build --release")
    script = "PACK = " + repr(_MINIMAL_PACK_TOML) + "\n" + _SCRIPT
    env = dict(os.environ, TEMPO_PLANNING_MODE="replay")
    root = str(Path(__file__).resolve().parent.parent)
    env["PYTHONPATH"] = root + os.pathsep + env.get("PYTHONPATH", "")
    result = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True,
                            env=env, cwd=root, timeout=120)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "NATIVE AUTO OK" in result.stdout


_CHOOSER_SCRIPT = textwrap.dedent('''
    import importlib.abc, sys

    class _Block(importlib.abc.MetaPathFinder):
        def find_spec(self, name, path=None, target=None):
            if name == "commands2" or name.startswith("commands2."):
                raise ImportError("commands2 is not installed")
            return None

    sys.meta_path.insert(0, _Block())

    import wpilib
    from tempo import Alliance, Composer, GamePack, Setlist, Tempo, TempoAutos
    from tempo.tempo_facade import _Drivetrain
    from tempo._geometry import _Point, _Pose, out_pose
    from tempo.config import _ResolvedConfig
    from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints

    config = _ResolvedConfig(ReplanSettings.defaults(), TrajectoryConstraints(5.0, 6.0, 7.0),
                         FollowerGains.defaults(), 0.2)
    pack = GamePack.from_toml(PACK)
    Tempo.config = classmethod(lambda cls: config)
    Tempo.pack = classmethod(lambda cls: pack)
    Tempo._active_pack = pack
    Tempo._active_config = config
    Tempo._alliance_source = lambda: Alliance.BLUE
    pose = {"at": _Pose(2.0, 2.0, 0.0)}
    Setlist.configure(_Drivetrain(), lambda: out_pose(pose["at"]), lambda p: None,
                      lambda speeds: None)

    taxi = Setlist.named("Taxi").drive(
        Composer.start_at(_Pose(2.0, 2.0, 0.0)).reset_odometry(True).to(_Point(4.0, 2.0)))
    other = Setlist.named("Other").drive(
        Composer.start_at(_Pose(2.0, 2.0, 0.0)).reset_odometry(True).to(_Point(4.0, 4.0)))
    chooser = TempoAutos.chooser(taxi)
    # RobotPy 2026 builds a wpilib.SendableChooser; 2027 has none and builds
    # a tunables.Selectable.
    if hasattr(wpilib, "SendableChooser"):
        stock = wpilib.SendableChooser
    else:
        import tunables
        stock = tunables.Selectable
    assert isinstance(chooser, stock), type(chooser)
    assert TempoAutos.selected() is taxi
    # the robot starts disabled: each update pre-plans the pick.
    for _ in range(200):
        Tempo.update()
        if taxi._start_root().warm_progress().ready:
            break
    assert taxi._start_root().warm_progress().ready, "the pick was not pre-planned"
    assert "commands2" not in sys.modules
    print("CHOOSER OK")
''')


def test_a_chooser_is_built_and_its_pick_pre_planned_without_commands2_installed():
    if not _native_available():
        pytest.skip("libtempo_core not built; run: cd rust && cargo build --release")
    script = "PACK = " + repr(_MINIMAL_PACK_TOML) + "\n" + _CHOOSER_SCRIPT
    env = dict(os.environ, TEMPO_PLANNING_MODE="replay")
    root = str(Path(__file__).resolve().parent.parent)
    env["PYTHONPATH"] = root + os.pathsep + env.get("PYTHONPATH", "")
    result = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True,
                            env=env, cwd=root, timeout=120)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "CHOOSER OK" in result.stdout
