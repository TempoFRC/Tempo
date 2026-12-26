"""where a robot's game pack comes from: a pack in the robot's config, else
``deploy/tempo/game.toml`` beside the robot program, else the pack bundled
with Tempo for its WPILib year. The robot runs from a project directory of
its own: WPILib's deploy directory in simulation is ``deploy/`` beside the
robot program's ``robot.py``, which ``robotpy sim`` and pyfrc name through
``robotpy.main.robot_py_path``.
"""

from __future__ import annotations

import math
import shutil

import pytest

from _year import Pose2d, Rotation2d, call, cmd, with_name
from field import pose, red
from harness import distance
from swerve import SwerveDrive, SwerveRobot, robot_config

from tempo import Alliance, Composer, GamePack, GamePacks, Setlist, Tempo, TempoException

REEFSCAPE = ("website", "public", "examples", "reefscape-2025.toml")

#: a 20 m square field with nothing on it.
OPEN_FIELD = """
[meta]
name = "Open field"
year = 2026
version = 1

[field]
lengthM = 20.0
widthM = 10.0
origin = "alwaysBlue"
symmetry = "rotational"
"""


@pytest.fixture
def project(tmp_path, monkeypatch):
    """an empty robot project directory holding the robot program."""
    import robotpy.main
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(robotpy.main, "robot_py_path", tmp_path / "robot.py")
    return tmp_path


def deploy(project, source=None, name="game.toml", text=None):
    directory = project / "deploy" / "tempo"
    directory.mkdir(parents=True, exist_ok=True)
    if text is not None:
        (directory / name).write_text(text, encoding="utf-8")
    else:
        shutil.copyfile(source, directory / name)


class PackRobot(SwerveRobot):
    """runs a short blue route from (2, 1) to (3, 1.5) in whichever pack it loaded."""

    def build_autos(self) -> None:
        route = (Composer.start_at(Pose2d(2.0, 1.0, Rotation2d(0.0)))
                 .origin_alliance(Alliance.BLUE).reset_odometry(True).to(3.0, 1.5, 0.0))
        self.routine = Setlist.named("Short").drive(route)

    def default_auto(self):
        return self.routine


def run_short_on_red(sim) -> Pose2d:
    sim.select_autonomous_disabled(0.2)
    sim.autonomous()
    sim.run_until(sim.robot.auto_done, 10.0, "the auto finishing")
    return sim.robot.drive.get_pose()


def mirrored(length_m: float, width_m: float) -> Pose2d:
    return Pose2d(length_m - 3.0, width_m - 1.5, Rotation2d(math.pi))


class BundledPackRobot(PackRobot):
    """runs the same short route, written in the bundled pack's frame."""

    def build_autos(self) -> None:
        route = (Composer.start_at(pose(2.0, 1.0))
                 .origin_alliance(Alliance.BLUE).reset_odometry(True).to(pose(3.0, 1.5)))
        self.routine = Setlist.named("Short").drive(route)


def test_the_bundled_pack_loads_without_a_deploy_file(sim_factory, project):
    sim = sim_factory(BundledPackRobot, station="Red1").start()
    pack = Tempo.pack()
    assert pack.field_length_m() == pytest.approx(16.541)
    assert pack.has_element("hub")
    end = run_short_on_red(sim)
    assert distance(end, red(pose(3.0, 1.5))) < 0.06


def test_deploy_tempo_game_toml_replaces_the_bundled_pack(sim_factory, project, repository):
    deploy(project, repository.joinpath(*REEFSCAPE))
    sim = sim_factory(PackRobot, station="Red1").start()
    pack = Tempo.pack()
    assert pack.field_length_m() == pytest.approx(17.548)
    assert pack.has_element("reef") and not pack.has_element("hub")
    end = run_short_on_red(sim)
    assert distance(end, mirrored(17.548, 8.052)) < 0.06


class CodePackRobot(PackRobot):
    def robotInit(self) -> None:
        Tempo.use_game_pack_for_testing(GamePack.from_toml(OPEN_FIELD))
        super().robotInit()


def test_a_test_pack_wins_over_the_deploy_file(sim_factory, project, repository):
    deploy(project, repository.joinpath(*REEFSCAPE))
    sim = sim_factory(CodePackRobot, station="Red2").start()
    assert Tempo.pack().field_length_m() == pytest.approx(20.0)
    end = run_short_on_red(sim)
    assert distance(end, mirrored(20.0, 10.0)) < 0.06


class ConfigPackRobot(PackRobot):
    """names a shipped pack in its config, over a deploy file."""

    def pack_part(self):
        return GamePacks.REBUILT_2026

    def robotInit(self) -> None:
        self.auto = None
        self.drive = SwerveDrive(configure=False)
        Tempo.configure(
            self.drive.get_pose, self.drive.reset_pose,
            self.drive.get_robot_relative_speeds, self.drive.run_velocity,
            robot_config().with_game_pack(self.pack_part()),
            self.drive)
        from recorder import Recorder
        from tempo import TempoAutos
        self.recorder = Recorder()
        self.build_autos()
        self.autos = TempoAutos.chooser(self.default_auto())
        call(self.drive, "setDefaultCommand",
             with_name(cmd("run")(self.drive.stop, self.drive), "Idle"))


def test_a_shipped_pack_in_the_config_wins_over_the_deploy_file(sim_factory, project,
                                                                repository):
    deploy(project, repository.joinpath(*REEFSCAPE))
    sim = sim_factory(ConfigPackRobot, station="Blue1").start()
    assert Tempo.pack().has_element("hub")
    end = run_short_on_red(sim)
    assert distance(end, Pose2d(3.0, 1.5, Rotation2d())) < 0.06


class LoadedPackRobot(ConfigPackRobot):
    """names a loaded pack in its config, over a deploy file."""

    def pack_part(self):
        return GamePack.from_toml(OPEN_FIELD)


def test_a_loaded_pack_in_the_config_wins_over_the_deploy_file(sim_factory, project, repository):
    deploy(project, repository.joinpath(*REEFSCAPE))
    sim = sim_factory(LoadedPackRobot, station="Red2").start()
    assert Tempo.pack().field_length_m() == pytest.approx(20.0)
    end = run_short_on_red(sim)
    assert distance(end, mirrored(20.0, 10.0)) < 0.06


@pytest.mark.parametrize("files", [
    {"game.toml": OPEN_FIELD, "other.toml": OPEN_FIELD.replace("widthM = 10.0", "widthM = 8.0")},
    {"field.toml": OPEN_FIELD},
], ids=["old-pack-beside-game.toml", "misnamed"])
def test_an_old_or_misnamed_deploy_pack_does_not_stop_the_robot(sim_factory, project, files):
    for name, text in files.items():
        deploy(project, name=name, text=text)
    sim_factory(PackRobot, station="Blue1").start()
    assert Tempo.pack().field_width_m() == 10.0


def test_several_deploy_packs_and_no_game_toml_stop_the_robot_with_a_tempo_message(
        sim_factory, project):
    for name in ("left.toml", "right.toml"):
        deploy(project, name=name, text=OPEN_FIELD)
    with pytest.raises(AssertionError) as raised:
        sim_factory(PackRobot, station="Blue1").start()
    cause = raised.value.__cause__
    assert isinstance(cause, TempoException), repr(cause)
    assert "none is named game.toml (left.toml, right.toml)" in str(cause)
