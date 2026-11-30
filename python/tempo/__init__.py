"""
tempo: Python / RobotPy port of the Tempo path-planning library.

Public API:
    from tempo import Tempo, Composer, TempoAuto, GamePack, Replanner
    from tempo import Auto, TempoAutos  # named autos and a chooser of them
    from tempo import Alliance, Speed, Arrival
    from tempo import Condition, Angles, Rates
    from tempo import Distances  # units.meters/inches/feet -> float meters
    from tempo import TempoConfig, ReplanSettings, TrajectoryConstraints, FollowerGains
    from tempo import TempoCalibration, MeasuredConfigs  # measure the robot's limits
    from tempo import TempoException
    from tempo import Region  # routing shape: avoid or stay within
    from tempo.wpi import TempoCommand, Setlist, Step, DriveStep

poses, points and speeds are wpimath geometry (``wpimath.geometry.Pose2d``,
``Translation2d``, ``Rotation2d`` and ``wpimath.kinematics.ChassisSpeeds``).
Inputs also take plain numbers where an entry point documents them, such as
``Composer.start_at(x, y, heading_rad)`` and ``to(x, y)``.

the WPI integration layer (tempo.wpi) requires robotpy; commands2 only for
command-based robots, since ``start()`` and ``Tempo.update()`` run an auto
without it.
all other symbols are WPILib-free and safe to import in tests without a robot.
"""

# prints the WPILib version check's note or refusal before anything reaches RobotPy.
from . import _wpilib_version as _wpilib_version_check
_wpilib_version_check.check()

from .types import (
    PIDConstants,
    FollowerGains,
    TrajectoryConstraints,
    ReplanSettings,
    TempoException,
)
from .alliance import Alliance
from .bias import Bias
from .region import Region
from .speed import Speed
from . import angles as Angles
from . import rates as Rates
from . import units as Distances
from .control_law import Control, ControlContext, PathFollower
from .curve_style import CurveStyle
from .replan_mode import ReplanMode
from .field import Field
from .config import (
    TempoConfig, RobotFootprint, Corner, Sensitivity,
    ModuleConfigs, TankConfigs, TankSideConfigs, MecanumConfigs, BumperConfigs,
    LimitsConfigs, MeasuredConfigs, PlanningConfigs, ReplanningConfigs, TerrainConfigs,
)
from .swerve_modules import SwerveModules
from .wheel_tread import WheelTread
from .arrival import Arrival
from .terrain import Terrain
from .game_packs import GamePacks
from .keep_in import KeepIn, Zone
from .avoid_zone import AvoidZone
from .robot_extension import RobotExtension
from .game_pack import GamePack
from .replanner import Replanner
from .composer import (
    Composer,
    NamedBuilder,
    SegmentSpec,
    TimedTrigger,
)
from .tempo_auto import TempoAuto
from .auto import Auto
from .autos import TempoAutos
from .condition import Condition
from .sim import Realism, SimAssert, SimRun
from .tempo_facade import Tempo
from .bindings import tempo_command, tempo_sensor
from .logging import TempoLogging
from .calibration import TempoCalibration, TempoCalibrationResult


# the names the WPILib layer provides, resolved on first use.
_WPI_EXPORTS = frozenset({"Setlist", "Step", "DriveStep"})


def __getattr__(name):
    """keep the core package importable without optional RobotPy dependencies."""
    if name in _WPI_EXPORTS:
        from .wpi import setlist
        return getattr(setlist, name)
    raise AttributeError(name)

__all__ = [
    "PIDConstants", "FollowerGains", "TrajectoryConstraints", "ReplanSettings", "ReplanMode",
    "TempoException",
    "Alliance",
    "Bias", "Region", "Speed", "Angles", "Rates", "Distances",
    "Control", "ControlContext", "PathFollower", "CurveStyle",
    "TempoConfig", "RobotFootprint", "Corner", "Sensitivity",
    "ModuleConfigs", "TankConfigs", "TankSideConfigs", "MecanumConfigs", "BumperConfigs",
    "LimitsConfigs", "MeasuredConfigs", "PlanningConfigs", "ReplanningConfigs",
    "TerrainConfigs", "GamePacks",
    "SwerveModules", "WheelTread", "Arrival", "Terrain",
    "KeepIn", "Zone",
    "AvoidZone",
    "RobotExtension",
    "GamePack",
    "Replanner",
    "Auto", "TempoAutos", "Composer", "NamedBuilder", "Setlist", "Step", "DriveStep",
    "SegmentSpec", "TimedTrigger",
    "TempoAuto",
    "Condition",
    "Realism", "SimAssert", "SimRun", "Field",
    "Tempo",
    "tempo_command", "tempo_sensor",
    "TempoLogging",
    "TempoCalibration", "TempoCalibrationResult",
]
