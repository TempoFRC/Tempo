"""
Pose: a field pose with a fluent builder, unit helpers, and a named-pose
registry that round-trips through ``deploy/tempo-poses.json``.

Python port of the Java ``com.tempo.wpi.Pose``. Requires robotpy (wpimath /
wpilib). A ``Pose`` quacks like a WPILib ``Pose2d`` (``getX``/``getY``/
``getRotation``), so it drops straight into ``Composer.start_at`` / ``.to``.

three ways to get a pose::

    Pose.at(3.3, 4.03).heading_deg(90)              # meters + degrees
    Pose.at(inches(130), inches(159)).heading(0.0)  # mixed units
    Pose.named("hubLeftScore")                       # from the registry

capture one live from the robot::

    controller.button(7).onTrue(
        Pose.capture_command(drive.getPose, lambda: "hubLeftScore"))
"""

from __future__ import annotations
from .. import _console

import json
import math
from pathlib import Path
from typing import Callable, Dict, Optional

from .. import _core_math, _wpi_compat
from .._geometry import point_xy

_WpiPose2d = _wpi_compat.wpimath_type("Pose2d")
Rotation2d = _wpi_compat.wpimath_type("Rotation2d")


class Pose:
    """a field pose. Immutable; builder methods return new instances."""

    __slots__ = ("_x", "_y", "_rad")

    def __init__(self, x_m: float, y_m: float, rad: float) -> None:
        """a pose at (``x_m``, ``y_m``) facing ``rad``; :meth:`at` is the usual
        way to make one.

        :param x_m: the x coordinate, in meters
        :param y_m: the y coordinate, in meters
        :param rad: the heading, in radians
        """
        self._x = x_m
        self._y = y_m
        self._rad = rad

    # construction

    @staticmethod
    def at(x_meters: float, y_meters: float) -> "Pose":
        """pose at (``x_meters``, ``y_meters``), heading 0 rad. Chain
        :meth:`heading` or :meth:`heading_deg` to rotate.

        :param x_meters: the x coordinate, in meters
        :param y_meters: the y coordinate, in meters

        :returns: a new Pose with heading 0
        """
        return Pose(x_meters, y_meters, 0.0)

    @staticmethod
    def named(name: str) -> "Pose":
        """look up a pose by name from the ``deploy/tempo-poses.json`` registry.

        :param name: the name the pose was captured under

        :returns: the named pose

        :raises ValueError: if no pose has that name
        """
        p = _PoseRegistry.get(name)
        if p is None:
            raise ValueError(
                f"no pose named '{name}' in {_PoseRegistry.file_location()} "
                f"(known: {_PoseRegistry.known_names()})"
            )
        return p

    # capture

    @staticmethod
    def capture(name: str, pose) -> None:
        """save ``pose`` under ``name`` and persist to ``deploy/tempo-poses.json``.
        Existing entries with the same name are overwritten. Logs the capture
        to stdout.

        :param name: the name to save the pose under
        :param pose: the field-frame pose to save, a ``Pose`` or WPILib ``Pose2d``
        """
        p = Pose._coerce(pose)
        _PoseRegistry.put(name, p)
        _console.say_here(
            f"[Tempo] captured pose '{name}' = "
            f"({p._x:.3f}, {p._y:.3f}, {math.degrees(p._rad):.1f} deg) "
            f"-> {_PoseRegistry.file_location()}"
        )

    @staticmethod
    def capture_command(pose_supplier: Callable[[], object], name_supplier: Callable[[], str]):
        """a commands2 Command that captures the drivetrain pose under the
        supplied name when scheduled. Runs while disabled.

        :param pose_supplier: answers the pose to capture, read when the
            command runs
        :param name_supplier: answers the name to save it under, read when the
            command runs

        :returns: a command that captures once and runs while disabled
        """
        command = _wpi_compat.commands2_factory("run_once")(
            lambda: Pose.capture(name_supplier(), pose_supplier()))
        return _wpi_compat.call_snake(command, "ignoring_disable", True)

    # builder methods (return new Pose)

    def heading(self, rad: float) -> "Pose":
        """a pose at the same position with the given heading.

        :param rad: the heading, in radians

        :returns: a new Pose
        """
        return Pose(self._x, self._y, rad)

    def heading_deg(self, angle_deg: float) -> "Pose":
        """a pose at the same position with the given heading in degrees.

        :param angle_deg: the heading, in degrees

        :returns: a new Pose
        """
        return self.heading(math.radians(angle_deg))

    def facing(self, other) -> "Pose":
        """a pose at the same position whose heading points at ``other``.

        :param other: the pose to face, a ``Pose`` or WPILib ``Pose2d``

        :returns: a new Pose
        """
        o = Pose._coerce(other)
        return self.heading(_core_math.atan2(o._y - self._y, o._x - self._x))

    # WPILib Pose2d duck-typing (so Composer accepts it directly)

    def getX(self) -> float:  # noqa: N802 - WPILib naming
        """the x coordinate, in meters."""
        return self._x

    def getY(self) -> float:  # noqa: N802
        """the y coordinate, in meters."""
        return self._y

    def getRotation(self) -> Rotation2d:  # noqa: N802
        """the heading, as a WPILib ``Rotation2d``."""
        return Rotation2d(self._rad)

    def to_wpilib(self) -> _WpiPose2d:
        """convert to a real wpimath ``Pose2d``.

        :returns: the pose as a wpimath ``Pose2d``
        """
        return _WpiPose2d(self._x, self._y, Rotation2d(self._rad))

    @staticmethod
    def _coerce(pose) -> "Pose":
        if isinstance(pose, Pose):
            return pose
        x, y = point_xy(pose)
        rotation = pose.rotation() if callable(getattr(pose, "rotation", None)) else pose.getRotation()
        return Pose(x, y, rotation.radians())

    def __repr__(self) -> str:
        return f"Pose({self._x:.3f}, {self._y:.3f}, {math.degrees(self._rad):.1f}°)"



class _PoseRegistry:
    """On-disk pose registry backed by ``deploy/tempo-poses.json``. The file is
    read once per process, on the first lookup or capture; a capture rewrites it
    from the in-memory cache, so an edit made to the file after that first read
    is not picked up until the program restarts."""

    _FILE_NAME = "tempo-poses.json"
    _SCHEMA_VERSION = 1
    _cache: Optional[Dict[str, Pose]] = None

    @classmethod
    def file_location(cls) -> Path:
        from .._wpi_compat import deploy_directory_or_none

        # without a robot program, the project's own deploy/ folder has the same
        # layout a robot does; the two branches differ only in where deploy/
        # lives.
        on_robot = deploy_directory_or_none()
        root = Path(on_robot) if on_robot is not None else Path.cwd() / "deploy"
        deploy = root / cls._FILE_NAME
        # a pre-existing bare cwd registry keeps working until a deploy/ one
        # appears, so an older project migrates without losing its poses.
        legacy = Path.cwd() / cls._FILE_NAME
        if legacy.exists() and not deploy.exists():
            return legacy
        return deploy

    @classmethod
    def get(cls, name: str) -> Optional[Pose]:
        cls._ensure_loaded()
        return cls._cache.get(name)

    @classmethod
    def put(cls, name: str, pose: Pose) -> None:
        cls._ensure_loaded()
        cls._cache[name] = pose
        cls._write_out()

    @classmethod
    def known_names(cls):
        cls._ensure_loaded()
        return sorted(cls._cache.keys())

    @classmethod
    def _ensure_loaded(cls) -> None:
        if cls._cache is not None:
            return
        cls._cache = {}
        f = cls.file_location()
        if not f.exists():
            return
        try:
            root = json.loads(f.read_text(encoding="utf-8"))
            for name, p in (root.get("poses") or {}).items():
                cls._cache[name] = Pose(
                    float(p["x"]), float(p["y"]), float(p["headingRad"])
                )
        except Exception as e:  # noqa: BLE001 - registry is best-effort
            _console.say_here(f"[Tempo] failed to load {f}: {e}")

    @classmethod
    def _write_out(cls) -> None:
        f = cls.file_location()
        root = {
            "schemaVersion": cls._SCHEMA_VERSION,
            "poses": {
                name: {"x": p._x, "y": p._y, "headingRad": p._rad}
                for name, p in cls._cache.items()
            },
        }
        try:
            f.parent.mkdir(parents=True, exist_ok=True)
            f.write_text(json.dumps(root, indent=2), encoding="utf-8")
        except Exception as e:  # noqa: BLE001
            _console.say_here(f"[Tempo] failed to write {f}: {e}")
