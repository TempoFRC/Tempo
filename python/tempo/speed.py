"""Named leg limits. ``Speed.FULL`` is the default.

FULL and CAREFUL are budgets: hardware configurations budget rated velocity, drive
current, and traction before deriving acceleration, and bare constraints use scalar
fractions. CAREFUL's 80% speed and 50% acceleration are its fractions without a
drivetrain model; with one it budgets 95% of rated velocity, 85% of drive current
and 90% of grip. HALF and CRAWL are shares of FULL: every limit, angular limits
included, is FULL's resolved value times the share, with or without a drivetrain
model. An angular limit left at zero inherits the robot-wide cap, which a robot
config scales and bare constraints leave at zero. Levels resolve against the
config active when the leg is composed.
"""

from __future__ import annotations

from ._authoring import query
from enum import Enum
from typing import TYPE_CHECKING

from .types import TrajectoryConstraints

if TYPE_CHECKING:
    from .config import TempoConfig, _ResolvedConfig


class Speed(Enum):
    """named levels, as (velocity, acceleration, centripetal) fractions."""

    #: everything the robot is configured for. The default.
    FULL = (1.00, 1.00, 1.00)
    #: current and traction headroom: 95% rated velocity, 85% current and 90% grip
    #: with a drivetrain model; 80% speed and 50% acceleration without one.
    CAREFUL = (0.80, 0.50, 0.71)
    #: half of every FULL limit, angular limits included.
    HALF = (0.50, 0.50, 0.50)
    #: a quarter of every FULL limit, angular limits included.
    CRAWL = (0.25, 0.25, 0.25)

    @property
    def velocity_fraction(self) -> float:
        """velocity fraction for scalar-only constraints, without a drivetrain model."""
        return self.value[0]

    @property
    def acceleration_fraction(self) -> float:
        """acceleration fraction for scalar-only constraints, without a drivetrain
        model."""
        return self.value[1]

    def constraints(self) -> TrajectoryConstraints:
        """this level resolved against the robot's configured limits.

        :returns: this level's limits under the active config
        """
        from .tempo_facade import Tempo

        return self.of(Tempo.config())

    def of(self, ceiling: TrajectoryConstraints | TempoConfig) -> TrajectoryConstraints:
        """derive from a robot config, or scale explicit scalar-only constraints.

        :param ceiling: the robot config to resolve against, or the limits to scale

        :returns: this level's limits
        """
        if ceiling is None:
            raise ValueError("ceiling must not be None")
        public, resolved = _config_types()
        if isinstance(ceiling, public):
            ceiling = ceiling._resolved()
        elif not isinstance(ceiling, resolved):
            return self._resolve(ceiling)
        # the core resolves every level once per set of config values
        from ._route_config import config_handle
        return config_handle(ceiling).speed(_INDEX[self])

    def _resolve(self, ceiling: TrajectoryConstraints | _ResolvedConfig) -> TrajectoryConstraints:
        physics = angular = None
        if not isinstance(ceiling, TrajectoryConstraints):
            from ._wpi_compat import net_motor_wheel_torque

            config = ceiling
            ceiling = config.constraints
            if self in (Speed.HALF, Speed.CRAWL):
                angular = (config.max_angular_velocity_radps, config.max_angular_acceleration_radps2)
            current = 0.85 if self == Speed.CAREFUL else 1.0
            if getattr(config, "has_module_physics", lambda: False)():
                module = config.module_config
                velocity = module.max_drive_speed_mps
                force = net_motor_wheel_torque(
                    module.drive_motor, module.drive_current_limit_a, module.drive_motor_count,
                    velocity, module.wheel_radius_m, current) / module.wheel_radius_m * len(config.module_offsets_m)
                physics = (velocity, force, module.wheel_cof * 9.81, config.robot_mass_kg)
            elif getattr(config, "differential_config", None) is not None:
                drive = config.differential_config
                velocity = drive.max_drive_speed_mps
                force = sum(net_motor_wheel_torque(
                    side.drive_motor, side.drive_current_limit_a, side.motor_count,
                    velocity, side.wheel_radius_m, current) / side.wheel_radius_m
                    for side in (drive.left, drive.right))
                physics = (velocity, force, drive.wheel_cof * 9.81, config.robot_mass_kg)
        limits = (ceiling.max_velocity_mps, ceiling.max_acceleration_mps2,
                  ceiling.max_centripetal_mps2, ceiling.start_velocity_mps,
                  ceiling.end_velocity_mps, ceiling.max_steer_rate_radps,
                  ceiling.max_angular_velocity_rad_s, ceiling.max_angular_acceleration_rad_s2)
        result = query({"op": "speed", "level": list(Speed).index(self), "constraints": limits,
                        "physics": physics, "angular": angular})
        return TrajectoryConstraints(*result["limits"])


# each level's place, the index the core reads it by
_INDEX = {level: index for index, level in enumerate(Speed)}


def _config_types() -> tuple:
    """``(TempoConfig, _ResolvedConfig)``, imported on first use: the config
    module imports this one's callers."""
    global _CONFIG_TYPES
    if _CONFIG_TYPES is None:
        from .config import TempoConfig, _ResolvedConfig
        _CONFIG_TYPES = (TempoConfig, _ResolvedConfig)
    return _CONFIG_TYPES


_CONFIG_TYPES = None
