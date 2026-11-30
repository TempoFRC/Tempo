#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import math

from tempo import Alliance, Composer

# The routes are on the blue side of the REBUILT field, in meters, and start behind the starting
# line facing the alliance wall. Tempo resets odometry to the start pose and mirrors each route
# on the red alliance.


class Autos:
    """Container for auto command factories."""

    def __init__(self) -> None:
        raise Exception("This is a utility class!")

    @staticmethod
    def drive_forward() -> Composer:
        """A simple auto routine that drives forward 2 meters, and then stops."""
        return (
            Composer.named("Drive forward")
            .start_at(3.5, 2.5, math.pi)
            .origin_alliance(Alliance.BLUE)
            .reset_odometry(True)
            .to(1.5, 2.5, math.pi)
        )

    @staticmethod
    def example_path() -> Composer:
        """An auto routine that drives an 's' curve, facing the alliance wall the whole way."""
        return (
            Composer.named("Example path")
            .start_at(3.5, 5.5, math.pi)
            .origin_alliance(Alliance.BLUE)
            .reset_odometry(True)
            .to(2.7, 5.1, math.pi)
            .to(1.9, 5.9, math.pi)
            .to(1.1, 5.5, math.pi)
        )
