#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#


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
            .start_at(4.77, 1.53, 0.0)
            .origin_alliance(Alliance.BLUE)
            .reset_odometry(True)
            .to(6.77, 1.53, 0.0)
        )

    @staticmethod
    def example_path() -> Composer:
        """An auto routine that drives an 's' curve, facing the alliance wall the whole way."""
        return (
            Composer.named("Example path")
            .start_at(4.77, -1.47, 0.0)
            .origin_alliance(Alliance.BLUE)
            .reset_odometry(True)
            .to(5.57, -1.07, 0.0)
            .to(6.37, -1.87, 0.0)
            .to(7.17, -1.47, 0.0)
        )
