# WPILib mecanum drive, RobotPy 2027.1.0b1

The `MecanumBot` drivetrain from
[robotpy/mostrobotpy](https://github.com/robotpy/mostrobotpy) `examples/robot`
at tag `2027.0.0a8`, in the command-based project of the `HatchbotInlined` example
at the same tag, with Tempo planning and driving the autos. RobotPy has no
command-based mecanum example for WPILib 2027. [UPSTREAM.md](UPSTREAM.md)
lists every file and change.

The project is moved to RobotPy 2027.1.0b1.

## What Tempo adds

- `subsystems/drivetrain.py`: the `Tempo.configure(...)` call with the
  drivetrain's wheel positions and velocity limits, and `get_pose()`,
  `reset_pose()`, `get_robot_relative_velocities()` and `drive_robot_relative()`. The last one
  turns Tempo's velocities into wheel velocities for the drivetrain's own
  feedforward and PID loops. The drivetrain is now a command-based subsystem
  that updates its odometry every loop.
- `commands/autos.py`: two routes on the blue side of the REBUILT 2026 field,
  "Drive forward" and "Example path", in place of the hatch autos. Tempo
  mirrors them on red.
- `robotcontainer.py`: the autonomous chooser holds both routes, with "Drive
  forward" selected.
- `robot.py`: `Tempo.warmup()` after the container.

The field is the REBUILT 2026 game pack that comes with Tempo.

## Run it in simulation

Install RobotPy 2027.1.0b1 and `robotpy-tempo` as
described on
[Installation](https://docs.tempofrc.com/getting-started/installation/), then
run this from the project folder:

```sh
python -m robotpy sim
```

The source has no drivetrain simulation, so the robot does not move in the
simulator. Picking an auto on the "Autonomous" chooser and enabling autonomous
resets the odometry to the route's start, and Tempo plans the route and sends
its velocities to the motors. "Drive forward" drives 2 m from (4.77, 1.53)
toward the alliance wall. "Example path" strafes an 's' from (4.77, -1.47) to
(7.17, -1.47), facing the wall. Coordinates are meters from the field center.

`python -m robotpy test` runs RobotPy's standard robot tests, which include 15
seconds of autonomous.
