# WPILib mecanum drive, RobotPy 2027.0.0a6.post1

The `MecanumBot` drivetrain from
[robotpy/mostrobotpy](https://github.com/robotpy/mostrobotpy) `examples/robot`
at tag `2027.0.0a6.post1`, in the command-based project of the `HatchbotInlined` example
at the same tag, with Tempo planning and driving the autos. RobotPy has no
command-based mecanum example for WPILib 2027.0.0-alpha-6. [UPSTREAM.md](UPSTREAM.md)
lists every file and change.

## What Tempo adds

- `subsystems/drivetrain.py`: the `Tempo.configure(...)` call with the
  drivetrain's wheel positions and velocity limits, and `getPose()`,
  `resetPose()`, `getRobotRelativeVelocities()` and `driveRobotRelative()`. The last one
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

Install RobotPy 2027.0.0a6.post1 and `robotpy-tempo` as
described on
[Installation](https://docs.tempofrc.com/getting-started/installation/), then
run this from the project folder:

```sh
python -m robotpy sim
```

The source has no drivetrain simulation, so the robot does not move in the
simulator. Picking an auto on the "Autonomous" chooser and enabling autonomous
resets the odometry to the route's start, and Tempo plans the route and sends
its velocities to the motors. "Drive forward" drives 2 m from (3.5, 2.5)
toward the alliance wall. "Example path" strafes an 's' from (3.5, 5.5) to
(1.1, 5.5), facing the wall.

`python -m robotpy test` runs RobotPy's standard robot tests, which include 15
seconds of autonomous.
