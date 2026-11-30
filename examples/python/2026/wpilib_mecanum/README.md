# WPILib mecanum drive, RobotPy 2026

WPILib's `MecanumControllerCommand` example (allwpilib `v2026.2.1`) in Python
on RobotPy 2026.2.2, with Tempo planning and driving its autonomous path.
RobotPy has no command-based mecanum example, so `robot.py` is RobotPy's
`HatchbotInlined` robot from
[robotpy/examples](https://github.com/robotpy/examples) at commit
`70cfcfc3965229309c3b0b6264e1789225d080b0`, and the constants, container and
drive subsystem are the Java example's, written the way RobotPy writes its
other command-based examples. [UPSTREAM.md](UPSTREAM.md) lists every file and
change.

## What Tempo adds

- `constants.py`: `AutoConstants.kTempoConfig`, the drivetrain Tempo plans
  for: the example's wheel positions and auto limits, and a frame and bumper
  size.
- `subsystems/drivesubsystem.py`: the `Tempo.configure(...)` call, and
  `getRobotRelativeSpeeds()` and `driveRobotRelative()`. The second runs the
  wheel velocity loops `MecanumControllerCommand` ran, with the example's
  feedforward and per-wheel gains.
- `robotcontainer.py`: the "Example path" route, an 's' curve on the blue side
  of the REBUILT 2026 field in place of the example's trajectory, facing the
  alliance wall the whole way. `getAutonomousCommand()` returns it, and Tempo
  mirrors it on red.
- `robot.py`: `Tempo.warmup()` at the end of `robotInit()`.

The field is the REBUILT 2026 game pack that comes with Tempo.

## Run it in simulation

Install RobotPy 2026.2.2 and `robotpy-tempo` as described on
[Installation](https://docs.tempofrc.com/getting-started/installation/), then
run this from the project folder:

```sh
python -m robotpy sim
```

The source has no drivetrain simulation, so the robot does not move in the
simulator. Enabling autonomous resets the odometry to the route's start,
(3.5, 5.5) facing the alliance wall, and Tempo plans the route and sends its
speeds to the motors.

`python -m robotpy test` runs pyfrc's standard tests, which include 15 seconds
of autonomous.
