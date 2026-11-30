# WPILib tank drive, RobotPy 2027.0.0a6.post1

RobotPy's `RapidReactCommandBot` example from
[robotpy/mostrobotpy](https://github.com/robotpy/mostrobotpy) `examples/robot`
at tag `2027.0.0a6.post1`, with Tempo planning and driving its autonomous. Its `Drive`
subsystem gains the pose estimator, wheel velocity loop and drivetrain
simulation of the `DifferentialDrivePoseEstimator` example at the same tag,
with that example's gains.
[UPSTREAM.md](UPSTREAM.md) lists every change.

## What Tempo adds

- `subsystems/drive.py`: the `Tempo.configure(...)` call with the drivetrain's
  gearing, top speed, track width, mass and frame, and `getPose()`,
  `resetPose()`, `getRobotRelativeVelocities()` and `driveRobotRelative()`. The last one
  drives each side at the wheel velocity Tempo asks for.
- `rapidreactcommandbot.py`: the "Drive forward" route, 2 m on the blue side
  of the REBUILT 2026 field. `getAutonomousCommand()` returns it in place of the
  timed encoder drive, and Tempo mirrors it on red.
- `constants.py`: the drivetrain values Tempo and the simulation read.
- `robot.py`: `Tempo.warmup()` after the bindings.

The field is the REBUILT 2026 game pack that comes with Tempo.

## Run it in simulation

Install RobotPy 2027.0.0a6.post1 and `robotpy-tempo` as
described on
[Installation](https://docs.tempofrc.com/getting-started/installation/), then
run this from the project folder:

```sh
python -m robotpy sim
```

Enable autonomous. The robot starts at (3.5, 2.5) facing the alliance wall
and drives 2 m forward to (1.5, 2.5). The "Field" entry shows the estimated
pose.

`python -m robotpy test` runs RobotPy's standard robot tests, which include 15
seconds of autonomous.
