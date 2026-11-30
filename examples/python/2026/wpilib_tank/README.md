# WPILib tank drive, RobotPy 2026

RobotPy's `RamseteCommand` example from
[robotpy/examples](https://github.com/robotpy/examples) at commit
`70cfcfc3965229309c3b0b6264e1789225d080b0`, on RobotPy 2026.2.2, with Tempo
planning and driving its autonomous path. [UPSTREAM.md](UPSTREAM.md) lists
every file that changed.

## What Tempo adds

- `constants.py`: `kTempoConfig`, the drivetrain Tempo plans for, built from
  the example's constants plus a gearing, current limit, robot mass and frame
  size.
- `subsystems/driveSubsystem.py`: the `Tempo.configure(...)` call, and
  `getRobotRelativeSpeeds()` and `driveRobotRelative()`. The second runs each
  side's wheel speed with the feedforward and PID gains the example gave
  `RamseteCommand`.
- `robotcontainer.py`: the "Example path" route, an 's' curve on the blue side
  of the REBUILT 2026 field in place of the example's trajectory.
  `getAutonomousCommand()` returns it, and Tempo mirrors it on red.
- `robot.py`: `Tempo.warmup()` at the end of `robotInit()`.

The field is the REBUILT 2026 game pack that comes with Tempo.

## Run it in simulation

Install RobotPy 2026.2.2 and `robotpy-tempo` as described on
[Installation](https://docs.tempofrc.com/getting-started/installation/), then
run this from the project folder:

```sh
python -m robotpy sim
```

Enable autonomous in the simulator. The robot's odometry starts at (3.5, 5.5)
facing the alliance wall, drives the 's' and stops at (1.1, 5.5). The Field
view shows the example's simulated drivetrain pose, which starts at the field
origin, so it draws the same 's' from there.

`python -m robotpy test` runs pyfrc's standard tests, which include 15 seconds
of autonomous.
