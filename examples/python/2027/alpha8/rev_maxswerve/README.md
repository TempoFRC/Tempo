# REV MAXSwerve, Python, RobotPy 2027 alpha-8

RobotPy's port of REV's MAXSwerve template,
[robotpy-rev](https://github.com/robotpy/robotpy-rev) `examples/maxswerve` at
tag `2027.0.0a9` (`a5d5c10ff653`, which pins `wpilib==2027.0.0a8`), with Tempo
added. [UPSTREAM.md](UPSTREAM.md) lists every file that differs from it.

## What Tempo adds

- `pyproject.toml` with RobotPy `2027.0.0a8`, `commands2`, `robotpy-rev` and
  `robotpy-tempo`. The upstream folder has none.
- `subsystems/drivesubsystem.py` builds the Tempo config from
  `ModuleConstants`, `DriveConstants` and `AutoConstants` and calls
  `Tempo.configure(...)` in its constructor.
- `robotcontainer.py` `get_autonomous_command()` returns "Example path", an
  S-curve in the blue alliance zone of the REBUILT field in place of the
  trajectory and its `SwerveControllerCommand`. Tempo mirrors it on red.
- `robot.py` starts `Tempo.warmup()`.

## Run it in simulation

Install Tempo as the
[installation page](https://docs.tempofrc.com/getting-started/installation/)
describes, then:

```sh
python -m robotpy sim
```

Pick **Autonomous** and enable. REV's templates don't simulate the
drivetrain, so the robot stays where the auto puts it: the pose resets to
`(3.5, 2.0)` and Tempo commands the modules along the path, but the SPARK
encoders and the gyro never change, so Tempo ends the route when the first leg
stalls. Driving the path needs a drivetrain simulation or a robot.
`python -m robotpy test` runs the template's tests, which run the auto.
