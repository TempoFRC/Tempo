# Upstream

| | |
|---|---|
| Source | [robotpy/robotpy-rev](https://github.com/robotpy/robotpy-rev), folder `examples/maxswerve`, RobotPy's port of REV's MAXSwerve template |
| Ref | robotpy/robotpy-rev at `f6085a73fd1295b4cc5bc8fa51e6d3761c93c831`, tag `2026.0.4` (2026-03-11) |
| License | The files carry the WPILib BSD header. The repository's `LICENSE` puts the RobotPy parts under Apache 2.0 and the REV parts under REV's BSD 3-clause license |

## Removed

None.

## Added

- `README.md`: this project's README.
- `UPSTREAM.md`: this file.
- `LICENSE`: robotpy-rev's `LICENSE`, copied from the repository root.
- `WPILib-License.md`: the WPILib BSD license the file headers name, copied from REV's MAXSwerve Java Template.
- `pyproject.toml`: the `robotpy init` file with RobotPy `2026.2.2`, the `commands2` component, `robotpy-rev==2026.0.4` and `robotpy-tempo`.

## Changed

- `robotcontainer.py`: `getAutonomousCommand()` returns the Tempo route "Example path" in place of the WPILib trajectory and `SwerveControllerCommand`, and the imports only that auto used are gone.
- `subsystems/drivesubsystem.py`: the constructor builds a `TempoConfig` from `ModuleConstants`, `DriveConstants` and `AutoConstants` and calls `Tempo.configure(...)`. Adds `getRobotRelativeSpeeds()`, the measured speeds `Tempo.configure(...)` takes.
- `subsystems/maxswervemodule.py`: `FeedbackSensor` is imported from `rev`, where robotpy-rev 2026 moved it from `ClosedLoopConfig`. Without it the robot fails at startup, which is why robotpy-rev's example runner skips this example.
- `robot.py`: `robotInit()` starts `Tempo.warmup()`, which Python robots call at startup.
