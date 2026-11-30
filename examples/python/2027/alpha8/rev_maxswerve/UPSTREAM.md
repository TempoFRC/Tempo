# Upstream

| | |
|---|---|
| Source | [robotpy/robotpy-rev](https://github.com/robotpy/robotpy-rev), folder `examples/maxswerve`, RobotPy's port of REV's MAXSwerve template |
| Ref | robotpy/robotpy-rev at `a5d5c10ff653a4548cb099178b67b78830aef561`, tag `2027.0.0a9` (2026-11-01), which pins `wpilib==2027.0.0a8` |
| License | The files carry the WPILib BSD header. The repository's `LICENSE` puts the RobotPy parts under Apache 2.0 and the REV parts under REV's BSD 3-clause license |

## Removed

- `swervecontrollercommand.py`: the trajectory-following command the replaced auto used.

## Added

- `README.md`: this project's README.
- `UPSTREAM.md`: this file.
- `LICENSE`: robotpy-rev's `LICENSE`, copied from the repository root.
- `WPILib-License.md`: the WPILib BSD license the file headers name, copied from REV's MAXSwerve Java Template.
- `pyproject.toml`: the `robotpy init` file with RobotPy `2027.0.0a8`, the `commands2` component, `robotpy-rev==2027.0.0a9` and `robotpy-tempo`.

## Changed

- `robotcontainer.py`: `get_autonomous_command()` returns the Tempo route "Example path" in place of the WPILib trajectory and `SwerveControllerCommand`, and the imports only that auto used are gone.
- `subsystems/drivesubsystem.py`: the constructor builds a `TempoConfig` from `ModuleConstants`, `DriveConstants` and `AutoConstants` and calls `Tempo.configure(...)`. Adds `get_robot_relative_velocities()`, the measured velocities `Tempo.configure(...)` takes.
- `robot.py`: `__init__()` starts `Tempo.warmup()`, which Python robots call at startup.
