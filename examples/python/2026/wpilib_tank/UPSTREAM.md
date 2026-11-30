# Upstream

| | |
|---|---|
| Source | [robotpy/examples](https://github.com/robotpy/examples), folder `RamseteCommand` |
| Ref | `70cfcfc3965229309c3b0b6264e1789225d080b0` (`main`, 2026-05-02); the folder last changed in `242924b3843fdcc6efc2cefa8eac7bfff8b6bc48` |
| RobotPy | `2026.2.2` |
| License | WPILib BSD license, named in each file's header. The repository has no license file, so `WPILib-License.md` is allwpilib's `LICENSE.md` at `v2026.2.1` |

The example does not run on RobotPy 2026 as published: `commands2` no longer
has `RamseteCommand`, and `physics.py` hands the drivetrain's `ADXRS450_Gyro`
to an `AnalogGyroSim`. Tempo replaces the first and the second is fixed below.

## Added

| File | What |
|---|---|
| `pyproject.toml` | Written by `robotpy init` (robotpy-cli 2026.0.1), with the `commands2` component on and `robotpy-tempo` in `requires` |
| `.gitignore` | Written by `robotpy init` |
| `tests/pyfrc_test.py` | Written by `robotpy add-tests` |
| `WPILib-License.md` | The license the file headers name |
| `README.md`, `UPSTREAM.md` | This project's notes |

## Changed

| File | Change |
|---|---|
| `robotcontainer.py` | `getAutonomousCommand()` returns the Tempo route "Example path", built in `__init__`, in place of the trajectory, `RamseteCommand` and their imports |
| `subsystems/driveSubsystem.py` | Calls `Tempo.configure(...)` at the end of `__init__`. Adds `getRobotRelativeSpeeds()` and `driveRobotRelative()`, a wheel speed loop on the example's `ksVolts`, `kvVoltSecondsPerMeter`, `kaVoltSecondsSquaredPerMeter` and `kPDriveVel` |
| `constants.py` | Adds gearing, current limit, robot mass, frame size and bumper thickness, and `kTempoConfig` built from them and the example's track width, wheel size, motor count, characterization and auto speed limits |
| `robot.py` | Calls `Tempo.warmup()` at the end of `robotInit()` |
| `physics.py` | Uses `ADXRS450_GyroSim` for the drivetrain's `ADXRS450_Gyro`, so the simulation starts |

`subsystems/__init__.py` is unchanged. No file was removed.
