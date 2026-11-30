# Upstream

| | |
|---|---|
| Source | [robotpy/mostrobotpy](https://github.com/robotpy/mostrobotpy) `examples/robot/RapidReactCommandBot`, with pieces of `examples/robot/DifferentialDrivePoseEstimator/drivetrain.py` |
| Ref | tag `2027.0.0a7` (`1b554a701ab67886cd198394170ebb6ffe666826`) |
| RobotPy | `2027.0.0a7` |
| License | WPILib BSD license, named in each file's header. `WPILib-License.md` is the repository's `LICENSE.md` at the tag |

The example at this tag imports `wpilib_drivers`, which RobotPy 2027.0.0a7
does not install, so `pyproject.toml` requires `wpilib-drivers` 2027.0.0a7.

## Added

| File | What |
|---|---|
| `pyproject.toml` | Written by `robotpy init` (robotpy-cli 2027.0.1b2), with the `commands2` component on and `robotpy-tempo` and `wpilib-drivers==2027.0.0a7` in `requires` |
| `.gitignore` | Written by `robotpy init` |
| `tests/robot_test.py` | Written by `robotpy add-tests` |
| `WPILib-License.md` | The license the file headers name |
| `README.md`, `UPSTREAM.md` | This project's notes |

## Changed

| File | Change |
|---|---|
| `subsystems/drive.py` | Adds the track-width kinematics, a `DifferentialDrivePoseEstimator` with the example's standard deviations, a `Field2d` that `periodic()` updates and logs it with `telemetry.log("Field", ...)`, and the per-side velocity PID controllers and `SimpleMotorFeedforwardMeters(1, 3)` of `DifferentialDrivePoseEstimator`. Adds that example's drivetrain simulation (its `DifferentialDrivetrainSim` model and `simulation_periodic()`), with the line that sets the gyro from the simulated heading turned into an `OnboardIMUSim` yaw (commented out in the source) so the simulated robot's heading turns. Adds the Tempo methods and calls `Tempo.configure(...)` at the end of `__init__`. `drive_robot_relative()` feeds the `DifferentialDrive` safety timer |
| `constants.py` | Adds `TRACK_WIDTH`, `GEARING`, `CURRENT_LIMIT`, `MAX_VELOCITY`, `MAX_ACCELERATION`, `ROBOT_MASS`, `FRAME_WIDTH`, `FRAME_LENGTH` and `BUMPER_THICKNESS` to `DriveConstants`. The track width and gearing are `DifferentialDrivePoseEstimator`'s. The 80 A current limit is the SPARK MAX's default, since the template states none |
| `rapidreactcommandbot.py` | Builds the Tempo route "Drive forward" in `__init__`. `get_autonomous_command()` returns it in place of `drive_distance_command()` with its timeout. Drops the `AutoConstants` import |
| `robot.py` | Calls `Tempo.warmup()` after `configure_bindings()` |

`AutoConstants` stays in `constants.py` and `drive_distance_command()` stays in
`subsystems/drive.py`, unused by the auto. The intake, storage, shooter and
pneumatics subsystems are unchanged. No file was removed.
