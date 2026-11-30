# Upstream

| | |
|---|---|
| Source | [robotpy/mostrobotpy](https://github.com/robotpy/mostrobotpy) `examples/robot/RapidReactCommandBot`, with pieces of `examples/robot/DifferentialDrivePoseEstimator/drivetrain.py` |
| Ref | tag `2027.0.0a6.post1` (`32efde1314ece2d598ae3ccf372631498a81c841`) |
| RobotPy | `2027.0.0a6.post1` |
| License | WPILib BSD license, named in each file's header. `WPILib-License.md` is the repository's `LICENSE.md` at the tag |

## Added

| File | What |
|---|---|
| `pyproject.toml` | Written by `robotpy init` (robotpy-cli 2027.0.1b2), with the `commands2` component on and `robotpy-tempo` in `requires` |
| `.gitignore` | Written by `robotpy init` |
| `tests/robot_test.py` | Written by `robotpy add-tests` |
| `WPILib-License.md` | The license the file headers name |
| `README.md`, `UPSTREAM.md` | This project's notes |

## Changed

| File | Change |
|---|---|
| `subsystems/drive.py` | Adds the track-width kinematics, a `DifferentialDrivePoseEstimator` with the example's standard deviations, a `Field2d` that `periodic()` updates and publishes it with `SmartDashboard.putData("Field", ...)`, and the per-side velocity PID controllers and `SimpleMotorFeedforwardMeters(1, 3)` of `DifferentialDrivePoseEstimator`. Adds that example's drivetrain simulation (its `DifferentialDrivetrainSim` model and `simulationPeriodic()`), with the line that sets the gyro from the simulated heading turned into an `OnboardIMUSim` yaw (commented out in the source) so the simulated robot's heading turns. Adds the Tempo methods and calls `Tempo.configure(...)` at the end of `__init__`. `driveRobotRelative()` feeds the `DifferentialDrive` safety timer |
| `constants.py` | Adds `kTrackWidth`, `kGearing`, `kCurrentLimit`, `kMaxVelocity`, `kMaxAcceleration`, `kRobotMass`, `kFrameWidth`, `kFrameLength` and `kBumperThickness` to `DriveConstants`. The track width and gearing are `DifferentialDrivePoseEstimator`'s. The 80 A current limit is the SPARK MAX's default, since the template states none |
| `rapidreactcommandbot.py` | Builds the Tempo route "Drive forward" in `__init__`. `getAutonomousCommand()` returns it in place of `driveDistanceCommand()` with its timeout. Drops the `AutoConstants` import |
| `robot.py` | Calls `Tempo.warmup()` after `configureBindings()` |

`AutoConstants` stays in `constants.py` and `driveDistanceCommand()` stays in
`subsystems/drive.py`, unused by the auto. The intake, storage, shooter and
pneumatics subsystems are unchanged. No file was removed.
