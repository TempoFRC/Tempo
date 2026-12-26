# Upstream

| | |
|---|---|
| Template | WPILib "Command v2 Robot" (`commandv2`), [allwpilib](https://github.com/wpilibsuite/allwpilib) `wpilibjExamples/src/main/java/org/wpilib/templates/commandv2` at tag `v2027.0.0-alpha-8` (wpilibsuite/allwpilib commit `4817543253e343afcf2b630537e995d74d21db62`) |
| Project files | The WPILib VS Code project creator from `vscode-wpilib-2027.0.0-alpha-8.vsix`: its Java Gradle base and shared files, the template in package `first.robot`, `src/main/deploy/example.txt` and `vendordeps/CommandsV2.json` |
| Drive | WPILib's `differentialdriveposeestimator` example, `wpilibjExamples/src/main/java/org/wpilib/examples/differentialdriveposeestimator` at tag `v2027.0.0-alpha-8` (wpilibsuite/allwpilib commit `4817543253e343afcf2b630537e995d74d21db62`): `Drivetrain.java`, and the camera topic and joystick drive from its `Robot.java` (WPILib 2027 has no command-based differential drive example with odometry, so the drive class of this timed-robot example becomes a subsystem) |
| WPILib | GradleRIO `2027.1-1.0-beta` |
| License | WPILib BSD license, `WPILib-License.md` as the project creator writes it |

## Removed

Nothing.

## Added

| File | What |
|---|---|
| `vendordeps/Tempo-wpilib2027-beta1.json` | The Tempo vendordep, as Tempo releases it |
| `src/main/java/first/robot/subsystems/Drivetrain.java` | The example's `Drivetrain`, now a `SubsystemBase` whose `periodic()` and `simulationPeriodic()` the scheduler runs. Added: the robot mass and frame and bumper sizes for Tempo, `Tempo.configure(...)` at the end of the constructor with a tank config from the simulation's motors, gearing, wheel radius and track width, `getRobotRelativeVelocities()`, `driveRobotRelative(ChassisVelocities)` (through the example's `drive(...)`), `getPose()`, and `resetPose(Pose2d)`, which in simulation also moves the simulated robot and restarts its encoders. Fixed: `OnboardIMUSim.setYaw(...)` gets the simulated heading without the example's minus sign, since `OnboardIMU` reads yaw counterclockwise-positive and the negated heading turned the estimate the wrong way |
| `README.md` | What the project is and how to run it |
| `UPSTREAM.md` | This file |

## Changed

| File | Change |
|---|---|
| `src/main/java/first/robot/commands/Autos.java` | Adds `examplePath()`, the Tempo route "Example path". The template's `exampleAuto` stays |
| `src/main/java/first/robot/RobotContainer.java` | Builds the drivetrain on the example's camera topic, with the example's slew-limited gamepad drive as its default command, builds the path, plans it while disabled, and returns it from `getAutonomousCommand()` |
| `.wpilib/wpilib_preferences.json` | Team number 0 (the project creator writes the team number it is given) |

Every other file is as the project creator writes it, line endings included.

## Moved to WPILib 2027.1-1.0-beta

The project is the alpha-8 example with the names WPILib 2027.1-1.0-beta uses. That
release's own `commandv2` template has no `RobotContainer`; this project keeps it.

| File | Change |
|---|---|
| `build.gradle` | GradleRIO `2027.1-1.0-beta`. The deploy target class is `Systemcore`, and the unused `includeDesktopSupport` is gone |
| `settings.gradle` | The WPILib install folder is `2027`, under `wpilib` on macOS |
| `.wpilib/wpilib_preferences.json` | `projectVersion` `2027.1-1` in place of `projectYear` |
| `vendordeps/CommandsV2.json` | The copy at allwpilib tag `v2027.1-1.0-beta` (wpilibsuite/allwpilib commit `3a04a9104501d41c2ea4faf74c307eb6f95d2d0f`) |
| `src/main/java/first/robot/Robot.java` | The `...Init` and `...Exit` methods are `...Start` and `...End` |
| `src/main/java/first/robot/subsystems/Drivetrain.java` | `Encoder` is `QuadratureEncoder`, `EncoderSim` is `QuadratureEncoderSim` and wpimath's `Units` is `UnitConversions` |

The Gradle and preferences changes are those of the
[vscode-wpilib](https://github.com/wpilibsuite/vscode-wpilib) project creator at tag
`v2027.1.1-beta-1`.
