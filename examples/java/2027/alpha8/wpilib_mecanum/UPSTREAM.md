# Upstream

| | |
|---|---|
| Template | WPILib "Command v2 Robot" (`commandv2`), [allwpilib](https://github.com/wpilibsuite/allwpilib) `wpilibjExamples/src/main/java/org/wpilib/templates/commandv2` at tag `v2027.0.0-alpha-8` (wpilibsuite/allwpilib commit `4817543253e343afcf2b630537e995d74d21db62`) |
| Project files | The WPILib VS Code project creator from `vscode-wpilib-2027.0.0-alpha-8.vsix`: its Java Gradle base and shared files, the template in package `first.robot`, `src/main/deploy/example.txt` and `vendordeps/CommandsV2.json` |
| Drive | WPILib's `mecanumbot` example, `wpilibjExamples/src/main/java/org/wpilib/examples/mecanumbot` at tag `v2027.0.0-alpha-8` (wpilibsuite/allwpilib commit `4817543253e343afcf2b630537e995d74d21db62`): `Drivetrain.java`, and the joystick drive from its `Robot.java` (WPILib 2027 has no command-based mecanum example with odometry, so the drive class of this timed-robot example becomes a subsystem) |
| WPILib | GradleRIO `2027.0.0-alpha-8` |
| License | WPILib BSD license, `WPILib-License.md` as the project creator writes it |

## Removed

Nothing.

## Added

| File | What |
|---|---|
| `vendordeps/Tempo-wpilib2027-alpha8.json` | The Tempo vendordep, as Tempo releases it |
| `src/main/java/first/robot/subsystems/Drivetrain.java` | The example's `Drivetrain`, now a `SubsystemBase` whose `periodic()` updates the odometry. Added: an acceleration limit and the frame and bumper sizes for Tempo, `Tempo.configure(...)` at the end of the constructor with a mecanum config from the wheel locations and limits, `getRobotRelativeVelocities()`, `driveRobotRelative(ChassisVelocities)` (through the example's `drive(...)`), `getPose()` and `resetPose(Pose2d)`. Fixed: the encoders get a distance per pulse, a 0.0508 m wheel radius over 4096 counts as in WPILib's `differentialdriveposeestimator` example, since the example's odometry and wheel velocity loops read meters and it set none |
| `README.md` | What the project is and how to run it |
| `UPSTREAM.md` | This file |

## Changed

| File | Change |
|---|---|
| `src/main/java/first/robot/commands/Autos.java` | Adds `examplePath()`, the Tempo route "Example path". The template's `exampleAuto` stays |
| `src/main/java/first/robot/RobotContainer.java` | Builds the drivetrain with the example's slew-limited gamepad drive as its default command (field-relative, as the example drives in teleop), builds the path, plans it while disabled, and returns it from `getAutonomousCommand()` |
| `.wpilib/wpilib_preferences.json` | Team number 0 (the project creator writes the team number it is given) |

Every other file is as the project creator writes it, line endings included.
