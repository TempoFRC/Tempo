# Upstream

| | |
|---|---|
| Template | WPILib "Command v2 Robot" (`commandv2`), [allwpilib](https://github.com/wpilibsuite/allwpilib) `wpilibjExamples/src/main/java/org/wpilib/templates/commandv2` at tag `v2027.0.0-alpha-6` (wpilibsuite/allwpilib commit `878da3d54cbc6b64d663bded17d87d5bed040ed9`) |
| Project files | The WPILib VS Code project creator from `vscode-wpilib-2027.0.0-alpha-6.vsix`: its Java Gradle base and shared files, the template in package `first.robot`, `src/main/deploy/example.txt` and `vendordeps/CommandsV2.json` |
| Drive | WPILib's `differentialdriveposeestimator` example, `wpilibjExamples/src/main/java/org/wpilib/examples/differentialdriveposeestimator` at tag `v2027.0.0-alpha-6` (wpilibsuite/allwpilib commit `878da3d54cbc6b64d663bded17d87d5bed040ed9`): `Drivetrain.java`, and the camera topic and joystick drive from its `Robot.java` (WPILib 2027 has no command-based differential drive example with odometry, so the drive class of this timed-robot example becomes a subsystem) |
| WPILib | GradleRIO `2027.0.0-alpha-6` |
| License | WPILib BSD license, `WPILib-License.md` as the project creator writes it |

## Removed

Nothing.

## Added

| File | What |
|---|---|
| `vendordeps/Tempo-wpilib2027-alpha6.json` | The Tempo vendordep, as Tempo releases it |
| `src/main/java/first/robot/subsystems/Drivetrain.java` | The example's `Drivetrain`, now a `SubsystemBase` whose `periodic()` and `simulationPeriodic()` the scheduler runs. Added: the robot mass and frame and bumper sizes for Tempo, `Tempo.configure(...)` at the end of the constructor with a tank config from the simulation's motors, gearing, wheel radius and track width, `getRobotRelativeVelocities()`, `driveRobotRelative(ChassisVelocities)` (through the example's `drive(...)`), `getPose()`, and `resetPose(Pose2d)`, which in simulation also moves the simulated robot and restarts its encoders. Fixed: `OnboardIMUSim.setYaw(...)` gets the simulated heading without the example's minus sign, since `OnboardIMU` reads yaw counterclockwise-positive and the negated heading turned the estimate the wrong way, and the camera target is AprilTag 1 as on alpha-7 and later, since the alpha-6 example asked for tag 0, which the 2024 field does not have, and the robot program stopped at startup |
| `README.md` | What the project is and how to run it |
| `UPSTREAM.md` | This file |

## Changed

| File | Change |
|---|---|
| `src/main/java/first/robot/commands/Autos.java` | Adds `examplePath()`, the Tempo route "Example path". The template's `exampleAuto` stays |
| `src/main/java/first/robot/RobotContainer.java` | Builds the drivetrain on the example's camera topic, with the example's slew-limited gamepad drive as its default command, builds the path, plans it while disabled, and returns it from `getAutonomousCommand()` |
| `.wpilib/wpilib_preferences.json` | Team number 0 (the project creator writes the team number it is given) |

Every other file is as the project creator writes it, line endings included.
