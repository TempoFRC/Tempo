# Upstream

| | |
|---|---|
| Template | WPILib "Command Robot" (`commandbased`), [allwpilib](https://github.com/wpilibsuite/allwpilib) `wpilibjExamples/src/main/java/edu/wpi/first/wpilibj/templates/commandbased` at tag `v2026.2.1` (wpilibsuite/allwpilib commit `c89401250fbd412ba050f595551d0a451b7307a2`) |
| Project files | The WPILib VS Code project creator from `vscode-wpilib-2026.2.1.vsix`: its Java Gradle base and shared files, the template in package `frc.robot`, `src/main/deploy/example.txt` and `vendordeps/WPILibNewCommands.json` |
| Drive | WPILib's `mecanumcontrollercommand` example, `wpilibjExamples/src/main/java/edu/wpi/first/wpilibj/examples/mecanumcontrollercommand` at tag `v2026.2.1` (wpilibsuite/allwpilib commit `c89401250fbd412ba050f595551d0a451b7307a2`): `subsystems/DriveSubsystem.java` and the `DriveConstants` and `AutoConstants` in `Constants.java` |
| WPILib | GradleRIO `2026.2.1` |
| License | WPILib BSD license, `WPILib-License.md` as the project creator writes it |

## Removed

Nothing.

## Added

| File | What |
|---|---|
| `vendordeps/Tempo.json` | The Tempo vendordep, as Tempo releases it |
| `src/main/java/frc/robot/subsystems/DriveSubsystem.java` | The example's drive subsystem. Added: `Tempo.configure(...)` at the end of the constructor with a mecanum config from `DriveConstants` and `AutoConstants`, `getRobotRelativeSpeeds()`, and `driveRobotRelative(ChassisSpeeds)`, which runs the per-wheel feedforward and velocity PID loops `MecanumControllerCommand` ran. Fixed: `getCurrentWheelSpeeds()` and `getCurrentWheelDistances()` pass the wheels in the front-left, front-right, rear-left, rear-right order `MecanumDriveWheelSpeeds` and `MecanumDriveWheelPositions` take (the example passed rear-left second), and `setDriveMotorControllersVolts(...)` feeds `MecanumDrive`'s motor safety timer as the `ramsetecommand` example's `tankDriveVolts` does |
| `README.md` | What the project is and how to run it |
| `UPSTREAM.md` | This file |

## Changed

| File | Change |
|---|---|
| `src/main/java/frc/robot/commands/Autos.java` | Adds `examplePath()`, the Tempo route "Example path". The template's `exampleAuto` stays |
| `src/main/java/frc/robot/Constants.java` | Adds the example's `DriveConstants`, plus the frame and bumper sizes for Tempo's footprint, and the example's `AutoConstants` speed and acceleration limits without its trajectory controller gains |
| `src/main/java/frc/robot/RobotContainer.java` | Builds the drive subsystem with the example's default drive command and half-speed right bumper binding (on the template's `CommandXboxController`), builds the path, plans it while disabled, and returns it from `getAutonomousCommand()` |
| `.wpilib/wpilib_preferences.json` | Team number 0 (the project creator writes the team number it is given) |

Every other file is as the project creator writes it, line endings included.
