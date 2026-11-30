# Upstream

| | |
|---|---|
| Template | WPILib "Command Robot" (`commandbased`), [allwpilib](https://github.com/wpilibsuite/allwpilib) `wpilibjExamples/src/main/java/edu/wpi/first/wpilibj/templates/commandbased` at tag `v2026.2.1` (wpilibsuite/allwpilib commit `c89401250fbd412ba050f595551d0a451b7307a2`) |
| Project files | The WPILib VS Code project creator from `vscode-wpilib-2026.2.1.vsix`: its Java Gradle base and shared files, the template in package `frc.robot`, `src/main/deploy/example.txt` and `vendordeps/WPILibNewCommands.json` |
| Drive | WPILib's `ramsetecommand` example, `wpilibjExamples/src/main/java/edu/wpi/first/wpilibj/examples/ramsetecommand` at tag `v2024.3.2` (wpilibsuite/allwpilib commit `3116f790ea95d815a509278c077f2ffc0d175868`): `subsystems/DriveSubsystem.java` and the `DriveConstants` and `AutoConstants` in `Constants.java` (`ramsetecommand` was removed after 2024, and it is the last command-based differential drive example with odometry) |
| WPILib | GradleRIO `2026.2.1` |
| License | WPILib BSD license, `WPILib-License.md` as the project creator writes it |

## Removed

Nothing.

## Added

| File | What |
|---|---|
| `vendordeps/Tempo.json` | The Tempo vendordep, as Tempo releases it |
| `src/main/java/frc/robot/subsystems/DriveSubsystem.java` | The example's drive subsystem. Added: `Tempo.configure(...)` at the end of the constructor with a tank config from `DriveConstants` and `AutoConstants`, `getRobotRelativeSpeeds()`, and `driveRobotRelative(ChassisSpeeds)`, which runs the feedforward and wheel velocity PID loops `RamseteCommand` ran, through `tankDriveVolts(...)` |
| `README.md` | What the project is and how to run it |
| `UPSTREAM.md` | This file |

## Changed

| File | Change |
|---|---|
| `src/main/java/frc/robot/commands/Autos.java` | Adds `examplePath()`, the Tempo route "Example path". The template's `exampleAuto` stays |
| `src/main/java/frc/robot/Constants.java` | Adds the example's `DriveConstants` and `AutoConstants` speed and acceleration limits (without the RAMSETE gains), plus the drive hardware Tempo needs and the example does not state: two NEOs per side through 7.31:1, 40 A per motor, 50 kg, and the frame and bumper sizes |
| `src/main/java/frc/robot/RobotContainer.java` | Builds the drive subsystem with the example's split-stick arcade default command and half-speed right bumper binding (on the template's `CommandXboxController`), builds the path, plans it while disabled, and returns it from `getAutonomousCommand()` |
| `.wpilib/wpilib_preferences.json` | Team number 0 (the project creator writes the team number it is given) |

Every other file is as the project creator writes it, line endings included.
