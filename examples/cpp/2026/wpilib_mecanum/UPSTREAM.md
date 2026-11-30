# Upstream

| | |
|---|---|
| Template | WPILib "Command Robot" (`commandbased`), [allwpilib](https://github.com/wpilibsuite/allwpilib) `wpilibcExamples/src/main/cpp/templates/commandbased` at tag `v2026.2.1` (wpilibsuite/allwpilib commit `c89401250fbd412ba050f595551d0a451b7307a2`) |
| Project files | The WPILib VS Code project creator from `vscode-wpilib-2026.2.1.vsix` (the WPILib 2026.2.1 install), C++ "Command Robot" with desktop support on: its C++ Gradle base and shared files, `src/test/cpp/main.cpp`, the template under `src/main/`, `src/main/deploy/example.txt` and `vendordeps/WPILibNewCommands.json` |
| Drive | WPILib's `MecanumControllerCommand` example, [allwpilib](https://github.com/wpilibsuite/allwpilib) `wpilibcExamples/src/main/cpp/examples/MecanumControllerCommand` at tag `v2026.2.1` (wpilibsuite/allwpilib commit `c89401250fbd412ba050f595551d0a451b7307a2`): `subsystems/DriveSubsystem.{h,cpp}`, `Constants.cpp` and the `DriveConstants` and `AutoConstants` in `Constants.h`, and the default drive command and half-speed binding from its `RobotContainer` |
| WPILib | GradleRIO `2026.2.1` |
| License | WPILib BSD license, `WPILib-License.md` as the project creator writes it. Files keep their WPILib copyright headers |

## Removed

Nothing.

## Added

| File | What |
|---|---|
| `vendordeps/Tempo.json` | The Tempo vendordep, as Tempo releases it |
| `src/main/include/subsystems/DriveSubsystem.h`, `src/main/cpp/subsystems/DriveSubsystem.cpp` | The example's `DriveSubsystem`. Added: `tempo::wpi::configure(...)` at the end of the constructor with a mecanum config from the kinematics' wheel positions, `AutoConstants` and the frame and bumper sizes. Also `DriveRobotRelative(ChassisSpeeds)`, which runs the feedforward and wheel velocity loops `MecanumControllerCommand` ran, from the example's gains. Also `GetRobotRelativeSpeeds()`. `SetMotorControllersVolts(...)` feeds `MecanumDrive`'s motor safety timer, as the `RamseteCommand` example's `TankDriveVolts(...)` does. Fixed: `getCurrentWheelSpeeds()` and `getCurrentWheelDistances()` pass the wheels in the front-left, front-right, rear-left, rear-right order the WPILib types take (the example passed rear-left second) |
| `src/main/cpp/Constants.cpp` | The example's `kDriveKinematics`, without the theta controller constraints its trajectory command used |
| `README.md` | What the project is and how to run it |
| `UPSTREAM.md` | This file |

## Changed

| File | Change |
|---|---|
| `src/main/include/Constants.h` | Adds the example's `DriveConstants` and `AutoConstants` (without the trajectory controller gains) after the template's `OperatorConstants`, and the frame and bumper sizes Tempo needs, since the example has none |
| `src/main/include/RobotContainer.h`, `src/main/cpp/RobotContainer.cpp` | Builds the `DriveSubsystem` with the example's default drive command and right-bumper half-speed binding, on the template's `CommandXboxController`. `GetAutonomousCommand()` returns `autos::ExamplePath()` |
| `src/main/include/commands/Autos.h`, `src/main/cpp/commands/Autos.cpp` | Adds `ExamplePath()`, the Tempo route. The template's `ExampleAuto` stays |
| `.wpilib/wpilib_preferences.json` | Team number 0 (the project creator writes the team number it is given) |

Every other file is as the project creator writes it, line endings included. New and changed C++
code is formatted with allwpilib's `.clang-format` at the same tag.
