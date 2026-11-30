# Upstream

| | |
|---|---|
| Template | WPILib "Command Robot" (`commandbased`), [allwpilib](https://github.com/wpilibsuite/allwpilib) `wpilibcExamples/src/main/cpp/templates/commandbased` at tag `v2026.2.1` (wpilibsuite/allwpilib commit `c89401250fbd412ba050f595551d0a451b7307a2`) |
| Project files | The WPILib VS Code project creator from `vscode-wpilib-2026.2.1.vsix` (the WPILib 2026.2.1 install), C++ "Command Robot" with desktop support on: its C++ Gradle base and shared files, `src/test/cpp/main.cpp`, the template under `src/main/`, `src/main/deploy/example.txt` and `vendordeps/WPILibNewCommands.json` |
| Drive | WPILib's `RamseteCommand` example, [allwpilib](https://github.com/wpilibsuite/allwpilib) `wpilibcExamples/src/main/cpp/examples/RamseteCommand` at tag `v2024.3.2` (wpilibsuite/allwpilib commit `3116f790ea95d815a509278c077f2ffc0d175868`), the last release with a command-based differential drive example: `subsystems/DriveSubsystem.{h,cpp}`, `Constants.cpp` and the `DriveConstants` and `AutoConstants` in `Constants.h`, and the default drive command and half-speed binding from its `RobotContainer` |
| WPILib | GradleRIO `2026.2.1` |
| License | WPILib BSD license, `WPILib-License.md` as the project creator writes it. Files keep their WPILib copyright headers |

## Removed

Nothing.

## Added

| File | What |
|---|---|
| `vendordeps/Tempo.json` | The Tempo vendordep, as Tempo releases it |
| `src/main/include/subsystems/DriveSubsystem.h`, `src/main/cpp/subsystems/DriveSubsystem.cpp` | The example's `DriveSubsystem`. Added: `tempo::wpi::configure(...)` at the end of the constructor with a tank config (two NEOs per side, gearing, wheel radius, current limit, top speed, track width, `AutoConstants` limits, mass, frame and bumpers). Also `DriveRobotRelative(ChassisSpeeds)`, which runs the feedforward and wheel velocity loops `RamseteCommand` ran, from the example's gains, into `TankDriveVolts(...)`. Also `GetRobotRelativeSpeeds()`. Fixed: the encoders get the `kLeftEncoderReversed` and `kRightEncoderReversed` flags the constants define (the C++ example left them out, the Java one passes them) |
| `src/main/cpp/Constants.cpp` | The example's `kDriveKinematics` |
| `README.md` | What the project is and how to run it |
| `UPSTREAM.md` | This file |

## Changed

| File | Change |
|---|---|
| `src/main/include/Constants.h` | Adds the example's `DriveConstants` and `AutoConstants` (without the RAMSETE gains) after the template's `OperatorConstants`. Added to `DriveConstants`, the values Tempo plans with: two NEOs per side, a 7.31:1 gear ratio, a 60 A current limit, the top speed 12 V holds against the feedforward, 54 kg, and the frame and bumper sizes |
| `src/main/include/RobotContainer.h`, `src/main/cpp/RobotContainer.cpp` | Builds the `DriveSubsystem` with the example's arcade default command and right-bumper half-speed binding, on the template's `CommandXboxController`. `GetAutonomousCommand()` returns `autos::ExamplePath()` |
| `src/main/include/commands/Autos.h`, `src/main/cpp/commands/Autos.cpp` | Adds `ExamplePath()`, the Tempo route. The template's `ExampleAuto` stays |
| `.wpilib/wpilib_preferences.json` | Team number 0 (the project creator writes the team number it is given) |

Every other file is as the project creator writes it, line endings included. New and changed C++
code is formatted with allwpilib's `.clang-format` at the same tag.
