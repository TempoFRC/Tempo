# Upstream

| | |
|---|---|
| Template | WPILib "Command v2 Robot" (`commandv2`), [allwpilib](https://github.com/wpilibsuite/allwpilib) `wpilibcExamples/src/main/cpp/templates/commandv2` at tag `v2027.0.0-alpha-8` (wpilibsuite/allwpilib commit `4817543253e343afcf2b630537e995d74d21db62`) |
| Project files | The WPILib VS Code project creator from `vscode-wpilib-2027.0.0-alpha-8.vsix` (the WPILib 2027 alpha-8 install), C++ "Command v2 Robot" with desktop support on: its C++ Gradle base and shared files, `src/test/cpp/main.cpp`, the template under `src/main/`, `src/main/deploy/example.txt`, and `vendordeps/CommandsV2.json` |
| Drive | WPILib's `MecanumBot` example, [allwpilib](https://github.com/wpilibsuite/allwpilib) `wpilibcExamples/src/main/cpp/examples/MecanumBot` at tag `v2027.0.0-alpha-8` (wpilibsuite/allwpilib commit `4817543253e343afcf2b630537e995d74d21db62`): `Drivetrain.{hpp,cpp}`, and the joystick drive from its `Robot.cpp`. WPILib 2027 has no command-based mecanum example with odometry, so the drive class of this timed-robot example becomes a subsystem |
| WPILib | GradleRIO `2027.1-1.0-beta` |
| License | WPILib BSD license, `WPILib-License.md` as the project creator writes it. Files keep their WPILib copyright headers |

## Removed

Nothing.

## Added

| File | What |
|---|---|
| `vendordeps/Tempo-wpilib2027-beta1.json` | The Tempo vendordep, as Tempo releases it |
| `src/main/include/subsystems/Drivetrain.hpp`, `src/main/cpp/subsystems/Drivetrain.cpp` | The example's `Drivetrain`, now a `wpi::cmd::SubsystemBase` whose `Periodic()` updates the odometry. Added: `MAX_ACCELERATION` and the frame and bumper sizes for Tempo, and `tempo::wpi::configure(...)` at the end of the constructor with a mecanum config from the wheel locations and limits, whose velocity drive goes through the example's kinematics and `SetVelocities(...)`. Fixed: the encoders get a distance per pulse, a 0.0508 m wheel radius over 4096 counts as in WPILib's `DifferentialDrivePoseEstimator` example, since the example's odometry and wheel velocity loops read meters and it set none |
| `README.md` | What the project is and how to run it |
| `UPSTREAM.md` | This file |

## Changed

| File | Change |
|---|---|
| `src/main/include/RobotContainer.hpp`, `src/main/cpp/RobotContainer.cpp` | Builds the drivetrain with the example's slew-limited gamepad drive (`DriveWithJoystick`) as its default command, field-relative as the example drives in teleop. `GetAutonomousCommand()` returns `autos::ExamplePath()` |
| `src/main/include/commands/Autos.hpp`, `src/main/cpp/commands/Autos.cpp` | Adds `ExamplePath()`, the Tempo route. The template's `ExampleAuto` stays |
| `.wpilib/wpilib_preferences.json` | Team number 0 (the project creator writes the team number it is given) |

Every other file is as the project creator writes it, line endings included. New and changed C++
code is formatted with allwpilib's `.clang-format` at the same tag.

## Moved to WPILib 2027.1-1.0-beta

The project is the alpha-8 example with the names WPILib 2027.1-1.0-beta uses. That
release's own `commandv2` template has no `RobotContainer`; this project keeps it.

| File | Change |
|---|---|
| `build.gradle` | GradleRIO `2027.1-1.0-beta`. The deploy target class is `Systemcore` |
| `settings.gradle` | The WPILib install folder is `2027`, under `wpilib` on macOS |
| `.wpilib/wpilib_preferences.json` | `projectVersion` `2027.1-1` in place of `projectYear` |
| `vendordeps/CommandsV2.json` | The copy at allwpilib tag `v2027.1-1.0-beta` (wpilibsuite/allwpilib commit `3a04a9104501d41c2ea4faf74c307eb6f95d2d0f`) |
| `src/main/include/Robot.hpp`, `src/main/cpp/Robot.cpp` | The `...Init` and `...Exit` methods are `...Start` and `...End` |
| `src/main/include/subsystems/Drivetrain.hpp` | `Encoder` is `QuadratureEncoder` |

The Gradle and preferences changes are those of the
[vscode-wpilib](https://github.com/wpilibsuite/vscode-wpilib) project creator at tag
`v2027.1.1-beta-1`.
