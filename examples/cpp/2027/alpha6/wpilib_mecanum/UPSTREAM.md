# Upstream

| | |
|---|---|
| Template | WPILib "Command v2 Robot" (`commandv2`), [allwpilib](https://github.com/wpilibsuite/allwpilib) `wpilibcExamples/src/main/cpp/templates/commandv2` at tag `v2027.0.0-alpha-6` (wpilibsuite/allwpilib commit `878da3d54cbc6b64d663bded17d87d5bed040ed9`) |
| Project files | The WPILib VS Code project creator from [vscode-wpilib](https://github.com/wpilibsuite/vscode-wpilib) at tag `v2027.0.0-alpha-6` (wpilibsuite/vscode-wpilib commit `5c38b3320ce2f0d6f78e974c1f7f621da2148224`), C++ "Command v2 Robot" with desktop support on: its C++ Gradle base and shared files, `src/test/cpp/main.cpp`, the template under `src/main/`, `src/main/deploy/example.txt`, and `vendordeps/CommandsV2.json` from allwpilib `commandsv2/CommandsV2.json` at `v2027.0.0-alpha-6` |
| Drive | WPILib's `MecanumBot` example, [allwpilib](https://github.com/wpilibsuite/allwpilib) `wpilibcExamples/src/main/cpp/examples/MecanumBot` at tag `v2027.0.0-alpha-6` (wpilibsuite/allwpilib commit `878da3d54cbc6b64d663bded17d87d5bed040ed9`): `Drivetrain.{hpp,cpp}`, and the joystick drive from its `Robot.cpp`. WPILib 2027 has no command-based mecanum example with odometry, so the drive class of this timed-robot example becomes a subsystem |
| WPILib | GradleRIO `2027.0.0-alpha-6` |
| License | WPILib BSD license, `WPILib-License.md` as the project creator writes it. Files keep their WPILib copyright headers |

## Removed

Nothing.

## Added

| File | What |
|---|---|
| `vendordeps/Tempo-wpilib2027-alpha6.json` | The Tempo vendordep, as Tempo releases it |
| `src/main/include/subsystems/Drivetrain.hpp`, `src/main/cpp/subsystems/Drivetrain.cpp` | The example's `Drivetrain`, now a `wpi::cmd::SubsystemBase` whose `Periodic()` updates the odometry. Added: `kMaxAcceleration` and the frame and bumper sizes for Tempo, and `tempo::wpi::configure(...)` at the end of the constructor with a mecanum config from the wheel locations and limits, whose velocity drive goes through the example's kinematics and `SetVelocities(...)`. Fixed: the encoders get a distance per pulse, a 0.0508 m wheel radius over 4096 counts as in WPILib's `DifferentialDrivePoseEstimator` example, since the example's odometry and wheel velocity loops read meters and it set none |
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
