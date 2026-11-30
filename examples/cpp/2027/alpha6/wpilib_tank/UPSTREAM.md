# Upstream

| | |
|---|---|
| Template | WPILib "Command v2 Robot" (`commandv2`), [allwpilib](https://github.com/wpilibsuite/allwpilib) `wpilibcExamples/src/main/cpp/templates/commandv2` at tag `v2027.0.0-alpha-6` (wpilibsuite/allwpilib commit `878da3d54cbc6b64d663bded17d87d5bed040ed9`) |
| Project files | The WPILib VS Code project creator from [vscode-wpilib](https://github.com/wpilibsuite/vscode-wpilib) at tag `v2027.0.0-alpha-6` (wpilibsuite/vscode-wpilib commit `5c38b3320ce2f0d6f78e974c1f7f621da2148224`), C++ "Command v2 Robot" with desktop support on: its C++ Gradle base and shared files, `src/test/cpp/main.cpp`, the template under `src/main/`, `src/main/deploy/example.txt`, and `vendordeps/CommandsV2.json` from allwpilib `commandsv2/CommandsV2.json` at `v2027.0.0-alpha-6` |
| Drive | WPILib's `DifferentialDrivePoseEstimator` example, [allwpilib](https://github.com/wpilibsuite/allwpilib) `wpilibcExamples/src/main/cpp/examples/DifferentialDrivePoseEstimator` at tag `v2027.0.0-alpha-6` (wpilibsuite/allwpilib commit `878da3d54cbc6b64d663bded17d87d5bed040ed9`): `Drivetrain.{hpp,cpp}`, and the joystick drive from its `Robot.cpp`. WPILib 2027 has no command-based differential drive example with odometry, so the drive class of this timed-robot example becomes a subsystem. Its unused `ExampleGlobalMeasurementSensor.hpp` is not copied |
| WPILib | GradleRIO `2027.0.0-alpha-6` |
| License | WPILib BSD license, `WPILib-License.md` as the project creator writes it. Files keep their WPILib copyright headers |

## Removed

Nothing.

## Added

| File | What |
|---|---|
| `vendordeps/Tempo-wpilib2027-alpha6.json` | The Tempo vendordep, as Tempo releases it |
| `src/main/include/subsystems/Drivetrain.hpp`, `src/main/cpp/subsystems/Drivetrain.cpp` | The example's `Drivetrain`, now a `wpi::cmd::SubsystemBase` whose `Periodic()` and `SimulationPeriodic()` the scheduler runs. Added: the values Tempo plans with (`kTopSpeed`, `kCurrentLimit`, `kMass`, frame and bumper sizes), and `tempo::wpi::configure(...)` at the end of the constructor with a tank config from two CIMs per side through 8:1 as the simulation models, the wheel radius, track width and velocity limits, whose velocity drive is the example's `Drive(...)`. Also `ResetPose(Pose2d)`, which in simulation also moves the `DifferentialDrivetrainSim` and its simulated sensors to the new pose, so the simulated camera measurement agrees with the reset estimate. Fixed: the simulated IMU is set to the simulated heading, where the example set it to the negated heading in degrees, which turned the odometry the other way from the simulated robot. The camera target is AprilTag 1 where the example asked for tag 0, which the field layout doesn't have, so the example threw at startup (alpha-7 makes the same change) |
| `README.md` | What the project is and how to run it |
| `UPSTREAM.md` | This file |

## Changed

| File | Change |
|---|---|
| `src/main/include/RobotContainer.hpp`, `src/main/cpp/RobotContainer.cpp` | Builds the drivetrain with the example's slew-limited gamepad drive (`DriveWithJoystick`) as its default command. `GetAutonomousCommand()` returns `autos::ExamplePath()` |
| `src/main/include/commands/Autos.hpp`, `src/main/cpp/commands/Autos.cpp` | Adds `ExamplePath()`, the Tempo route. The template's `ExampleAuto` stays |
| `.wpilib/wpilib_preferences.json` | Team number 0 (the project creator writes the team number it is given) |

Every other file is as the project creator writes it, line endings included. New and changed C++
code is formatted with allwpilib's `.clang-format` at the same tag.
