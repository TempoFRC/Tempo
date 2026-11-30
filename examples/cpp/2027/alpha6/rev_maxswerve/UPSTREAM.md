# Upstream

| | |
|---|---|
| Source | [REVrobotics/MAXSwerve-Cpp-Template](https://github.com/REVrobotics/MAXSwerve-Cpp-Template) |
| Ref | REVrobotics/MAXSwerve-Cpp-Template at `43298b6f51c86496a5186e9239b844427b67f05d`, the tip of branch `2027` (2026-06-10, "Update for 2027"): GradleRIO `2027.0.0-alpha-6`, REVLib `2027.0.0-alpha-3` |
| License | REV's BSD 3-clause license (`LICENSE.txt`) and the WPILib BSD license (`WPILib-License.md`), both unchanged |

## Removed

- `README.md`: REV's README, replaced by this project's. REV's is at the source link.
- `src/main/cpp/Constants.cpp`: it still defines `kThetaControllerConstraints` with the 2026 `frc::` and `units::` names, which fails to compile on 2027. `Constants.h` already defines the constant.

## Added

- `README.md`: this project's README.
- `UPSTREAM.md`: this file.
- `vendordeps/Tempo-wpilib2027-alpha6.json`: the Tempo vendordep for WPILib `2027.0.0-alpha-6`.

## Changed

- `build.gradle`: `includeDesktopSupport = true` so `simulateNative` runs.
- `gradlew`: marked executable. REV's repository stores it without the bit.
- `src/test/cpp/main.cpp`: includes `<wpi/hal/HAL.h>`, the 2027 path of `<hal/HAL.h>`, so the test build compiles.
- `src/main/cpp/RobotContainer.cpp`: `GetAutonomousCommand()` returns the Tempo route "Example path" where REV's returns a command that stops the drive, and includes the Tempo and geometry headers.
- `src/main/cpp/subsystems/DriveSubsystem.cpp`: the constructor calls `tempo::wpi::configure(...)` with a config built from `ModuleConstants`, `kDriveKinematics` and `AutoConstants`. Adds `GetRobotRelativeVelocities()`, the measured velocities `tempo::wpi::configure(...)` takes. `Periodic()` passes the module positions to the odometry in kinematics order (front left, front right, rear left, rear right), where REV's passes front left, rear left, front right, rear right. Tempo follows the path from the odometry pose, and the scrambled order gives a wrong pose whenever the modules don't all move alike.
- `src/main/include/subsystems/DriveSubsystem.h`: declares `GetRobotRelativeVelocities()`.
