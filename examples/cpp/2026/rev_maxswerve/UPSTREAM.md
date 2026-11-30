# Upstream

| | |
|---|---|
| Source | [REVrobotics/MAXSwerve-Cpp-Template](https://github.com/REVrobotics/MAXSwerve-Cpp-Template) |
| Ref | REVrobotics/MAXSwerve-Cpp-Template at `cfa777ee9df438ca3b3ae757acbf824e6aecc9d9`, the tip of `main` |
| License | REV's BSD 3-clause license (`LICENSE.txt`) and the WPILib BSD license (`WPILib-License.md`), both unchanged |

## Removed

- `README.md`: REV's README, replaced by this project's. REV's is at the source link.

## Added

- `README.md`: this project's README.
- `UPSTREAM.md`: this file.
- `vendordeps/Tempo.json`: the Tempo vendordep for WPILib 2026.

## Changed

- `build.gradle`: GradleRIO `2026.1.1` -> `2026.2.1`, the oldest WPILib Tempo runs on, and `includeDesktopSupport = true` so `simulateNative` runs.
- `gradlew`: marked executable. REV's repository stores it without the bit.
- `src/main/cpp/RobotContainer.cpp`: `GetAutonomousCommand()` returns the Tempo route "Example path" in place of the WPILib trajectory and `SwerveControllerCommand`, and the includes only that auto used are gone.
- `src/main/include/RobotContainer.h`: holds the auto's `CommandPtr` in `m_autonomousCommand`.
- `src/main/cpp/subsystems/DriveSubsystem.cpp`: the constructor calls `tempo::wpi::configure(...)` with a config built from `ModuleConstants`, `kDriveKinematics` and `AutoConstants`. Adds `GetRobotRelativeSpeeds()`, the measured speeds `tempo::wpi::configure(...)` takes. `Periodic()` passes the module positions to the odometry in kinematics order (front left, front right, rear left, rear right), where REV's passes front left, rear left, front right, rear right. Tempo follows the path from the odometry pose, and the scrambled order gives a wrong pose whenever the modules don't all move alike.
- `src/main/include/subsystems/DriveSubsystem.h`: declares `GetRobotRelativeSpeeds()`.
