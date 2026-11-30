# Upstream

| | |
|---|---|
| Source | [REVrobotics/MAXSwerve-Java-Template](https://github.com/REVrobotics/MAXSwerve-Java-Template) |
| Ref | REVrobotics/MAXSwerve-Java-Template at `b6145898c3103c22dc060c8133f6672a8afa1844`, the tip of `main` on 2026-01-10 (template v2026.0). The repository has no 2026 tag |
| License | REV's BSD 3-clause license (`LICENSE.txt`) and the WPILib BSD license (`WPILib-License.md`), both unchanged |

## Removed

- `README.md`: REV's README, replaced by this project's. REV's is at the source link.

## Added

- `README.md`: this project's README.
- `UPSTREAM.md`: this file.
- `vendordeps/Tempo.json`: the Tempo vendordep for WPILib 2026.

## Changed

- `build.gradle`: GradleRIO `2026.1.1` -> `2026.2.1`, the oldest WPILib Tempo runs on, and `includeDesktopSupport = true` so `simulateJava` runs.
- `gradlew`: marked executable. REV's repository stores it without the bit.
- `src/main/java/frc/robot/RobotContainer.java`: `getAutonomousCommand()` returns the Tempo route "Example path" in place of the WPILib trajectory and `SwerveControllerCommand`, and the imports only that auto used are gone.
- `src/main/java/frc/robot/subsystems/DriveSubsystem.java`: the constructor builds a `TempoConfig` from `ModuleConstants`, `DriveConstants` and `AutoConstants` and calls `Tempo.configure(...)`. Adds `getRobotRelativeSpeeds()`, the measured speeds `Tempo.configure(...)` takes.
