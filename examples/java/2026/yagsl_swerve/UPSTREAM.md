# Upstream

| | |
|---|---|
| Source | [Yet-Another-Software-Suite/YAGSL](https://github.com/Yet-Another-Software-Suite/YAGSL), `examples/drivebase_with_PathPlanner` |
| Ref | tag `2026.4.1`, Yet-Another-Software-Suite/YAGSL commit `a72328d841844c30430e065cf92263d738763f42` (2026-03-25) |
| License | The example folder's `LICENSE.txt` is the Apache License 2.0 ("Copyright 2023 BroncBotz3481"). The Java files carry the WPILib BSD header, which names the license file at the project root: `WPILib-License.md`, copied from the YAGSL repository root at the same commit. The YAGSL library itself (repository root `LICENSE`) is LGPL 2.1 and is used here only as a vendordep. |

## Removed

| File | Why |
|---|---|
| `vendordeps/PathplannerLib-2026.1.2.json` | Tempo replaces PathPlanner |
| `src/main/deploy/pathplanner/` (`settings.json`, `navgrid.json`, `SamplePath.path`, `paths/New Path.path`, `autos/New Auto.auto`, `generatedJSON/*.wpilib.json`) | PathPlanner's robot settings, paths and auto |
| `.pathplanner/settings.json` | PathPlanner GUI settings |

## Added

| File | What |
|---|---|
| `vendordeps/Tempo.json` | The Tempo vendordep for WPILib 2026 |
| `vendordeps/yagsl-2026.4.1.json` | The YAGSL vendordep: `vendordep/yagsl.json` from the same commit with `${version}` filled in as `2026.4.1` |
| `WPILib-License.md` | The WPILib BSD license the source headers name, from the YAGSL repository root at the same commit |
| `README.md` | Replaces upstream's README, which described installing YAGSL and its JSON files |
| `UPSTREAM.md` | This file |

## Changed

| File | Change |
|---|---|
| `build.gradle` | GradleRIO `2026.1.1` -> `2026.2.1`, the oldest WPILib 2026 release Tempo runs on. The `srcDir '../../yagsl/java/'` source set is removed, since YAGSL comes from its vendordep outside the YAGSL repository |
| `.wpilib/wpilib_preferences.json` | `projectYear` `2026beta` -> `2026` |
| `gradlew` | Marked executable (upstream stores it without the executable bit) |
| `src/main/java/frc/robot/subsystems/swervedrive/SwerveSubsystem.java` | `setupPathPlanner()` becomes `setupTempo()`, called from the same place. `driveToPose(...)` returns a Tempo command. `getAutonomousCommand(String)` and the two `driveWithSetpointGenerator...` methods (PathPlannerLib's setpoint generator) are removed, with their imports |
| `src/main/java/frc/robot/RobotContainer.java` | Builds the "Example Path" auto and fills the "Auto Chooser" with `TempoAutos.populate(...)` in place of `AutoBuilder.buildAutoChooser()`. The PathPlanner `NamedCommands` registration and the two unused setpoint-generator commands in `configureBindings()` are removed |
| `src/main/java/frc/robot/Constants.java` | `DrivebaseConstants` gains `ROBOT_WIDTH` and `ROBOT_LENGTH`, the 0.9 m robot size from the removed PathPlanner settings |
| `src/main/java/frc/robot/Robot.java` | Raises the robot loop to real-time priority at the end of `robotInit()` |

Everything else is unchanged.
