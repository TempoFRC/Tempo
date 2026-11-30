# Upstream

| | |
|---|---|
| Source | [CrossTheRoadElec/Phoenix6-Examples](https://github.com/CrossTheRoadElec/Phoenix6-Examples), `java/SwerveWithPathPlanner` |
| Branch | `2027_alpha5` |
| Commit | `63c5465f8d91334d948b840725b0815c3f3ac2fb` (2026-11-25, "Update examples to Phoenix 6 26.50.0-alpha-1 and WPILib 2027_alpha5") |
| Generator | 2026 Tuner X Swerve Project Generator |
| WPILib | GradleRIO `2027.0.0-alpha-6` |
| Phoenix 6 | `26.50.0-alpha-1` (`vendordeps/Phoenix6-26.50.0-alpha-1.json`) |
| License | WPILib BSD license in `WPILib-License.md`, as it came |

## Removed

| File | Why |
|---|---|
| `vendordeps/PathplannerLibSystemCoreAlpha.json` | Tempo replaces PathPlanner |
| `src/main/deploy/pathplanner/settings.json` | PathPlanner's robot settings. Its mass, robot size and wheel COF moved into the Tempo config |
| `src/main/deploy/pathplanner/navgrid.json` | PathPlanner's pathfinding grid |
| `src/main/deploy/pathplanner/Tests.path` | PathPlanner path |
| `src/main/deploy/pathplanner/paths/SimplePath.path` | PathPlanner path |
| `src/main/deploy/pathplanner/autos/Tests.auto` | PathPlanner auto |

## Added

| File | What |
|---|---|
| `vendordeps/Tempo-wpilib2027-alpha6.json` | The Tempo vendordep for WPILib 2027 alpha-6 |
| `README.md` | What this project is and how to run it |
| `UPSTREAM.md` | This file |

## Changed

| File | Change |
|---|---|
| `src/main/java/first/robot/subsystems/CommandSwerveDrivetrain.java` | `configureTempo()` replaces `configureAutoBuilder()`: it builds a `TempoConfig` from `TunerConstants`, the module positions and the template's PathPlanner settings, and calls `Tempo.configure(...)` with the same pose, pose reset and speeds suppliers. The robot-relative ChassisVelocities go to the template's apply request without `velocity.discretize(...)` and wheel force feedforwards, and Tempo's default follower gains replace PathPlanner's PID constants. Without the alliance check, Tempo reads the alliance from the Driver Station as the template's check did. The PathPlanner imports go, and so does the `DriverStationErrors` import the error report used. `DCMotor`, `TunerConstants` and the Tempo imports are added |
| `src/main/java/first/robot/RobotContainer.java` | Builds the "Drive forward" and "Example path" autos. The chooser is `new SendableChooser<>()` filled by `TempoAutos.populate(...)` in place of `AutoBuilder.buildAutoChooser("Tests")`. `Tempo.warmup()` replaces PathPlanner's warmup command. |

Everything else is as upstream shipped it.
