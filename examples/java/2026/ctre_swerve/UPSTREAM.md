# Upstream

| | |
|---|---|
| Source | [CrossTheRoadElec/Phoenix6-Examples](https://github.com/CrossTheRoadElec/Phoenix6-Examples), `java/SwerveWithPathPlanner` |
| Branch | `main` |
| Commit | `c910949e7456b67963e72e51a5435eb46fb8eac0` (2026-11-25, "Update to Phoenix 6 26.3.1") |
| Base choice | `main` is one commit ahead of `b5d4978b3ee5`, the base of the earlier 2026 ports. That commit changes only the Phoenix 6 vendordep (26.3.0 to 26.3.1) in the Java and C++ projects |
| Generator | 2026 Tuner X Swerve Project Generator |
| WPILib | GradleRIO `2026.2.1` |
| Phoenix 6 | `26.3.1` (`vendordeps/Phoenix6-frc2026-latest.json`) |
| License | WPILib BSD license in `WPILib-License.md`, as it came |

## Removed

| File | Why |
|---|---|
| `vendordeps/PathplannerLib.json` | Tempo replaces PathPlanner |
| `src/main/deploy/pathplanner/settings.json` | PathPlanner's robot settings. Its mass, robot size and wheel COF moved into the Tempo config |
| `src/main/deploy/pathplanner/navgrid.json` | PathPlanner's pathfinding grid |
| `src/main/deploy/pathplanner/Tests.path` | PathPlanner path |
| `src/main/deploy/pathplanner/paths/SimplePath.path` | PathPlanner path |
| `src/main/deploy/pathplanner/autos/Tests.auto` | PathPlanner auto |

## Added

| File | What |
|---|---|
| `vendordeps/Tempo.json` | The Tempo vendordep for WPILib 2026 |
| `README.md` | What this project is and how to run it |
| `UPSTREAM.md` | This file |

## Changed

| File | Change |
|---|---|
| `src/main/java/frc/robot/subsystems/CommandSwerveDrivetrain.java` | `configureTempo()` replaces `configureAutoBuilder()`: it builds a `TempoConfig` from `TunerConstants`, the module positions and the template's PathPlanner settings, and calls `Tempo.configure(...)` with the same pose, pose reset and speeds suppliers. The robot-relative ChassisSpeeds go to the template's apply request without `ChassisSpeeds.discretize(...)` and wheel force feedforwards, and Tempo's default follower gains replace PathPlanner's PID constants. Without the alliance check, Tempo reads the alliance from the Driver Station as the template's check did. The PathPlanner imports go, and so does the `ChassisSpeeds` import. `DCMotor`, `TunerConstants` and the Tempo imports are added |
| `src/main/java/frc/robot/RobotContainer.java` | Builds the "Drive forward" and "Example path" autos. The chooser is `new SendableChooser<>()` filled by `TempoAutos.populate(...)` in place of `AutoBuilder.buildAutoChooser("Tests")`. `Tempo.warmup()` replaces PathPlanner's warmup command. |

Everything else is as upstream shipped it.
