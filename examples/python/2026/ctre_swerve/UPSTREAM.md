# Upstream

| | |
|---|---|
| Source | [CrossTheRoadElec/Phoenix6-Examples](https://github.com/CrossTheRoadElec/Phoenix6-Examples), `python/SwerveWithPathPlanner` |
| Branch | `main` |
| Commit | `c910949e7456b67963e72e51a5435eb46fb8eac0` (2026-11-25, "Update to Phoenix 6 26.3.1") |
| Base choice | `main` is one commit ahead of `b5d4978b3ee5`, the base of the earlier 2026 ports. That commit changes only the Phoenix 6 vendordep (26.3.0 to 26.3.1) in the Java and C++ projects |
| Generator | 2026 Tuner X Swerve Project Generator |
| RobotPy | `2026.2.2`, `phoenix6~=26.3` |
| License | WPILib BSD license. The Python files carry its header and the folder ships no license file, as upstream has it |

## Removed

| File | Why |
|---|---|
| `deploy/pathplanner/settings.json` | PathPlanner's robot settings. Its mass, robot size and wheel COF moved into the Tempo config |
| `deploy/pathplanner/navgrid.json` | PathPlanner's pathfinding grid |
| `deploy/pathplanner/Tests.path` | PathPlanner path |
| `deploy/pathplanner/paths/SimplePath.path` | PathPlanner path |
| `deploy/pathplanner/autos/Tests.auto` | PathPlanner auto |

## Added

| File | What |
|---|---|
| `README.md` | What this project is and how to run it |
| `WPILib-License.md` | The WPILib BSD license that the source headers name, copied from the Java project. CTRE's Python project ships none |
| `UPSTREAM.md` | This file |

## Changed

| File | Change |
|---|---|
| `pyproject.toml` | `requires` drops `robotpy-pathplannerlib` and adds a pinned `robotpy-tempo` |
| `subsystems/command_swerve_drivetrain.py` | `_configure_tempo()` replaces `_configure_auto_builder()`: it builds a `TempoConfig` from `TunerConstants`, the module positions and the template's PathPlanner settings, and calls `Tempo.configure(...)` with the same pose, pose reset and speeds suppliers. The robot-relative ChassisSpeeds go to the template's apply request without `ChassisSpeeds.discretize(...)` and wheel force feedforwards, and Tempo's default follower gains replace PathPlanner's PID constants. Without the alliance check, Tempo reads the alliance from the Driver Station as the template's check did. The PathPlanner imports become Tempo's, and `ChassisSpeeds` becomes `DCMotor`. `TunerConstants` is imported |
| `robotcontainer.py` | Builds the "Drive forward" and "Example path" autos. The chooser is `SendableChooser()` filled by `TempoAutos.populate(...)` in place of `AutoBuilder.buildAutoChooser("Tests")`. `Tempo.warmup()` starts Tempo's warmup. |

Everything else is as upstream shipped it.
