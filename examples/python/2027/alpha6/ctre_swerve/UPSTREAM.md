# Upstream

| | |
|---|---|
| Source | [CrossTheRoadElec/Phoenix6-Examples](https://github.com/CrossTheRoadElec/Phoenix6-Examples), `python/SwerveWithPathPlanner` |
| Branch | `2027_alpha5` |
| Commit | `63c5465f8d91334d948b840725b0815c3f3ac2fb` (2026-11-25, "Update examples to Phoenix 6 26.50.0-alpha-1 and WPILib 2027_alpha5") |
| Generator | 2026 Tuner X Swerve Project Generator |
| RobotPy | `2027.0.0a6.post1`, `phoenix6~=26.50a1` |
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
| `pyproject.toml` | `requires` drops `robotpy-pathplannerlib` and adds a pinned `robotpy-tempo`. `phoenix6~=26.50a1` becomes `phoenix6==26.50.0a1`: the upstream range lets pip install `26.70.0a2`, the alpha-7 build, which fails to import on RobotPy `2027.0.0a6.post1` |
| `subsystems/command_swerve_drivetrain.py` | `_configure_tempo()` replaces `_configure_auto_builder()`: it builds a `TempoConfig` from `TunerConstants`, the module positions and the template's PathPlanner settings, and calls `Tempo.configure(...)` with the same pose, pose reset and speeds suppliers. The robot-relative ChassisVelocities go to the template's apply request without `velocity.discretize(...)` and wheel force feedforwards, and Tempo's default follower gains replace PathPlanner's PID constants. Without the alliance check, Tempo reads the alliance from the Driver Station as the template's check did. The PathPlanner imports become Tempo's, with `DCMotor` added. `TunerConstants` is imported |
| `robotcontainer.py` | Builds the "Drive forward" and "Example path" autos. The chooser is `SendableChooser()` filled by `TempoAutos.populate(...)` in place of `AutoBuilder.buildAutoChooser("Tests")`. `Tempo.warmup()` starts Tempo's warmup. |

Everything else is as upstream shipped it.
