# Upstream

| | |
|---|---|
| Source | [Mechanical-Advantage/AdvantageKit](https://github.com/Mechanical-Advantage/AdvantageKit) release `v26.0.2`, asset `AdvantageKit_DiffDriveTemplate.zip` (built from `template_projects/sources/diff_drive`) |
| Tag commit | `00b1b623cdb9cf291c3554263240f4a4ce61ecc7` (2026-03-19) |
| Zip SHA-256 | `5506d4a68218b1e2a3fc829f044be38b85421861d7875746bf9a8563944c1d3f` |
| WPILib | GradleRIO `2026.2.1` |
| License | AdvantageKit BSD license in `AdvantageKit-License.md` and WPILib BSD license in `WPILib-License.md`, both as they came. Files keep their copyright headers |

## Removed

| File | Why |
|---|---|
| `vendordeps/PathplannerLib.json` | Tempo replaces PathPlanner |
| `src/main/deploy/pathplanner/settings.json` | PathPlanner's robot settings. Its 0.9 m robot size became the Tempo footprint in `DriveConstants.java` |
| `src/main/deploy/pathplanner/navgrid.json` | PathPlanner's pathfinding grid |
| `src/main/deploy/pathplanner/paths/Example Path.path` | PathPlanner path |
| `src/main/deploy/pathplanner/autos/Example Auto.auto` | PathPlanner auto |
| `src/main/java/frc/robot/util/LocalADStarAK.java` | PathPlanner's pathfinder for AdvantageKit |

## Added

| File | What |
|---|---|
| `vendordeps/Tempo.json` | The Tempo vendordep for WPILib 2026 |
| `README.md` | What this project is and how to run it |
| `UPSTREAM.md` | This file |

## Changed

| File | Change |
|---|---|
| `src/main/java/frc/robot/subsystems/drive/DriveConstants.java` | The PathPlanner configuration becomes a `TempoConfig` with `TankConfigs` (mass, wheel COF, robot size, two CIMs per side, the gearing, wheel radius, current limit, track width and `maxSpeedMetersPerSec`) |
| `src/main/java/frc/robot/subsystems/drive/Drive.java` | `Tempo.configure(...)` and `TempoLogging` replace `AutoBuilder.configure(...)` with its LTV controller, the pathfinder and PathPlanner's logging callbacks |
| `src/main/java/frc/robot/Robot.java` | The two commented-out `Threads.setCurrentThreadPriority(...)` lines in `robotPeriodic()` are turned on, with the `Threads` import |
| `src/main/java/frc/robot/RobotContainer.java` | Builds the "Drive Forward" and "Example Path" autos. The chooser starts empty in place of `AutoBuilder.buildAutoChooser()` and `TempoAutos.populate(...)` adds the autos ahead of the SysId routines |

Everything else is as the template shipped it. The template's build runs
Spotless before every compile, and the first build reformats some shipped files
(the vendordep JSON files including `Tempo.json` and `.vscode/settings.json`).
They are kept here as shipped.
