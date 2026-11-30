# Upstream

| | |
|---|---|
| Source | [Yet-Another-Software-Suite/YAGSL](https://github.com/Yet-Another-Software-Suite/YAGSL), `examples/commands2` |
| Ref | tag `v2026.11.24`, Yet-Another-Software-Suite/YAGSL commit `189ba1e5b22d52716fb8bcde053eb5dd1b01562b` (2026-11-24) |
| WPILib | GradleRIO `2027.0.0-alpha-7`, as upstream |
| YAGSL, YAMS | `2026.11.24` vendordeps (`wpilibYear` `2027_alpha7`), in place of upstream's in-repository source sets |

## License

The example folder has no license file of its own besides `WPILib-License.md`.

- `Robot.java`, `RobotContainer.java`, `Constants.java` and `Main.java`
  carry the WPILib BSD header, which names `WPILib-License.md` at the
  project root.
- `subsystems/swervedrive/SwerveDriveSubsystem.java`,
  `src/test/java/frc/robot/RobotContainerTest.java` and the files under
  `disabled-vision/` carry no license header. With no header and no license
  file in the folder, they fall under the YAGSL repository's root `LICENSE`,
  the GNU LGPL 2.1. That license is copied here as `YAGSL-License.txt`, and
  `SwerveDriveSubsystem.java` as changed here stays under it. LGPL 2.1
  section 2(a) asks a changed file to carry a notice of the change and its
  date. The file carries that notice at its top, and the change is also listed
  under "Changed" below.
- The YAGSL and YAMS libraries are LGPL 2.1 and are used as vendordeps.

## Removed

| File | Why |
|---|---|
| `vendordeps/PathplannerLibSystemCoreAlpha.json` | Tempo replaces PathPlanner |
| `src/main/deploy/pathplanner/` (`settings.json`, `navgrid.json`, `SamplePath.path`, `paths/New Path.path`, `autos/New Auto.auto`, `generatedJSON/*.wpilib.json`) | PathPlanner's robot settings, paths and auto |
| `src/main/java/com/pathplanner/lib/config/RobotConfig.java` | Upstream's copy of PathPlanner's `RobotConfig`, a workaround for PathPlanner on WPILib 2027 alpha-7 |

## Added

| File | What |
|---|---|
| `vendordeps/Tempo-wpilib2027-alpha7.json` | The Tempo vendordep for WPILib `2027.0.0-alpha-7` |
| `vendordeps/yagsl_commands2.json` | YAGSL (Commands v2) `2026.11.24`, `https://cdn.yassrobotics.com/yagsl_commands2-2026.11.24.json`, saved under its `fileName` |
| `vendordeps/yams_commands2.json` | YAMS (Commands v2) `2026.11.24`, `https://cdn.yassrobotics.com/yams_commands2-2026.11.24.json`, saved under its `fileName` |
| `YAGSL-License.txt` | The YAGSL repository's root `LICENSE` (LGPL 2.1) at the same commit |
| `README.md` | Replaces upstream's README, which describes the project inside the YAGSL repository with PathPlanner |
| `UPSTREAM.md` | This file |

## Changed

| File | Change |
|---|---|
| `build.gradle` | The `// YAGSL_TESTING` ... `// END_YAGSL_TESTING` block is removed, as upstream's README says a copy outside the YAGSL repository should do. It compiled YAGSL and YAMS from sibling source trees |
| `gradlew` | Marked executable (upstream stores it without the executable bit) |
| `src/main/java/frc/robot/subsystems/swervedrive/SwerveDriveSubsystem.java` | 2026-11-29: `configurePathPlanner()` becomes `configureTempo()`, called from the same place. It builds the Tempo config from the parsed swerve JSON and `Constants` and calls `Tempo.configure(...)` with the YAMS drive's methods. `driveToPose(...)` returns a Tempo command. The PathPlanner constraints constant and imports are removed |
| `src/main/java/frc/robot/RobotContainer.java` | Builds the "Example Path" auto. The "Auto Chooser" is a `Selectable` with a "None" default and `TempoAutos.populate(...)`, in place of `AutoBuilder.buildAutoChooser()` |
| `src/main/java/frc/robot/Constants.java` | `DrivebaseConstants` gains `ROBOT_WIDTH` and `ROBOT_LENGTH`, the 0.9 m robot size from the removed PathPlanner settings |

Everything else is unchanged, `disabled-vision/` included.
