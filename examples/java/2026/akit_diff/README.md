# AdvantageKit differential drive with Tempo

This is AdvantageKit's differential drive template from release
[v26.0.2](https://github.com/Mechanical-Advantage/AdvantageKit/releases/tag/v26.0.2)
(`AdvantageKit_DiffDriveTemplate.zip`, WPILib 2026), with Tempo running the
autos in place of PathPlanner. The template's own documentation is at
<https://docs.advantagekit.org/getting-started/template-projects/diff-drive-template>.

## What Tempo adds

- `vendordeps/Tempo.json` replaces `vendordeps/PathplannerLib.json`.
- `subsystems/drive/DriveConstants.java` builds a `TempoConfig` for a tank drive
  from the template's motor, gearing, wheel and track width constants, the robot
  mass, the wheel COF and the 0.9 m robot size (with bumpers) that the template gave
  PathPlanner.
- `subsystems/drive/Drive.java` calls `Tempo.configure(...)` where it called
  `AutoBuilder.configure(...)`, and logs Tempo's planned path and setpoint to
  `Odometry/Trajectory` and `Odometry/TrajectorySetpoint`, the keys PathPlanner used.
- `RobotContainer.java` builds two autos on the REBUILT 2026 field, "Drive Forward"
  and "Example Path", and `TempoAutos.populate(...)` adds them to the "Auto
  Choices" chooser next to the template's characterization and SysId routines.
  A differential drive faces along its path, so the waypoints after the start
  are positions without a heading.
- `Robot.java` turns on the template's two commented-out
  `Threads.setCurrentThreadPriority(...)` lines in `robotPeriodic()`, since Tempo
  prints a warning on a roboRIO when the robot loop isn't at real-time priority.

Tempo plans around the REBUILT 2026 field that comes with it. A different field
goes in `src/main/deploy/tempo/game.toml`.

At startup Tempo warns that the 4.0 m/s `maxSpeedMetersPerSec` is above the
3.96 m/s free speed of two CIMs at 10.71:1 on 6 in wheels. A measured top speed
in `maxSpeedMetersPerSec` clears it.

## Run it in simulation

1. Run **WPILib: Simulate Robot Code** and tick **Sim GUI** (the template turns
   the GUI off by default), or run `./gradlew simulateJava`.
2. Pick "Drive Forward" or "Example Path" on the "Auto Choices" chooser, in a
   dashboard such as Elastic or in the Sim GUI's SmartDashboard view.
3. Enable **Autonomous** in the Sim GUI. AdvantageScope shows the robot under
   `Odometry/Robot` and the planned path under `Odometry/Trajectory`.
