# YAGSL swerve with Tempo (WPILib 2026)

YAGSL's `examples/drivebase_with_PathPlanner` project at tag `2026.4.1`
(Yet-Another-Software-Suite/YAGSL commit `a72328d84184`), with Tempo in
place of PathPlanner. Everything else is the YAGSL example as it came.
[UPSTREAM.md](UPSTREAM.md) lists every file that changed.

## What Tempo adds

- `vendordeps/Tempo.json`, the Tempo vendordep for WPILib 2026.
- `SwerveSubsystem.setupTempo()` builds the Tempo config from the swerve
  JSON files YAGSL parsed (`deploy/swerve/neo`): wheel diameter, drive gear
  ratio, drive motor, drive current limit, wheel grip and module locations.
  The robot mass comes from `Constants.ROBOT_MASS` and the robot size from
  `Constants.DrivebaseConstants`. It then hands Tempo the subsystem's pose,
  odometry reset, robot-relative speeds and `setChassisSpeeds`.
- `RobotContainer` builds one auto, "Example Path", on the REBUILT 2026 field
  that comes with Tempo. It's listed in the "Auto Chooser" next to YAGSL's
  "Do Nothing" and "Drive Forward".
- `SwerveSubsystem.driveToPose(...)` drives to a pose with Tempo.
- `Robot.robotInit()` raises the robot loop to real-time priority.

The `neo` configuration is a placeholder, so replace `deploy/swerve` with
the robot's own YAGSL configuration before driving.

## Run it in simulation

With WPILib 2026 installed, open the folder in WPILib VS Code and run
**WPILib: Simulate Robot Code**, or from a terminal:

```sh
./gradlew simulateJava
```

In the simulator, pick "Example Path" on the "Auto Chooser" and enable
Autonomous. The robot resets to (3.3, 6.0) facing the blue alliance wall,
drives through (2.5, 4.0) and stops at (3.3, 2.0). On the red alliance the
same auto runs mirrored.
