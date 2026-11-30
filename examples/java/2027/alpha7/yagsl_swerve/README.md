# YAGSL swerve with Tempo (WPILib 2027 alpha-7)

YAGSL's `examples/commands2` project (Commands v2, YAMS swerve) at tag
`v2026.11.24` (Yet-Another-Software-Suite/YAGSL commit `189ba1e5b22d`), with
Tempo in place of PathPlanner. YAGSL and YAMS come from their pinned
`2026.11.24` vendordeps, as upstream's README says a copy outside the YAGSL
repository should. Everything else is the YAGSL example as it came.
[UPSTREAM.md](UPSTREAM.md) lists every file that changed. Upstream's README
covers the driver controls, live tuning and the swerve JSON files:
[examples/commands2/README.md](https://github.com/Yet-Another-Software-Suite/YAGSL/blob/v2026.11.24/examples/commands2/README.md).

## What Tempo adds

- `vendordeps/Tempo-wpilib2027-alpha7.json`, the Tempo vendordep for WPILib
  `2027.0.0-alpha-7`.
- `SwerveDriveSubsystem.configureTempo()` builds the Tempo config from the
  swerve JSON files YAGSL parsed (`deploy/swerve/base`): wheel diameter,
  drive gear ratio, drive stator current limit, the drive motor and the
  module locations. The robot mass comes from `Constants.ROBOT_MASS` and the
  robot size from `Constants.DrivebaseConstants`. It then hands Tempo the
  YAMS drive's pose, odometry reset, robot-relative speeds and
  `setRobotRelativeChassisSpeeds`.
- `RobotContainer` builds one auto, "Example Path", on the REBUILT 2026 field
  that comes with Tempo, and lists it in the "Auto Chooser" after "None".
- `SwerveDriveSubsystem.driveToPose(...)`, held on the X button, drives to
  the demo pose with Tempo.

The `base` configuration is a placeholder, so replace `deploy/swerve/base`
with the robot's own YAGSL configuration before driving.

## Run it in simulation

With WPILib 2027 alpha-7 installed (JDK 25), open the folder in WPILib VS
Code and run **WPILib: Simulate Robot Code**, or from a terminal:

```sh
./gradlew simulateJava
```

In the simulator, pick "Example Path" on the "Auto Chooser" and enable
Autonomous. The robot resets to (3.3, 6.0) facing the blue alliance wall,
drives through (2.5, 4.0) and stops at (3.3, 2.0). On the red alliance the
same auto runs mirrored. `./gradlew test` runs upstream's
`RobotContainerTest`, which builds the robot and runs the scheduler for a
second.
