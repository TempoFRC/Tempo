# WPILib tank drive with Tempo, WPILib 2027 alpha-6

WPILib's "Command v2 Robot" template with the drive from WPILib's
`differentialdriveposeestimator` example, both from
[allwpilib](https://github.com/wpilibsuite/allwpilib) `v2027.0.0-alpha-6`, plus
[Tempo](https://tempofrc.com) for the autonomous path. `UPSTREAM.md` lists every file and
change.

## What Tempo adds

- `vendordeps/Tempo-wpilib2027-alpha6.json`: the Tempo vendordep.
- `src/main/java/first/robot/subsystems/Drivetrain.java`: the constructor calls
  `Tempo.configure(...)` with the drive's pose, pose reset, measured speeds, a robot-relative
  velocity drive and a `withTank(...)` config built from the drive's own constants.
- `src/main/java/first/robot/commands/Autos.java`: `examplePath()`, the "Example path" route on
  the REBUILT 2026 field, written for the blue alliance and mirrored on red. It starts behind
  the starting line at (3.4, 6.0) facing the alliance wall and drives through (2.5, 5.5) to
  (2.5, 2.5).
- `src/main/java/first/robot/RobotContainer.java`: `getAutonomousCommand()` returns the path,
  which Tempo plans while the robot is disabled.

Tempo uses the REBUILT 2026 game pack it ships with.

## Run it in simulation

Build with JDK 25 (the WPILib 2027 install's JDK). In VS Code run **WPILib: Simulate Robot
Code**, or run `./gradlew simulateJava` from this folder. In the simulation GUI, pick
**Autonomous** and enable the robot.

The drive class has WPILib's `DifferentialDrivetrainSim`, so the simulated robot drives the
path. The `Field` widget shows the simulated robot and `FieldEstimation` the pose estimate.
