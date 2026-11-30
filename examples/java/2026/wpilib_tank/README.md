# WPILib tank drive with Tempo, WPILib 2026

WPILib's "Command Robot" template with the drive from WPILib's `ramsetecommand` example, both
from [allwpilib](https://github.com/wpilibsuite/allwpilib) `v2026.2.1` (the drive from
`v2024.3.2`), plus [Tempo](https://tempofrc.com) for the autonomous path. `UPSTREAM.md` lists
every file and change.

## What Tempo adds

- `vendordeps/Tempo.json`: the Tempo vendordep.
- `src/main/java/frc/robot/subsystems/DriveSubsystem.java`: the constructor calls
  `Tempo.configure(...)` with the drive's pose, pose reset, measured speeds, a robot-relative
  velocity drive and a `withTank(...)` config built from the drive's own constants.
- `src/main/java/frc/robot/commands/Autos.java`: `examplePath()`, the "Example path" route on
  the REBUILT 2026 field, written for the blue alliance and mirrored on red. It starts behind
  the starting line at (3.4, 6.0) facing the alliance wall and drives through (2.5, 5.5) to
  (2.5, 2.5).
- `src/main/java/frc/robot/RobotContainer.java`: `getAutonomousCommand()` returns the path,
  which Tempo plans while the robot is disabled.

Tempo uses the REBUILT 2026 game pack it ships with.

## Run it in simulation

Build with JDK 17. In VS Code run **WPILib: Simulate Robot Code**, or run `./gradlew
simulateJava` from this folder. In the simulation GUI, pick **Autonomous** and enable the robot.

The WPILib example has no drivetrain simulation, so in simulation the encoders and gyro read
zero and the pose stays at the path's start. Tempo still plans the path and sends the drive its
speeds.
