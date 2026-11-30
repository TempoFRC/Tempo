# WPILib differential drive with Tempo, WPILib 2026

WPILib's C++ "Command Robot" template from [allwpilib](https://github.com/wpilibsuite/allwpilib)
`v2026.2.1` with the drive from WPILib's `RamseteCommand` example at `v2024.3.2`, the last
release with a command-based differential drive example, plus [Tempo](https://tempofrc.com) for
the autonomous path. `UPSTREAM.md` lists every file and change.

## What Tempo adds

- `vendordeps/Tempo.json`: the Tempo vendordep.
- `src/main/cpp/subsystems/DriveSubsystem.cpp`: the constructor calls
  `tempo::wpi::configure(...)` with the drive's pose, pose reset, measured speeds, a
  robot-relative velocity drive and a `with_tank(...)` config built from the drive's gearbox,
  wheel and track width constants, the example's `AutoConstants` limits and the robot values
  added to `Constants.h`.
- `src/main/cpp/commands/Autos.cpp`: `autos::ExamplePath()`, a route on the REBUILT 2026 field,
  written for the blue alliance and mirrored on red. It starts behind the starting line at (3.4,
  6.0) facing the alliance wall and drives through (2.2, 5.2) to (2.2, 2.5). A differential
  drive faces along its path, so the waypoints have no heading.
- `src/main/cpp/RobotContainer.cpp`: `GetAutonomousCommand()` returns the path.

Tempo uses the REBUILT 2026 game pack it ships with.

## Run it in simulation

Build with JDK 17. In VS Code run **WPILib: Simulate Robot Code**, or run
`./gradlew simulateNative` from this folder. Without the roboRIO toolchain installed, add
`-Ptoolchain-optional-roboRio` to Gradle commands. In the simulation GUI, pick **Autonomous**
and enable the robot.

The `RamseteCommand` example has no drivetrain simulation, so in simulation the encoders and
gyro read zero and the pose stays at the path's start. Tempo still plans the path and sends the
drive its speeds.
