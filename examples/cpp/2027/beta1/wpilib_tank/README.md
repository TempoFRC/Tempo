# WPILib differential drive with Tempo, WPILib 2027 beta 1

WPILib's C++ "Command v2 Robot" template with the drive from WPILib's
`DifferentialDrivePoseEstimator` example, from
[allwpilib](https://github.com/wpilibsuite/allwpilib) `v2027.0.0-alpha-8`,
moved to WPILib `2027.1-1.0-beta`, plus
[Tempo](https://tempofrc.com) for the autonomous path. `UPSTREAM.md` lists every file and
change.

## What Tempo adds

- `vendordeps/Tempo-wpilib2027-beta1.json`: the Tempo vendordep.
- `src/main/cpp/subsystems/Drivetrain.cpp`: the constructor calls `tempo::wpi::configure(...)`
  with the drive's pose, pose reset, measured speeds, a robot-relative velocity drive and a
  `with_tank(...)` config built from the drivetrain's track width, wheel radius and velocity
  limits, the motors and gearing its simulation uses, and the robot values added next to them.
- `src/main/cpp/commands/Autos.cpp`: `autos::ExamplePath()`, a route on the REBUILT 2026 field,
  written for the blue alliance and mirrored on red. It starts behind the starting line at
  (4.87, -1.97) facing the alliance wall and drives through (6.07, -1.17) to (6.07, 1.53).
  Coordinates are meters from the field center. A differential drive faces along its path, so
  the waypoints have no heading.
- `src/main/cpp/RobotContainer.cpp`: `GetAutonomousCommand()` returns the path.

Tempo uses the REBUILT 2026 game pack it ships with.

## Run it in simulation

Build with JDK 25 (the WPILib 2027 install's JDK). In VS Code run **WPILib: Simulate Robot
Code**, or run `./gradlew simulateNative` from this folder. Without the SystemCore toolchain
installed, add `-Ptoolchain-optional-systemcore` to Gradle commands. On Linux, GradleRIO 2027
compiles the desktop build with `g++-14`, which has to be on the `PATH`. In the simulation GUI,
pick **Autonomous** and enable the robot.

The example's `DifferentialDrivetrainSim` drives the simulated encoders and IMU, and its
simulated camera measurement keeps correcting the pose estimate toward the simulated robot.
