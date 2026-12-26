# WPILib mecanum drive with Tempo, WPILib 2027 beta 1

WPILib's C++ "Command v2 Robot" template with the drive from WPILib's `MecanumBot` example, both
from [allwpilib](https://github.com/wpilibsuite/allwpilib) `v2027.0.0-alpha-8`,
moved to WPILib `2027.1-1.0-beta`, plus
[Tempo](https://tempofrc.com) for the autonomous path. `UPSTREAM.md` lists every file and
change.

## What Tempo adds

- `vendordeps/Tempo-wpilib2027-beta1.json`: the Tempo vendordep.
- `src/main/include/subsystems/Drivetrain.hpp`: the constructor calls
  `tempo::wpi::configure(...)` with the drive's pose, pose reset, measured speeds, a
  robot-relative velocity drive and a `with_mecanum(...)` config built from the drivetrain's
  wheel locations and velocity limits and the acceleration limit, frame and bumper sizes added
  next to them.
- `src/main/cpp/commands/Autos.cpp`: `autos::ExamplePath()`, a route on the REBUILT 2026 field,
  written for the blue alliance and mirrored on red. It starts behind the starting line at
  (4.87, -1.97) facing the alliance wall and drives through (6.27, -0.97) to (6.27, 1.53).
  Coordinates are meters from the field center.
- `src/main/cpp/RobotContainer.cpp`: `GetAutonomousCommand()` returns the path.

Tempo uses the REBUILT 2026 game pack it ships with.

## Run it in simulation

Build with JDK 25 (the WPILib 2027 install's JDK). In VS Code run **WPILib: Simulate Robot
Code**, or run `./gradlew simulateNative` from this folder. Without the SystemCore toolchain
installed, add `-Ptoolchain-optional-systemcore` to Gradle commands. On Linux, GradleRIO 2027
compiles the desktop build with `g++-14`, which has to be on the `PATH`. In the simulation GUI,
pick **Autonomous** and enable the robot.

The `MecanumBot` example has no drivetrain simulation, so in simulation the encoders and IMU
read zero and the pose stays at the path's start. Tempo still plans the path and sends the drive
its speeds.
