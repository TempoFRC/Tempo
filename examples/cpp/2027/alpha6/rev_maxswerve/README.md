# REV MAXSwerve, C++, WPILib 2027 alpha-6

REV's [MAXSwerve C++ Template](https://github.com/REVrobotics/MAXSwerve-Cpp-Template)
at branch `2027` `43298b6f51c8` (GradleRIO `2027.0.0-alpha-6`, REVLib
`2027.0.0-alpha-3`) with Tempo added. REV has no 2027 build of this template
for alpha-7 or alpha-8. [UPSTREAM.md](UPSTREAM.md) lists every file that
differs from REV's, including two fixes the branch needs to build.

## What Tempo adds

- `vendordeps/Tempo-wpilib2027-alpha6.json`, the Tempo vendordep for WPILib
  `2027.0.0-alpha-6`.
- `DriveSubsystem.cpp` builds the Tempo config from `ModuleConstants`,
  `kDriveKinematics` and `AutoConstants` and calls `tempo::wpi::configure(...)`
  in its constructor.
- `RobotContainer::GetAutonomousCommand()` returns "Example path", an S-curve
  in the blue alliance zone of the REBUILT field, where REV's branch has no
  auto. Tempo mirrors it on red.

## Run it in simulation

Use JDK 25. The project already includes Tempo's vendordep. For an offline
build, install the [offline bundle](https://docs.tempofrc.com/getting-started/installation/#2b-offline-install-alternative-to-step-2)
for WPILib 2027 alpha-6 first.

```sh
./gradlew simulateNative
```

In the simulator, select **Autonomous** and enable. The pose resets to
`(3.5, 2.0)`. The template doesn't simulate the drivetrain, so the SPARK
encoders and gyro stay fixed. Tempo commands the modules until the first leg
stalls, then ends the route.
