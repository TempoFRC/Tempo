# REV MAXSwerve, C++, WPILib 2026

REV's [MAXSwerve C++ Template](https://github.com/REVrobotics/MAXSwerve-Cpp-Template)
at `main` `cfa777ee9df4` with Tempo added. REV's own README, with the encoder
calibration steps and prerequisites, is at that link.
[UPSTREAM.md](UPSTREAM.md) lists every file that differs from REV's.

## What Tempo adds

- `vendordeps/Tempo.json`, the Tempo vendordep for WPILib 2026.
- `DriveSubsystem.cpp` builds the Tempo config from `ModuleConstants`,
  `kDriveKinematics` and `AutoConstants` and calls `tempo::wpi::configure(...)`
  in its constructor.
- `RobotContainer::GetAutonomousCommand()` returns "Example path", an S-curve
  in the blue alliance zone of the REBUILT field in place of REV's trajectory.
  Tempo mirrors it on red.

Everything else is REV's template as it came, apart from the build and
odometry fixes listed in UPSTREAM.md.

## Run it in simulation

Use JDK 17. The project already includes Tempo's vendordep. For an offline
build, install the [offline bundle](https://docs.tempofrc.com/getting-started/installation/#2b-offline-install-alternative-to-step-2)
for WPILib 2026 first.

```sh
./gradlew simulateNative
```

In the simulator, select **Autonomous** and enable. The pose resets to
`(3.5, 2.0)`. The template doesn't simulate the drivetrain, so the SPARK
encoders and gyro stay fixed. Tempo commands the modules until the first leg
stalls, then ends the route.
