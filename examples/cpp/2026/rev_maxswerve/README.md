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

During the beta Tempo's vendor URLs aren't online yet, so install Tempo's
[offline bundle](https://docs.tempofrc.com/getting-started/installation/#2b-offline-install-alternative-to-step-2)
before the first build. Then:

```sh
./gradlew simulateNative
```

Builds use JDK 17. In the simulator, pick **Autonomous** and enable. REV's
templates don't simulate the drivetrain, so the robot stays where the auto
puts it: the pose resets to `(3.5, 2.0)` and Tempo commands the modules along
the path, but the SPARK encoders and the gyro never change, so Tempo ends the
route when the first leg stalls. Driving the path needs a drivetrain
simulation or a robot.
