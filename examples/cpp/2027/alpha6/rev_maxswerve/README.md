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

During the beta Tempo's vendor URLs aren't online yet, so install Tempo's
[offline bundle](https://docs.tempofrc.com/getting-started/installation/#2b-offline-install-alternative-to-step-2)
before the first build. Then:

```sh
./gradlew simulateNative
```

Builds use JDK 25. In the simulator, pick **Autonomous** and enable. REV's
templates don't simulate the drivetrain, so the robot stays where the auto
puts it: the pose resets to `(3.5, 2.0)` and Tempo commands the modules along
the path, but the SPARK encoders and the gyro never change, so Tempo ends the
route when the first leg stalls. Driving the path needs a drivetrain
simulation or a robot.
