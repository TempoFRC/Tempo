# CTRE swerve with Tempo (C++, WPILib 2027 alpha-6)

This is CTR Electronics' Phoenix 6 `SwerveWithPathPlanner` example, the robot
project the Tuner X Swerve Project Generator writes, from
[Phoenix6-Examples](https://github.com/CrossTheRoadElec/Phoenix6-Examples/tree/63c5465f8d91334d948b840725b0815c3f3ac2fb/cpp/SwerveWithPathPlanner) branch
`2027_alpha5` (`63c5465f8d91`). Tempo runs the autos in place of PathPlanner.
[UPSTREAM.md](UPSTREAM.md) lists every file that changed.

## What Tempo adds

- `vendordeps/Tempo-wpilib2027-alpha6.json` replaces `vendordeps/PathplannerLibSystemCoreAlpha.json`. PathPlanner's files in `src/main/deploy/pathplanner/` are gone.
- `src/main/cpp/subsystems/CommandSwerveDrivetrain.cpp` builds the Tempo config in `ConfigureTempo()` and calls `tempo::wpi::configure(...)`,
  where `ConfigureAutoBuilder()` configured PathPlanner. The wheel radius, gearing, 12 V speed,
  slip current, supply current limit and module positions come from `TunerConstants`.
  The mass (61 kg), robot size with bumpers (0.762 m square) and wheel COF (1.6)
  come from the template's PathPlanner settings.
- `src/main/include/RobotContainer.hpp` builds two autos, "Drive forward" and "Example path", and
  `tempo::wpi::TempoAutos::populate(...)` lists them on the "Auto Mode" `SendableChooser`.

The autos stay in the blue alliance zone of the REBUILT 2026 field, the game
pack that comes with Tempo. They are written for blue and Tempo mirrors them on
red. A different field goes in `src/main/deploy/tempo/game.toml`.

## Run it in simulation

1. Run **WPILib: Simulate Robot Code** in WPILib VS Code, or `./gradlew simulateNativeRelease`.
2. Pick "Drive forward" or "Example path" on the "Auto Mode" chooser, in
   the Sim GUI's SmartDashboard view or a dashboard.
3. Enable **Autonomous** in the Sim GUI. The robot resets to the start pose and
   drives the route. The template's telemetry draws it on the `Pose` Field2d.
