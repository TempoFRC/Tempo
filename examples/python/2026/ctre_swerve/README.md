# CTRE swerve with Tempo (Python, WPILib 2026)

This is CTR Electronics' Phoenix 6 `SwerveWithPathPlanner` example, the robot
project the Tuner X Swerve Project Generator writes, from
[Phoenix6-Examples](https://github.com/CrossTheRoadElec/Phoenix6-Examples/tree/c910949e7456b67963e72e51a5435eb46fb8eac0/python/SwerveWithPathPlanner) branch
`main` (`c910949e7456`). Tempo runs the autos in place of PathPlanner.
[UPSTREAM.md](UPSTREAM.md) lists every file that changed.

## What Tempo adds

- `pyproject.toml` requires `robotpy-tempo` in place of `robotpy-pathplannerlib`. PathPlanner's files in `deploy/pathplanner/` are gone.
- `subsystems/command_swerve_drivetrain.py` builds the Tempo config in `_configure_tempo()` and calls `Tempo.configure(...)`,
  where `_configure_auto_builder()` configured PathPlanner. The wheel radius, gearing, 12 V speed,
  slip current, supply current limit and module positions come from `TunerConstants`.
  The mass (61 kg), robot size with bumpers (0.762 m square) and wheel COF (1.6)
  come from the template's PathPlanner settings.
- `robotcontainer.py` builds two autos, "Drive forward" and "Example path", and
  `TempoAutos.populate(...)` lists them on the "Auto Mode" `SendableChooser`. `Tempo.warmup()` starts Tempo's warmup.

The autos stay in the blue alliance zone of the REBUILT 2026 field, the game
pack that comes with Tempo. They are written for blue and Tempo mirrors them on
red. A different field goes in `deploy/tempo/game.toml`.

On a roboRIO Tempo prints a warning that the robot loop isn't at real-time
priority. [Connect the drivetrain](https://docs.tempofrc.com/getting-started/wpilib-wiring/#3-raise-the-loop-priority)
has the one line that raises it.

## Run it in simulation

1. Install Tempo's `robotpy-tempo` package as the
   [installation page](https://docs.tempofrc.com/getting-started/installation/) describes, then
   run `python -m robotpy sync`.
2. Run `python -m robotpy sim`.
3. Pick "Drive forward" or "Example path" on the "Auto Mode" chooser, in
   the Sim GUI's SmartDashboard view or a dashboard.
4. Enable **Autonomous** in the Sim GUI. The robot resets to the start pose and
   drives the route. The template's telemetry draws it on the `Pose` Field2d.
