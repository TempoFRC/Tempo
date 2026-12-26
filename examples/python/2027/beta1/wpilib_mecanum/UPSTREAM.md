# Upstream

| | |
|---|---|
| Source | [robotpy/mostrobotpy](https://github.com/robotpy/mostrobotpy) `examples/robot/HatchbotInlined` and `examples/robot/MecanumBot` |
| Ref | tag `2027.0.0a8` (`c286cc27b194d5fdd91da603dd61f7b558078c4e`) |
| RobotPy | `2027.1.0b1` |
| License | WPILib BSD license, named in each file's header. `WPILib-License.md` is the repository's `LICENSE.md` at the tag |

## Files

| File | Source and changes |
|---|---|
| `robot.py` | `HatchbotInlined/robot.py`. Calls `Tempo.warmup()` after the container |
| `robotcontainer.py` | `HatchbotInlined/robotcontainer.py`. The drive subsystem is the mecanum `Drivetrain`, and its default command is `MecanumBot`'s joystick drive (drive_with_joystick(), field-relative, with its slew rate limiters), driven from the template's controller. The chooser is `TempoAutos.chooser(...)` (a `tunables.Selectable`) holding the Tempo autos, published with `tunables.publish("Autonomous", ...)` as before. The hatch subsystem, its bindings and the half-speed binding (the mecanum drivetrain has no output scaling) are removed |
| `commands/autos.py` | `HatchbotInlined/commands/autos.py`. The `Autos` factories return the Tempo routes "Drive forward" and "Example path" in place of the encoder-distance hatch autos |
| `constants.py` | `HatchbotInlined/constants.py`. Keeps `DRIVER_CONTROLLER_PORT` and replaces the tank, hatch and auto values with `MAX_ACCELERATION`, `FRAME_WIDTH`, `FRAME_LENGTH` and `BUMPER_THICKNESS` for Tempo |
| `subsystems/drivetrain.py` | `MecanumBot/drivetrain.py`. `Drivetrain` is a `commands2.Subsystem` whose `periodic()` calls `update_odometry()`, in place of `MecanumBot`'s robot calling it in autonomous only. Its encoders get a distance per pulse from a 0.0508 m wheel radius and 4096 counts, the values the `DifferentialDrivePoseEstimator` example at the tag uses, since `MecanumBot` sets none and its odometry would count pulses as meters. Adds the Tempo methods and the `Tempo.configure(...)` call |
| `subsystems/__init__.py` | `HatchbotInlined/subsystems/__init__.py` (empty) |
| `pyproject.toml` | Written by `robotpy init` (robotpy-cli 2027.0.1b2), with the `commands2` component on and `robotpy-tempo` in `requires` |
| `.gitignore` | Written by `robotpy init` |
| `tests/robot_test.py` | Written by `robotpy add-tests` |
| `WPILib-License.md` | The license the file headers name |
| `README.md`, `UPSTREAM.md` | This project's notes |

Not copied: `HatchbotInlined/subsystems/drivesubsystem.py` and
`hatchsubsystem.py` (the tank drive and hatch mechanism) and `MecanumBot/robot.py`
(a timed robot, replaced by the command-based `robot.py`). Neither source
simulates the drivetrain, and this project adds no simulation.

## Moved to RobotPy 2027.1.0b1

The project is the 2027.0.0a8 example with the names RobotPy 2027.1.0b1 uses.

| File | Change |
|---|---|
| `pyproject.toml` | `robotpy_version` is `2027.1.0b1` |
| `robot.py` | The `..._init` methods are `..._start` |
| `subsystems/drivetrain.py` | `Encoder` is `QuadratureEncoder` |
