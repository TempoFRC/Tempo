# Upstream

| | |
|---|---|
| Source | [robotpy/mostrobotpy](https://github.com/robotpy/mostrobotpy) `examples/robot/HatchbotInlined` and `examples/robot/MecanumBot` |
| Ref | tag `2027.0.0a6.post1` (`32efde1314ece2d598ae3ccf372631498a81c841`) |
| RobotPy | `2027.0.0a6.post1` |
| License | WPILib BSD license, named in each file's header. `WPILib-License.md` is the repository's `LICENSE.md` at the tag |

## Files

| File | Source and changes |
|---|---|
| `robot.py` | `HatchbotInlined/robot.py`. Calls `Tempo.warmup()` after the container |
| `robotcontainer.py` | `HatchbotInlined/robotcontainer.py`. The drive subsystem is the mecanum `Drivetrain`, and its default command is `MecanumBot`'s joystick drive (driveWithJoystick(), field-relative, with its slew rate limiters), driven from the template's controller. The chooser is `TempoAutos.chooser(...)` (a `SendableChooser`) holding the Tempo autos, published with `SmartDashboard.putData("Autonomous", ...)` as before. The hatch subsystem, its bindings and the half-speed binding (the mecanum drivetrain has no output scaling) are removed |
| `commands/autos.py` | `HatchbotInlined/commands/autos.py`. The `Autos` factories return the Tempo routes "Drive forward" and "Example path" in place of the encoder-distance hatch autos |
| `constants.py` | `HatchbotInlined/constants.py`. Keeps `kDriverControllerPort` and replaces the tank, hatch and auto values with `kMaxAcceleration`, `kFrameWidth`, `kFrameLength` and `kBumperThickness` for Tempo |
| `subsystems/drivetrain.py` | `MecanumBot/drivetrain.py`. `Drivetrain` is a `commands2.Subsystem` whose `periodic()` calls `updateOdometry()`, in place of `MecanumBot`'s robot calling it in autonomous only. Its encoders get a distance per pulse from a 0.0508 m wheel radius and 4096 counts, the values the `DifferentialDrivePoseEstimator` example at the tag uses, since `MecanumBot` sets none and its odometry would count pulses as meters. Adds the Tempo methods and the `Tempo.configure(...)` call |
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
