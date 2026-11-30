# Upstream

| | |
|---|---|
| Robot | [robotpy/examples](https://github.com/robotpy/examples) `HatchbotInlined/robot.py`, ref `70cfcfc3965229309c3b0b6264e1789225d080b0` (`main`, 2026-05-02) |
| Drive, constants, container | [allwpilib](https://github.com/wpilibsuite/allwpilib) `wpilibjExamples/src/main/java/edu/wpi/first/wpilibj/examples/mecanumcontrollercommand` at `v2026.2.1` (`c89401250fbd412ba050f595551d0a451b7307a2`), in Python |
| RobotPy | `2026.2.2` |
| License | WPILib BSD license, named in each file's header. `WPILib-License.md` is allwpilib's `LICENSE.md` at `v2026.2.1` |

## Files

| File | Source and changes |
|---|---|
| `robot.py` | `HatchbotInlined/robot.py`. Calls `Tempo.warmup()` at the end of `robotInit()` |
| `robotcontainer.py` | The Java example's `RobotContainer`. `getAutonomousCommand()` returns the Tempo route "Example path", built in `__init__`, in place of the trajectory and `MecanumControllerCommand` |
| `constants.py` | The Java example's `Constants`. Adds the frame size and bumper thickness to `DriveConstants`, and `AutoConstants.kTempoConfig` |
| `subsystems/drivesubsystem.py` | The Java example's `DriveSubsystem`. Calls `Tempo.configure(...)` at the end of `__init__`. Adds `getRobotRelativeSpeeds()` and `driveRobotRelative()`, which runs the example's feedforward and per-wheel velocity gains the way `MecanumControllerCommand` did |
| `subsystems/__init__.py` | `HatchbotInlined/subsystems/__init__.py` (empty) |
| `pyproject.toml` | Written by `robotpy init` (robotpy-cli 2026.0.1), with the `commands2` component on and `robotpy-tempo` in `requires` |
| `.gitignore` | Written by `robotpy init` |
| `tests/pyfrc_test.py` | Written by `robotpy add-tests` |
| `WPILib-License.md` | The license the file headers name |
| `README.md`, `UPSTREAM.md` | This project's notes |

`HatchbotInlined/physics.py` simulates that example's tank drive and is not
copied. Neither source simulates a mecanum drivetrain.

## Differences from the Java example

- `MecanumDrive` takes the four motor controllers, which registers them as its
  children, in place of four `set` method references and
  `SendableRegistry.addChild` calls. RobotPy cannot keep the method references
  alive for `addChild`. The drive is the `mecanumDrive` attribute, since a
  Python attribute named `drive` would hide the `drive()` method.
- `getCurrentWheelSpeeds()` and `getCurrentWheelDistances()` pass the wheels in
  the front-left, front-right, rear-left, rear-right order the WPILib types
  take. The Java example passes the rear-left wheel second.
- `setDriveMotorControllersVolts()` feeds the `MecanumDrive` safety timer, as
  RobotPy's `RamseteCommand` example does in `tankDriveVolts()`.
- `AutoConstants` keeps the trajectory controller gains, which nothing reads
  now that Tempo follows the path.
