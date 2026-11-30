// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import com.tempo.Composer;
import com.tempo.TempoAutos;
import org.wpilib.command2.Command;
import org.wpilib.command2.button.CommandGamepad;
import org.wpilib.command2.button.Trigger;
import org.wpilib.framework.TimedRobot;
import org.wpilib.math.filter.SlewRateLimiter;
import first.robot.Constants.OperatorConstants;
import first.robot.commands.Autos;
import first.robot.commands.ExampleCommand;
import first.robot.subsystems.Drivetrain;
import first.robot.subsystems.ExampleSubsystem;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  private final ExampleSubsystem exampleSubsystem = new ExampleSubsystem();
  private final Drivetrain mecanum = new Drivetrain();

  private final CommandGamepad driverController =
      new CommandGamepad(OperatorConstants.DRIVER_CONTROLLER_PORT);

  // Slew rate limiters to make joystick inputs more gentle; 1/3 sec from 0 to 1.
  private final SlewRateLimiter xVelocityLimiter = new SlewRateLimiter(3);
  private final SlewRateLimiter yVelocityLimiter = new SlewRateLimiter(3);
  private final SlewRateLimiter rotLimiter = new SlewRateLimiter(3);

  // The autonomous path, built after the drivetrain has configured Tempo
  private final Composer examplePath = Autos.examplePath();

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    // Configure the trigger bindings
    configureBindings();

    // Drive field-relative with the gamepad when no other command uses the drivetrain
    mecanum.setDefaultCommand(mecanum.run(() -> driveWithJoystick(true)));

    // Plan the autonomous path while the robot is disabled
    TempoAutos.prePlan(() -> examplePath);
  }

  private void driveWithJoystick(boolean fieldRelative) {
    // Get the x velocity. We are inverting this because gamepads return
    // negative values when we push forward.
    final var xVelocity =
        -xVelocityLimiter.calculate(driverController.getLeftY()) * Drivetrain.MAX_VELOCITY;

    // Get the y velocity or sideways/strafe velocity. We are inverting this because
    // we want a positive value when we pull to the left. Gamepads
    // return positive values when you pull to the right by default.
    final var yVelocity =
        -yVelocityLimiter.calculate(driverController.getLeftX()) * Drivetrain.MAX_VELOCITY;

    // Get the rate of angular rotation. We are inverting this because we want a
    // positive value when we pull to the left (remember, CCW is positive in
    // mathematics). Gamepads return positive values when you pull to
    // the right by default.
    final var rot =
        -rotLimiter.calculate(driverController.getRightX()) * Drivetrain.MAX_ANGULAR_VELOCITY;

    mecanum.drive(xVelocity, yVelocity, rot, fieldRelative, TimedRobot.DEFAULT_PERIOD);
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link org.wpilib.command2.button.CommandGenericHID}'s
   * subclasses for {@link CommandGamepad Gamepad} gamepads or {@link
   * org.wpilib.command2.button.CommandJoystick Flight joysticks}.
   */
  private void configureBindings() {
    // Schedule `ExampleCommand` when `exampleCondition` changes to `true`
    new Trigger(exampleSubsystem::exampleCondition).onTrue(new ExampleCommand(exampleSubsystem));

    // Schedule `exampleMethodCommand` when the Gamepad's right face button is pressed,
    // cancelling on release.
    driverController.faceRight().whileTrue(exampleSubsystem.exampleMethodCommand());
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // The example Tempo path will be run in autonomous
    return examplePath.command();
  }
}
