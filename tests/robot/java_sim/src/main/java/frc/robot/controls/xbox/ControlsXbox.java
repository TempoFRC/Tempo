// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.controls.xbox;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.controls.Controls;
import org.littletonrobotics.junction.Logger;

/** the competition Xbox layout. */
public class ControlsXbox implements Controls {
  protected final CommandXboxController controller;

  public ControlsXbox(int port) {
    controller = new CommandXboxController(port);
  }

  @Override
  public double getForward() {
    return -controller.getLeftY();
  }

  @Override
  public double getStrafe() {
    return -controller.getLeftX();
  }

  @Override
  public double getTurn() {
    return -controller.getRightX();
  }

  @Override
  public Trigger resetGyro() {
    return controller.start().and(controller.back());
  }

  @Override
  public Trigger lockWheels() {
    return controller.x();
  }

  @Override
  public Trigger intake() {
    return controller.leftTrigger();
  }

  @Override
  public Trigger stowIntake() {
    return controller.leftBumper();
  }

  @Override
  public Trigger spit() {
    return controller.povDown();
  }

  @Override
  public Trigger shoot() {
    return controller.rightTrigger();
  }

  @Override
  public Trigger shootBackup() {
    return controller.povRight();
  }

  @Override
  public Trigger stowHood() {
    return controller.leftBumper().and(controller.rightBumper());
  }

  @Override
  public Trigger unclog() {
    return controller.y();
  }

  @Override
  public Trigger forceFerryLeft() {
    return controller.a();
  }

  @Override
  public Trigger forceFerryRight() {
    return controller.b();
  }

  @Override
  public Trigger goToPose() {
    return controller.povUp();
  }

  /** POV left: the one cardinal D-pad direction the competition layout never claimed. */
  @Override
  public Trigger recordWaypoint() {
    return controller.povLeft();
  }

  /** both stick clicks: dumping throws away everything recorded, so it wants a deliberate press. */
  @Override
  public Trigger dumpWaypoints() {
    return controller.leftStick().and(controller.rightStick());
  }

  @Override
  public boolean driverConnected() {
    return controller.isConnected();
  }

  @Override
  public void rumbleDriver(double value) {
    Controls.rumble(controller.getHID(), value);
  }

  @Override
  public void periodic() {
    logController("Xbox");
  }

  protected void logController(String type) {
    Logger.recordOutput("Controls/Driver/Connected", controller.isConnected());
    Logger.recordOutput("Controls/Driver/Name", controller.getHID().getName());
    Logger.recordOutput("Controls/Driver/ControlsType", type);
    Logger.recordOutput("Controls/Driver/AxisCount", controller.getHID().getAxisCount());
    Logger.recordOutput("Controls/Driver/Forward", getForward());
    Logger.recordOutput("Controls/Driver/Strafe", getStrafe());
    Logger.recordOutput("Controls/Driver/Turn", getTurn());
    Logger.recordOutput("Controls/Driver/LeftTrigger", getLeftTrigger());
    Logger.recordOutput("Controls/Driver/RightTrigger", getRightTrigger());
  }

  /** Raw axis by index, 0.0 when the controller does not report that many axes. */
  protected double axis(int index) {
    if (index < 0 || index >= controller.getHID().getAxisCount()) {
      return 0.0;
    }
    return controller.getHID().getRawAxis(index);
  }

  protected double getLeftTrigger() {
    return controller.getLeftTriggerAxis();
  }

  protected double getRightTrigger() {
    return controller.getRightTriggerAxis();
  }
}
