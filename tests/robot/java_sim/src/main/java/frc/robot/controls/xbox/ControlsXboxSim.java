// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.controls.xbox;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/**
 * the Xbox layout as the simulator reports it.
 *
 * <p>a simulated controller exposes its axes in a different order than the real HID, and its
 * triggers read -1..1 instead of 0..1. Only those differences are overridden; every button binding
 * is inherited, so the two layouts cannot drift apart.
 */
public class ControlsXboxSim extends ControlsXbox {
  private static final double triggerThreshold = 0.5;

  private static final int leftXAxis = 0;
  private static final int leftYAxis = 1;
  private static final int leftTriggerAxis = 2;
  private static final int rightXAxis = 3;
  private static final int rightTriggerAxis = 5;

  public ControlsXboxSim(int port) {
    super(port);
  }

  @Override
  public double getForward() {
    return -axis(leftYAxis);
  }

  @Override
  public double getStrafe() {
    return -axis(leftXAxis);
  }

  @Override
  public double getTurn() {
    return -axis(rightXAxis);
  }

  @Override
  public Trigger intake() {
    return new Trigger(() -> getLeftTrigger() > triggerThreshold);
  }

  @Override
  public Trigger shoot() {
    return new Trigger(() -> getRightTrigger() > triggerThreshold);
  }

  @Override
  public void periodic() {
    logController("XboxSim");
  }

  @Override
  protected double getLeftTrigger() {
    return triggerValue(axis(leftTriggerAxis));
  }

  @Override
  protected double getRightTrigger() {
    return triggerValue(axis(rightTriggerAxis));
  }

  /** Sim reports triggers as -1..1; the rest of the robot expects 0..1. */
  private double triggerValue(double raw) {
    return MathUtil.clamp((raw + 1.0) / 2.0, 0.0, 1.0);
  }
}
