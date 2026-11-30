// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive.module.turn;

import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

public interface TurnIO {
  @AutoLog
  public static class TurnIOInputs {
    public boolean connected = false;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
  }

  default void updateInputs(TurnIOInputs inputs) {}

  default void setOpenLoop(double outputVolts) {}

  default void setPosition(Rotation2d setpoint, Rotation2d currentPosition) {}

  default void setPID(double kP, double kI, double kD, double kS, double kV, double kA) {}
}
