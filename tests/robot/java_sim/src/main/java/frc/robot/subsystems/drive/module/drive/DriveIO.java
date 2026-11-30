// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive.module.drive;

import org.littletonrobotics.junction.AutoLog;

public interface DriveIO {
  @AutoLog
  public static class DriveIOInputs {
    public boolean connected = false;
    public double positionRad = 0.0;
    public double velocityRadPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
  }

  default void updateInputs(DriveIOInputs inputs) {}

  default void setOpenLoop(double outputVolts) {}

  default void setVelocity(double velocityRadPerSec) {}

  default void setPID(double kP, double kI, double kD, double kS, double kV, double kA) {}

  default double getPositionRad() {
    return 0.0;
  }
}
