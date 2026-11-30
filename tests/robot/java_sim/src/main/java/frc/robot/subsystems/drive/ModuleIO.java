// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

/**
 * one swerve module's hardware.
 *
 * <p>both drive stacks implement this: the CTRE-generated {@code ModuleIOTalonFXReal} and the
 * composed {@code ModuleIOReal}, which delegates to separate drive, turn, and encoder layers. Every
 * method defaults to a no-op so a partially wired robot still runs.
 */
public interface ModuleIO {
  @AutoLog
  public static class ModuleIOInputs {
    public boolean driveConnected = false;
    public double drivePositionRad = 0.0;
    public double driveVelocityRadPerSec = 0.0;
    public double driveAppliedVolts = 0.0;
    public double driveCurrentAmps = 0.0;

    public boolean turnConnected = false;
    public boolean turnEncoderConnected = false;
    public Rotation2d turnAbsolutePosition = Rotation2d.kZero;
    public Rotation2d turnPosition = Rotation2d.kZero;
    public double turnVelocityRadPerSec = 0.0;
    public double turnAppliedVolts = 0.0;
    public double turnCurrentAmps = 0.0;

    public double[] odometryTimestamps = new double[] {};
    public double[] odometryDrivePositionsRad = new double[] {};
    public Rotation2d[] odometryTurnPositions = new Rotation2d[] {};
  }

  /** updates the set of loggable inputs. */
  public default void updateInputs(ModuleIOInputs inputs) {}

  /** run the drive motor at the specified open loop value. */
  public default void setDriveOpenLoop(double output) {}

  /** run the turn motor at the specified open loop value. */
  public default void setTurnOpenLoop(double output) {}

  /** run the drive motor at the specified velocity. */
  public default void setDriveVelocity(double velocityRadPerSec) {}

  /** run the turn motor to the specified rotation. */
  public default void setTurnPosition(Rotation2d rotation) {}

  public default void setDrivePID(
      double kP, double kI, double kD, double kS, double kV, double kA) {}

  public default void setTurnPID(
      double kP, double kI, double kD, double kS, double kV, double kA) {}
}
