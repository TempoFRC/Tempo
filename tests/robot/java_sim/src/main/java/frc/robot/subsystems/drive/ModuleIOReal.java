// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.subsystems.drive.module.drive.DriveIO;
import frc.robot.subsystems.drive.module.drive.DriveIO.DriveIOInputs;
import frc.robot.subsystems.drive.module.encoder.EncoderIO;
import frc.robot.subsystems.drive.module.encoder.EncoderIOInputs;
import frc.robot.subsystems.drive.module.turn.TurnIO;
import frc.robot.subsystems.drive.module.turn.TurnIO.TurnIOInputs;
import frc.robot.subsystems.drive.odometry.GenericOdometryThread;
import java.util.Queue;

public class ModuleIOReal implements ModuleIO {
  private final DriveIO driveIO;
  private final TurnIO turnIO;
  private final EncoderIO encoderIO;

  private final DriveIOInputs driveInputs = new DriveIOInputs();
  private final TurnIOInputs turnInputs = new TurnIOInputs();
  private final EncoderIOInputs encoderInputs = new EncoderIOInputs();

  private final Queue<Double> timestampQueue;
  private final Queue<Double> drivePositionQueue;
  private final Queue<Double> turnPositionQueue;

  public ModuleIOReal(DriveIO driveIO, TurnIO turnIO, EncoderIO encoderIO) {
    this.driveIO = driveIO;
    this.turnIO = turnIO;
    this.encoderIO = encoderIO;

    timestampQueue = GenericOdometryThread.getInstance().makeTimestampQueue();
    drivePositionQueue =
        GenericOdometryThread.getInstance().registerSignal(driveIO::getPositionRad);
    turnPositionQueue =
        GenericOdometryThread.getInstance()
            .registerSignal(() -> encoderIO.getPosition().getRadians());
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    driveIO.updateInputs(driveInputs);
    turnIO.updateInputs(turnInputs);
    encoderIO.updateInputs(encoderInputs);

    inputs.driveConnected = driveInputs.connected;
    inputs.drivePositionRad = driveInputs.positionRad;
    inputs.driveVelocityRadPerSec = driveInputs.velocityRadPerSec;
    inputs.driveAppliedVolts = driveInputs.appliedVolts;
    inputs.driveCurrentAmps = driveInputs.currentAmps;

    inputs.turnConnected = turnInputs.connected;
    inputs.turnAppliedVolts = turnInputs.appliedVolts;
    inputs.turnCurrentAmps = turnInputs.currentAmps;

    inputs.turnEncoderConnected = encoderInputs.connected;
    inputs.turnAbsolutePosition = encoderInputs.absolutePosition;
    inputs.turnPosition = encoderInputs.position;
    inputs.turnVelocityRadPerSec = encoderInputs.velocityRadPerSec;

    inputs.odometryTimestamps =
        timestampQueue.stream().mapToDouble((Double value) -> value).toArray();
    inputs.odometryDrivePositionsRad =
        drivePositionQueue.stream().mapToDouble((Double value) -> value).toArray();
    inputs.odometryTurnPositions =
        turnPositionQueue.stream()
            .map((Double value) -> Rotation2d.fromRadians(value))
            .toArray(Rotation2d[]::new);
    timestampQueue.clear();
    drivePositionQueue.clear();
    turnPositionQueue.clear();
  }

  @Override
  public void setDriveOpenLoop(double output) {
    driveIO.setOpenLoop(output);
  }

  @Override
  public void setTurnOpenLoop(double output) {
    turnIO.setOpenLoop(output);
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    driveIO.setVelocity(velocityRadPerSec);
  }

  @Override
  public void setTurnPosition(Rotation2d rotation) {
    turnIO.setPosition(rotation, encoderInputs.position);
  }

  @Override
  public void setDrivePID(double kP, double kI, double kD, double kS, double kV, double kA) {
    driveIO.setPID(kP, kI, kD, kS, kV, kA);
  }

  @Override
  public void setTurnPID(double kP, double kI, double kD, double kS, double kV, double kA) {
    turnIO.setPID(kP, kI, kD, kS, kV, kA);
  }
}
