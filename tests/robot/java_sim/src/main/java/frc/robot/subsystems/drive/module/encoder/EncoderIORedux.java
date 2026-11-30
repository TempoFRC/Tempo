// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive.module.encoder;

import com.reduxrobotics.sensors.canandmag.Canandmag;
import com.reduxrobotics.sensors.canandmag.CanandmagSettings;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import frc.robot.subsystems.drive.constants.DriveConstants;
import frc.robot.subsystems.drive.constants.DriveConstants.DriveModuleConfig;

public class EncoderIORedux implements EncoderIO {
  private static final String rioCanBus = "halcan";

  private final DriveModuleConfig config;
  private final Rotation2d encoderOffset;
  private final Canandmag encoder;
  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  public EncoderIORedux(DriveModuleConfig config) {
    this(config, rioCanBus);
  }

  public EncoderIORedux(DriveModuleConfig config, String bus) {
    this.config = config;
    encoderOffset = Rotation2d.fromRotations(config.encoderOffsetRotations());
    encoder = new Canandmag(config.encoderId(), bus);

    CanandmagSettings settings =
        new CanandmagSettings()
            .setPositionFramePeriod(1.0 / DriveConstants.odometryFrequency)
            .setVelocityFramePeriod(0.02)
            .setStatusFramePeriod(1.0);
    encoder.setSettings(settings, 0.25, 5);
    encoder.clearStickyFaults();
  }

  @Override
  public void updateInputs(EncoderIOInputs inputs) {
    inputs.connected = connectedDebounce.calculate(encoder.isConnected());
    inputs.absolutePosition = getPosition();
    inputs.position = inputs.absolutePosition;
    inputs.velocityRadPerSec = getVelocityRadPerSec();
  }

  @Override
  public Rotation2d getPosition() {
    double encoderRotations = encoder.getAbsPosition();
    if (config.encoderInverted()) {
      encoderRotations = -encoderRotations;
    }
    return Rotation2d.fromRadians(
        MathUtil.angleModulus(
            Units.rotationsToRadians(encoderRotations - encoderOffset.getRotations())));
  }

  private double getVelocityRadPerSec() {
    double encoderRotationsPerSec = encoder.getVelocity();
    if (config.encoderInverted()) {
      encoderRotationsPerSec = -encoderRotationsPerSec;
    }
    return Units.rotationsToRadians(encoderRotationsPerSec);
  }
}
