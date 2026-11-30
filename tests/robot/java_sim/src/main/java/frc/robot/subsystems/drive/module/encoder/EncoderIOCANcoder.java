// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive.module.encoder;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.subsystems.drive.constants.DriveConstants;
import frc.robot.subsystems.drive.constants.DriveConstants.DriveModuleConfig;

public class EncoderIOCANcoder implements EncoderIO {
  private final CANcoder cancoder;
  private final StatusSignal<Angle> absolutePosition;
  private final StatusSignal<AngularVelocity> velocity;
  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  public EncoderIOCANcoder(DriveModuleConfig config) {
    cancoder = new CANcoder(config.encoderId(), DriveConstants.canBus);

    var cancoderConfig = new CANcoderConfiguration();
    cancoderConfig.MagnetSensor.MagnetOffset = config.encoderOffsetRotations();
    cancoderConfig.MagnetSensor.SensorDirection =
        config.encoderInverted()
            ? SensorDirectionValue.Clockwise_Positive
            : SensorDirectionValue.CounterClockwise_Positive;
    cancoder.getConfigurator().apply(cancoderConfig);

    absolutePosition = cancoder.getAbsolutePosition();
    velocity = cancoder.getVelocity();
    BaseStatusSignal.setUpdateFrequencyForAll(DriveConstants.odometryFrequency, absolutePosition);
    BaseStatusSignal.setUpdateFrequencyForAll(50.0, velocity);
    ParentDevice.optimizeBusUtilizationForAll(cancoder);
  }

  @Override
  public void updateInputs(EncoderIOInputs inputs) {
    var status = BaseStatusSignal.refreshAll(absolutePosition, velocity);
    inputs.connected = connectedDebounce.calculate(status.isOK());
    inputs.absolutePosition = getPosition();
    inputs.position = inputs.absolutePosition;
    inputs.velocityRadPerSec = Units.rotationsToRadians(velocity.getValueAsDouble());
  }

  @Override
  public Rotation2d getPosition() {
    return Rotation2d.fromRotations(absolutePosition.getValueAsDouble());
  }
}
