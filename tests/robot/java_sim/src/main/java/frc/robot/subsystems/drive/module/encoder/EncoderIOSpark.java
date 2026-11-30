// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive.module.encoder;

import static frc.robot.util.SparkUtil.*;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.spark.SparkBase;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.subsystems.drive.constants.DriveConstants.DriveModuleConfig;
import frc.robot.subsystems.drive.module.turn.TurnIO;
import frc.robot.subsystems.drive.module.turn.TurnIOSpark;

public class EncoderIOSpark implements EncoderIO {
  private final Rotation2d encoderOffset;
  private final SparkBase spark;
  private final AbsoluteEncoder encoder;
  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  public EncoderIOSpark(DriveModuleConfig config, TurnIO turnIO) {
    if (!(turnIO instanceof TurnIOSpark sparkTurnIO)) {
      throw new IllegalArgumentException("EncoderIOSpark requires a TurnIOSpark");
    }

    encoderOffset = Rotation2d.fromRotations(config.encoderOffsetRotations());
    spark = sparkTurnIO.getSpark();
    encoder = sparkTurnIO.getEncoder();
  }

  @Override
  public void updateInputs(EncoderIOInputs inputs) {
    sparkStickyFault = false;
    ifOk(
        spark,
        encoder::getPosition,
        (value) -> {
          inputs.absolutePosition = fromEncoderPosition(value);
          inputs.position = inputs.absolutePosition;
        });
    ifOk(spark, encoder::getVelocity, (value) -> inputs.velocityRadPerSec = value);
    inputs.connected = connectedDebounce.calculate(!sparkStickyFault);
  }

  @Override
  public Rotation2d getPosition() {
    return fromEncoderPosition(encoder.getPosition());
  }

  private Rotation2d fromEncoderPosition(double encoderPositionRad) {
    return Rotation2d.fromRadians(
        MathUtil.angleModulus(encoderPositionRad - encoderOffset.getRadians()));
  }
}
