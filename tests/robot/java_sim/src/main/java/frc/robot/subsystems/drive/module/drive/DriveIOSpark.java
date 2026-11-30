// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive.module.drive;

import static frc.robot.util.SparkUtil.*;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.util.Units;
import frc.robot.subsystems.drive.constants.DriveConstants;
import frc.robot.subsystems.drive.constants.DriveConstants.DriveModuleConfig;
import frc.robot.subsystems.drive.module.drive.DriveIO.DriveIOInputs;
import java.util.function.DoubleSupplier;

public class DriveIOSpark implements DriveIO {
  private final DriveModuleConfig config;
  private final SparkBase spark;
  private final RelativeEncoder encoder;
  private final SparkClosedLoopController controller;
  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  public DriveIOSpark(DriveModuleConfig config) {
    this.config = config;
    requireVoltageOutput(config.driveClosedLoopOutput());

    spark = new SparkFlex(config.driveMotorId(), MotorType.kBrushless);
    encoder = spark.getEncoder();
    controller = spark.getClosedLoopController();

    double positionFactor = Units.rotationsToRadians(1.0) / config.driveMotorGearRatio();
    double velocityFactor = positionFactor / 60.0;

    var sparkConfig = new SparkFlexConfig();
    sparkConfig
        .inverted(config.driveMotorInverted())
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit((int) config.slipCurrentAmps())
        .voltageCompensation(12.0);
    sparkConfig
        .encoder
        .positionConversionFactor(positionFactor)
        .velocityConversionFactor(velocityFactor)
        .uvwMeasurementPeriod(10)
        .uvwAverageDepth(2);
    sparkConfig
        .closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(config.driveGains().kP, config.driveGains().kI, config.driveGains().kD);
    sparkConfig
        .signals
        .primaryEncoderPositionAlwaysOn(true)
        .primaryEncoderPositionPeriodMs((int) (1000.0 / DriveConstants.odometryFrequency))
        .primaryEncoderVelocityAlwaysOn(true)
        .primaryEncoderVelocityPeriodMs(20)
        .appliedOutputPeriodMs(20)
        .busVoltagePeriodMs(20)
        .outputCurrentPeriodMs(20);
    tryUntilOk(
        spark,
        5,
        () ->
            spark.configure(
                sparkConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
    tryUntilOk(spark, 5, () -> encoder.setPosition(0.0));
  }

  @Override
  public void updateInputs(DriveIOInputs inputs) {
    sparkStickyFault = false;
    ifOk(spark, encoder::getPosition, (value) -> inputs.positionRad = value);
    ifOk(spark, encoder::getVelocity, (value) -> inputs.velocityRadPerSec = value);
    ifOk(
        spark,
        new DoubleSupplier[] {spark::getAppliedOutput, spark::getBusVoltage},
        (values) -> inputs.appliedVolts = values[0] * values[1]);
    ifOk(spark, spark::getOutputCurrent, (value) -> inputs.currentAmps = value);
    inputs.connected = connectedDebounce.calculate(!sparkStickyFault);
  }

  @Override
  public void setOpenLoop(double outputVolts) {
    spark.setVoltage(outputVolts);
  }

  @Override
  public void setVelocity(double velocityRadPerSec) {
    Slot0Configs gains = config.driveGains();
    double ffVolts = gains.kS * Math.signum(velocityRadPerSec) + gains.kV * velocityRadPerSec;
    controller.setSetpoint(
        velocityRadPerSec,
        ControlType.kVelocity,
        ClosedLoopSlot.kSlot0,
        ffVolts,
        ArbFFUnits.kVoltage);
  }

  @Override
  public double getPositionRad() {
    return encoder.getPosition();
  }

  private static void requireVoltageOutput(ClosedLoopOutputType outputType) {
    if (outputType != ClosedLoopOutputType.Voltage) {
      throw new IllegalArgumentException("DriveIOSpark only supports voltage output");
    }
  }
}
