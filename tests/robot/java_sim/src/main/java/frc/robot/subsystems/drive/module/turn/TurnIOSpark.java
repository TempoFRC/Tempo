// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive.module.turn;

import static frc.robot.util.SparkUtil.*;

import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import frc.robot.subsystems.drive.constants.DriveConstants;
import frc.robot.subsystems.drive.constants.DriveConstants.DriveModuleConfig;
import frc.robot.subsystems.drive.module.turn.TurnIO.TurnIOInputs;
import java.util.function.DoubleSupplier;

public class TurnIOSpark implements TurnIO {
  private static final double minInputRad = -Math.PI;
  private static final double maxInputRad = Math.PI;

  private final DriveModuleConfig config;
  private final SparkBase spark;
  private final AbsoluteEncoder encoder;
  private final PIDController controller;
  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  public TurnIOSpark(DriveModuleConfig config) {
    this.config = config;
    requireVoltageOutput(config.turnClosedLoopOutput());

    spark = new SparkMax(config.turnMotorId(), MotorType.kBrushless);
    encoder = spark.getAbsoluteEncoder();

    var sparkConfig = new SparkMaxConfig();
    sparkConfig
        .inverted(config.turnMotorInverted())
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit((int) config.turnCurrentLimitAmps())
        .voltageCompensation(12.0);
    sparkConfig
        .absoluteEncoder
        .inverted(config.encoderInverted())
        .positionConversionFactor(Units.rotationsToRadians(1.0))
        .velocityConversionFactor(Units.rotationsToRadians(1.0) / 60.0)
        .averageDepth(2);
    sparkConfig
        .signals
        .absoluteEncoderPositionAlwaysOn(true)
        .absoluteEncoderPositionPeriodMs((int) (1000.0 / DriveConstants.odometryFrequency))
        .absoluteEncoderVelocityAlwaysOn(true)
        .absoluteEncoderVelocityPeriodMs(20)
        .appliedOutputPeriodMs(20)
        .busVoltagePeriodMs(20)
        .outputCurrentPeriodMs(20);
    tryUntilOk(
        spark,
        5,
        () ->
            spark.configure(
                sparkConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));

    controller =
        new PIDController(config.turnGains().kP, config.turnGains().kI, config.turnGains().kD);
    controller.enableContinuousInput(minInputRad, maxInputRad);
  }

  @Override
  public void updateInputs(TurnIOInputs inputs) {
    sparkStickyFault = false;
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
  public void setPosition(Rotation2d setpoint, Rotation2d currentPosition) {
    double outputVolts =
        controller.calculate(
            currentPosition.getRadians(), MathUtil.angleModulus(setpoint.getRadians()));
    double staticVolts = config.turnGains().kS * Math.signum(outputVolts);
    spark.setVoltage(MathUtil.clamp(outputVolts + staticVolts, -12.0, 12.0));
  }

  @Override
  public void setPID(double kP, double kI, double kD, double kS, double kV, double kA) {
    controller.setPID(kP, kI, kD);
  }

  public AbsoluteEncoder getEncoder() {
    return encoder;
  }

  public SparkBase getSpark() {
    return spark;
  }

  private static void requireVoltageOutput(ClosedLoopOutputType outputType) {
    if (outputType != ClosedLoopOutputType.Voltage) {
      throw new IllegalArgumentException("TurnIOSpark only supports voltage output");
    }
  }
}
