// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive.module.turn;

import static frc.robot.util.PhoenixUtil.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.subsystems.drive.constants.DriveConstants;
import frc.robot.subsystems.drive.constants.DriveConstants.DriveModuleConfig;
import frc.robot.subsystems.drive.module.turn.TurnIO.TurnIOInputs;

public class TurnIOTalonFX implements TurnIO {
  private static final double minInputRad = -Math.PI;
  private static final double maxInputRad = Math.PI;

  private final DriveModuleConfig config;
  private final TalonFX talon;
  private final VoltageOut voltageRequest = new VoltageOut(0.0);
  private final PIDController controller;
  private final StatusSignal<Voltage> appliedVolts;
  private final StatusSignal<Current> current;
  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  public TurnIOTalonFX(DriveModuleConfig config) {
    this.config = config;
    requireVoltageOutput(config.turnClosedLoopOutput());

    talon = new TalonFX(config.turnMotorId(), DriveConstants.canBus);
    var talonConfig = new TalonFXConfiguration();
    talonConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    talonConfig.CurrentLimits.StatorCurrentLimit = config.turnCurrentLimitAmps();
    talonConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    talonConfig.MotorOutput.Inverted =
        config.turnMotorInverted()
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    tryUntilOk(5, () -> talon.getConfigurator().apply(talonConfig, 0.25));

    controller =
        new PIDController(config.turnGains().kP, config.turnGains().kI, config.turnGains().kD);
    controller.enableContinuousInput(minInputRad, maxInputRad);

    appliedVolts = talon.getMotorVoltage();
    current = talon.getStatorCurrent();
    BaseStatusSignal.setUpdateFrequencyForAll(50.0, appliedVolts, current);
    ParentDevice.optimizeBusUtilizationForAll(talon);
  }

  @Override
  public void updateInputs(TurnIOInputs inputs) {
    var status = BaseStatusSignal.refreshAll(appliedVolts, current);
    inputs.connected = connectedDebounce.calculate(status.isOK());
    inputs.appliedVolts = appliedVolts.getValueAsDouble();
    inputs.currentAmps = current.getValueAsDouble();
  }

  @Override
  public void setOpenLoop(double outputVolts) {
    talon.setControl(voltageRequest.withOutput(outputVolts));
  }

  @Override
  public void setPosition(Rotation2d setpoint, Rotation2d currentPosition) {
    double outputVolts =
        controller.calculate(
            currentPosition.getRadians(), MathUtil.angleModulus(setpoint.getRadians()));
    double staticVolts = config.turnGains().kS * Math.signum(outputVolts);
    talon.setControl(
        voltageRequest.withOutput(MathUtil.clamp(outputVolts + staticVolts, -12.0, 12.0)));
  }

  @Override
  public void setPID(double kP, double kI, double kD, double kS, double kV, double kA) {
    controller.setPID(kP, kI, kD);
  }

  private static void requireVoltageOutput(ClosedLoopOutputType outputType) {
    if (outputType != ClosedLoopOutputType.Voltage) {
      throw new IllegalArgumentException("TurnIOTalonFX only supports voltage output");
    }
  }
}
