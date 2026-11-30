// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.generated.TunerConstants;
import frc.robot.util.PhoenixUtil;
import java.util.Arrays;
import org.ironmaple.simulation.drivesims.SwerveModuleSimulation;
import org.ironmaple.simulation.motorsims.SimulatedMotorController;

/**
 * SIMBOT module IO: maple-sim physics with the drive/steer loops closed ROBOT-SIDE (WPILib
 * PIDControllers + maple-sim's generic voltage controllers), the standard AdvantageKit maple-sim
 * template pattern.
 *
 * <p>this does not run the Phoenix TalonFX device simulation in the loop. Phoenix 6's simulated
 * devices are paced by wall-clock native threads: whenever the robot loop runs faster than real
 * time (headless sim tests) or overruns its 20 ms budget (planning ticks in the GUI), the device
 * model's sensor ingestion starves and the "closed loop" acts on frozen feedback, degrading steer
 * control to an open-loop voltage proportional to the commanded angle (measured directly: see
 * SteerStepResponseTest, 2026-07-01). Robot-side loops are deterministic in sim time and immune to
 * loop pacing, in the GUI and in headless tests alike.
 */
public class ModuleIOMapleSim implements ModuleIO {
  // Steer: proportional on mechanism angle with continuous input, the AK maple-sim template's
  // battle-tested sim gain (volts per radian). maple-sim's 0.5 V steer friction leaves a
  // ~0.5/8 rad (~3.6 deg) stiction deadband; raise kP or add a signed kS if that ever matters.
  private static final double TURN_KP = 8.0;
  private static final double TURN_KD = 0.0;
  // Drive: feedforward-dominated velocity control (like the real robot). kV derived from the
  // robot's true free speed at 12 V so it matches TunerConstants instead of a magic number.
  private static final double DRIVE_KP = 0.05;
  private static final double DRIVE_KS = 0.0;
  private static final double DRIVE_KV =
      12.0
          / (TunerConstants.kSpeedAt12Volts.in(edu.wpi.first.units.Units.MetersPerSecond)
              / TunerConstants.FrontLeft.WheelRadius);

  private final SwerveModuleSimulation moduleSimulation;
  private final SimPlantConfig plantConfig;
  private final SimulatedMotorController.GenericMotorController driveMotor;
  private final SimulatedMotorController.GenericMotorController turnMotor;

  private boolean driveClosedLoop = false;
  private boolean turnClosedLoop = false;
  private final PIDController driveController = new PIDController(DRIVE_KP, 0, 0);
  private final PIDController turnController = new PIDController(TURN_KP, 0, TURN_KD);
  private double driveFFVolts = 0.0;
  private double driveRequestedVolts = 0.0;
  private double driveAppliedVolts = 0.0;
  private double turnRequestedVolts = 0.0;
  private double turnAppliedVolts = 0.0;

  public ModuleIOMapleSim(SwerveModuleSimulation moduleSimulation) {
    this(moduleSimulation, SimPlantConfig.current());
  }

  public ModuleIOMapleSim(SwerveModuleSimulation moduleSimulation, SimPlantConfig plantConfig) {
    if (moduleSimulation == null || plantConfig == null) {
      throw new IllegalArgumentException("module simulation and plant config are required");
    }
    this.moduleSimulation = moduleSimulation;
    this.plantConfig = plantConfig;
    this.driveMotor =
        moduleSimulation.useGenericMotorControllerForDrive().withCurrentLimit(Amps.of(60.0));
    this.turnMotor =
        moduleSimulation.useGenericControllerForSteer().withCurrentLimit(Amps.of(20.0));
    turnController.enableContinuousInput(-Math.PI, Math.PI);
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    // close the loops here (50 Hz, deterministic in sim time), then hand maple-sim the voltage.
    if (driveClosedLoop) {
      driveRequestedVolts =
          driveFFVolts
              + driveController.calculate(
                  moduleSimulation.getDriveWheelFinalSpeed().in(RadiansPerSecond));
    } else {
      driveController.reset();
    }
    if (turnClosedLoop) {
      turnRequestedVolts =
          turnController.calculate(moduleSimulation.getSteerAbsoluteFacing().getRadians());
    } else {
      turnController.reset();
    }
    driveAppliedVolts = plantConfig.clampRequestedVoltage(driveRequestedVolts);
    turnAppliedVolts = plantConfig.clampRequestedVoltage(turnRequestedVolts);
    driveMotor.requestVoltage(Volts.of(driveAppliedVolts));
    turnMotor.requestVoltage(Volts.of(turnAppliedVolts));

    inputs.driveConnected = true;
    inputs.drivePositionRad =
        moduleSimulation.getDriveWheelFinalPosition().in(edu.wpi.first.units.Units.Radians);
    inputs.driveVelocityRadPerSec = moduleSimulation.getDriveWheelFinalSpeed().in(RadiansPerSecond);
    inputs.driveAppliedVolts = driveAppliedVolts;
    inputs.driveCurrentAmps = Math.abs(moduleSimulation.getDriveMotorStatorCurrent().in(Amps));

    inputs.turnConnected = true;
    inputs.turnEncoderConnected = true;
    inputs.turnAbsolutePosition = moduleSimulation.getSteerAbsoluteFacing();
    inputs.turnPosition = moduleSimulation.getSteerAbsoluteFacing();
    inputs.turnVelocityRadPerSec =
        moduleSimulation.getSteerAbsoluteEncoderSpeed().in(RadiansPerSecond);
    inputs.turnAppliedVolts = turnAppliedVolts;
    inputs.turnCurrentAmps = Math.abs(moduleSimulation.getSteerMotorStatorCurrent().in(Amps));

    // High-frequency odometry from maple-sim's sub-tick cached samples (as before).
    inputs.odometryTimestamps = PhoenixUtil.getSimulationOdometryTimeStamps();
    inputs.odometryDrivePositionsRad =
        Arrays.stream(moduleSimulation.getCachedDriveWheelFinalPositions())
            .mapToDouble(angle -> angle.in(edu.wpi.first.units.Units.Radians))
            .toArray();
    inputs.odometryTurnPositions = moduleSimulation.getCachedSteerAbsolutePositions();
  }

  @Override
  public void setDriveOpenLoop(double output) {
    driveClosedLoop = false;
    driveRequestedVolts = output;
  }

  @Override
  public void setTurnOpenLoop(double output) {
    turnClosedLoop = false;
    turnRequestedVolts = output;
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    driveClosedLoop = true;
    driveFFVolts = DRIVE_KS * Math.signum(velocityRadPerSec) + DRIVE_KV * velocityRadPerSec;
    driveController.setSetpoint(velocityRadPerSec);
  }

  @Override
  public void setTurnPosition(Rotation2d rotation) {
    turnClosedLoop = true;
    turnController.setSetpoint(rotation.getRadians());
  }

  /** requested/applied electrical facts for evaluation without a second hardware poll. */
  public VoltageSnapshot voltageSnapshot() {
    return new VoltageSnapshot(
        driveRequestedVolts, driveAppliedVolts, turnRequestedVolts, turnAppliedVolts);
  }

  public record VoltageSnapshot(
      double driveRequestedVolts,
      double driveAppliedVolts,
      double turnRequestedVolts,
      double turnAppliedVolts) {}
}
