// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Radians;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.PhoenixUtil;
import java.util.Arrays;
import org.ironmaple.simulation.drivesims.SwerveModuleSimulation;

/**
 * simulation module IO implementation. Extends ModuleIOTalonFX with MapleSim physics and TalonFX
 * hardware simulation so the same Phoenix 6 PID gains run inside the sim state as on real hardware.
 * Regulation (zeroed offsets/inversions, adjusted sim PID) is applied here so callers don't need to
 * pre-process constants. MapleSim provides sub-tick odometry via cached positions for
 * high-frequency pose estimation.
 */
@SuppressWarnings("unchecked")
public class ModuleIOTalonFXSim extends ModuleIOTalonFX {
  private final SwerveModuleSimulation moduleSimulation;

  // Live-tunable sim gains (NT "Tuning/Sim*"): edits re-apply Slot0 without relaunching;
  // wheel COF still needs one. kP=20+kD is stable with 250 Hz steer requests;
  // 50 Hz requests produced steer runaway (CD #502245).
  private static final LoggedTunableNumber simSteerKp =
      new LoggedTunableNumber("Tuning/SimSteer/kP", 20.0);
  private static final LoggedTunableNumber simSteerKd =
      new LoggedTunableNumber("Tuning/SimSteer/kD", 0.2);
  private static final LoggedTunableNumber simDriveKp =
      new LoggedTunableNumber("Tuning/SimDrive/kP", 0.3);
  private static final LoggedTunableNumber simDriveKs =
      new LoggedTunableNumber("Tuning/SimDrive/kS", 0.1);

  public ModuleIOTalonFXSim(
      SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
          constants,
      SwerveModuleSimulation moduleSimulation) {
    super(
        (SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>)
            PhoenixUtil.regulateModuleConstantForSimulation(constants));
    this.moduleSimulation = moduleSimulation;
    moduleSimulation.useDriveMotorController(new PhoenixUtil.TalonFXMotorControllerSim(driveTalon));
    moduleSimulation.useSteerMotorController(
        new PhoenixUtil.TalonFXMotorControllerWithRemoteCancoderSim(turnTalon, cancoder));

    // 250 Hz with timesync off avoids the runaway observed at 50 Hz (CD #502245).
    // CTRE requests mutate-and-return-this, so this configures the parent's own fields.
    super.positionTorqueCurrentRequest.withUpdateFreqHz(250.0).withUseTimesync(false);
    super.positionVoltageRequest.withUpdateFreqHz(250.0).withUseTimesync(false);
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    super.updateInputs(inputs);

    // Live-apply tunable SIM gains to this module's TalonFXs when they change on the dashboard.
    LoggedTunableNumber.ifChanged(
        hashCode(),
        () ->
            turnTalon
                .getConfigurator()
                .apply(
                    new com.ctre.phoenix6.configs.Slot0Configs()
                        .withKP(simSteerKp.get())
                        .withKD(simSteerKd.get())
                        .withStaticFeedforwardSign(
                            com.ctre.phoenix6.signals.StaticFeedforwardSignValue.UseClosedLoopSign),
                    0.1),
        simSteerKp,
        simSteerKd);
    LoggedTunableNumber.ifChanged(
        hashCode() + 1,
        () ->
            driveTalon
                .getConfigurator()
                .apply(
                    new com.ctre.phoenix6.configs.Slot0Configs()
                        .withKP(simDriveKp.get())
                        .withKS(simDriveKs.get())
                        .withKV(0.76140),
                    0.1),
        simDriveKp,
        simDriveKs);

    // force connected in simulation; no real hardware to check
    inputs.driveConnected = true;
    inputs.turnConnected = true;
    inputs.turnEncoderConnected = true;

    // replace odometry with MapleSim's sub-tick cached positions
    inputs.odometryTimestamps = PhoenixUtil.getSimulationOdometryTimeStamps();
    inputs.odometryDrivePositionsRad =
        Arrays.stream(moduleSimulation.getCachedDriveWheelFinalPositions())
            .mapToDouble(angle -> angle.in(Radians))
            .toArray();
    inputs.odometryTurnPositions = moduleSimulation.getCachedSteerAbsolutePositions();

    // pin instantaneous position fields to the last MapleSim sample so the Drive subsystem's
    // current-state view is always exactly consistent with the odometry history: no drift or
    // timing gap between the two.
    if (inputs.odometryDrivePositionsRad.length > 0) {
      inputs.drivePositionRad =
          inputs.odometryDrivePositionsRad[inputs.odometryDrivePositionsRad.length - 1];
    }
    if (inputs.odometryTurnPositions.length > 0) {
      var lastTurn = inputs.odometryTurnPositions[inputs.odometryTurnPositions.length - 1];
      inputs.turnPosition = lastTurn;
      inputs.turnAbsolutePosition = lastTurn;
    }
  }
}
