// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.auto.tempo.TempoRoutines;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.geometry.AllianceFlipUtil;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

/**
 * Control-path contracts verified in the 2026-08-08 hardware audit.
 *
 * <ul>
 *   <li>the state-based speed multiplier still scales teleop commands (0.7x while the robot is
 *       "busy") but {@code runVelocityRaw}, the path-follower entry point, is never scaled.
 *   <li>end to end: a Tempo auto driven while the intake is busy commands the modules with exactly
 *       what Tempo asked for, tick for tick ({@code TempoDiag/CommandPath} mismatch stays zero).
 *   <li>the gyro-reset heading is alliance-aware: "facing away from my driver station" is 0 for
 *       blue, PI for red in the blue-origin field frame.
 * </ul>
 */
public class ControlPathPinsTest {

  private final SimSession sim = SimSession.get();

  @AfterEach
  void cleanup() {
    sim.forceSuperstructure(null);
    sim.forceIntake(null);
    sim.setAllianceStation(AllianceStationID.Blue1);
    sim.disable();
  }

  @Test
  void multiplierScalesTeleopCallsButNeverRaw() {
    Drive drive = sim.drive();
    sim.enableTeleop();
    sim.forceSuperstructure(RobotState.SuperstructureActivity.SHOOTING);
    sim.coast(0.2); // let Drive.periodic evaluate the busy state

    assertEquals(
        0.7,
        drive.getSpeedMultiplier(),
        1e-9,
        "SHOOTING should put the TELEOP goal into DRIVING_REDUCED (0.7)");

    drive.runVelocity(new ChassisSpeeds(2.0, -1.0, 1.5));
    ChassisSpeeds scaled = drive.getCommandedChassisSpeeds();
    assertEquals(1.4, scaled.vxMetersPerSecond, 1e-9, "teleop vx must scale by the multiplier");
    assertEquals(-0.7, scaled.vyMetersPerSecond, 1e-9, "teleop vy must scale by the multiplier");
    assertEquals(
        1.5, scaled.omegaRadiansPerSecond, 1e-9, "teleop omega is not scaled by the multiplier");

    drive.runVelocityRaw(new ChassisSpeeds(2.0, -1.0, 1.5));
    ChassisSpeeds raw = drive.getCommandedChassisSpeeds();
    assertEquals(2.0, raw.vxMetersPerSecond, 1e-9, "raw path must not apply the multiplier");
    assertEquals(-1.0, raw.vyMetersPerSecond, 1e-9, "raw path must not apply the multiplier");
    assertEquals(1.5, raw.omegaRadiansPerSecond, 1e-9);
  }

  /**
   * runs a Tempo routine through Setlist while the intake reports INTAKING, which selects the 0.7x
   * teleop multiplier. On every settled tick, the drive's module command must equal Tempo's
   * request. Routing the follower through {@code runVelocity} violates this contract.
   */
  @Tag("fidelity")
  @Test
  void tempoAutoIsNeverRescaledWhileRobotIsBusy() {
    Command leave =
        new TempoRoutines(
                sim.container().drive(), sim.container().intake(), sim.container().superstructure())
            .routines()
            .get("Half: Straight Sprint");

    sim.teleport(new Pose2d(1.75, 4.03, Rotation2d.kZero));
    sim.forceIntake(RobotState.IntakeActivity.INTAKING);
    SimSession.RunResult result = sim.runAuto(leave, 12.0);

    assertTrue(
        result.travelledM() > 1.0,
        String.format(
            "Straight Sprint barely moved (%.2f m); harness problem", result.travelledM()));
    assertTrue(
        sim.monitor().maxCommandPathMismatch() < 1e-6,
        String.format(
            "drive command diverged from Tempo's request by up to %.3f m/s while busy; something"
                + " (the speed multiplier?) is rescaling the follower output again",
            sim.monitor().maxCommandPathMismatch()));
  }

  @Test
  void gyroResetHeadingIsAllianceAware() {
    sim.setAllianceStation(AllianceStationID.Blue1);
    sim.coast(0.04);
    assertEquals(
        0.0,
        AllianceFlipUtil.apply(Rotation2d.kZero).getRadians(),
        1e-9,
        "blue: away-from-station is field heading 0");

    sim.setAllianceStation(AllianceStationID.Red1);
    sim.coast(0.04);
    assertEquals(
        Math.PI,
        Math.abs(AllianceFlipUtil.apply(Rotation2d.kZero).getRadians()),
        1e-9,
        "red: away-from-station is field heading PI; plain kZero would be 180 deg wrong");
  }
}
