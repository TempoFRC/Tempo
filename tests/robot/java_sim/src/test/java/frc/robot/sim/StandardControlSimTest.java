// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.PIDConstants;
import com.tempo.Tempo;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.ReplanningConfigs;
import com.tempo.wpi.Setlist;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.Random;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.Supplier;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

@Tag("fidelity")
class StandardControlSimTest {
  private static SimSession sim;
  private static final Pose2d START = new Pose2d(6.5, 2.0, Rotation2d.kZero);
  private static final Pose2d END = new Pose2d(9.5, 5.0, Rotation2d.kZero);

  @BeforeAll
  static void setup() {
    sim = SimSession.get();
    SimHooks.pauseTiming();
  }

  @AfterAll
  static void shutdown() {
    sim.disable();
    Setlist.configure(
        sim.drive(), sim.drive()::getPose, sim.drive()::setPose, sim.drive()::runVelocityRaw);
    SimHooks.resumeTiming();
  }

  @Test
  void standardTrackingAcrossNoiseOutputLimitsAndGainSets() {
    for (int repeat = 0; repeat < 3; repeat++) {
      for (int tune = 0; tune < 3; tune++) {
        for (int disturbance = 0; disturbance < 4; disturbance++) {
          runCase(repeat, tune, disturbance, false);
        }
      }
    }
  }

  @Test
  void standardTurningWithIntegralDisabled() {
    for (int repeat = 0; repeat < 3; repeat++) {
      for (int tune : new int[] {0, 2, 3}) {
        for (int disturbance = 0; disturbance < 4; disturbance++) {
          runCase(repeat, tune, disturbance, true);
        }
      }
    }
  }

  private static void runCase(int repeat, int tune, int disturbance, boolean turning) {
    sim.disable();
    sim.coast(0.5);
    sim.teleport(START);
    sim.coast(0.2);
    sim.teleport(START);
    double integral = tune == 1 ? 1.0 : 0.0;
    double derivative = tune == 3 ? 0.0 : tune == 2 ? 0.4 : 0.1;
    Tempo.configure(
        sim.drive()
            .tempoConfig()
            .withPID(
                new PIDConstants(3, integral, derivative),
                new PIDConstants(4, integral, derivative)));
    AtomicInteger tick = new AtomicInteger();
    Random noise = new Random(203 + repeat);
    Supplier<Pose2d> feedback =
        () -> {
          Pose2d truth = sim.container().driveSimulation().simulation.getSimulatedDriveTrainPose();
          if (disturbance != 1) {
            return truth;
          }
          return new Pose2d(
              truth.getX() + noise.nextGaussian() * 0.01,
              truth.getY() + noise.nextGaussian() * 0.01,
              truth.getRotation().plus(new Rotation2d(noise.nextGaussian() * 0.006)));
        };
    double[] variation = {0};
    double[] previous = {0, 0};
    Setlist.configure(
        sim.drive(),
        feedback,
        sim.drive()::setPose,
        speeds -> {
          assertTrue(Double.isFinite(speeds.vxMetersPerSecond));
          assertTrue(Double.isFinite(speeds.vyMetersPerSecond));
          assertTrue(Double.isFinite(speeds.omegaRadiansPerSecond));
          variation[0] +=
              Math.hypot(
                  speeds.vxMetersPerSecond - previous[0], speeds.vyMetersPerSecond - previous[1]);
          previous[0] = speeds.vxMetersPerSecond;
          previous[1] = speeds.vyMetersPerSecond;
          boolean held = disturbance == 2 && tick.get() >= 20 && tick.get() < 95;
          sim.drive()
              .runVelocityRaw(
                  held
                      ? new ChassisSpeeds(
                          speeds.vxMetersPerSecond * 0.25,
                          speeds.vyMetersPerSecond * 0.25,
                          speeds.omegaRadiansPerSecond * 0.25)
                      : speeds);
        });
    Pose2d end = new Pose2d(END.getTranslation(), new Rotation2d(turning ? 2.8 : 0.0));
    Composer path =
        Composer.startAt(new Pose2d(START.getX(), START.getY(), new Rotation2d(0)))
            .resetOdometry(false)
            .originAlliance(Alliance.BLUE)
            .limits(new TrajectoryConstraints(2, 2, 3, 0, 0))
            .replanning(ReplanningConfigs.off());
    if (turning) {
      path.to(new Pose2d(9.0, 2.2, new Rotation2d(1.4))).to(end);
    } else {
      path.to(9.0, 2.2).to(END.getX(), END.getY());
    }
    Command command = path.command();
    double[] tracking = {0.0, 0.0};
    int[] samples = {0};
    sim.enableAutonomous();
    SimSession.RunResult result;
    try {
      result =
          sim.run(
              command,
              15,
              (index, pose) -> {
                tick.set(index + 1);
                var snapshot = sim.monitor().snapshot();
                if (index >= 25
                    && snapshot != null
                    && snapshot.expectedPose() != null
                    && snapshot.nearestPose() != null) {
                  tracking[0] +=
                      snapshot
                          .actualPose()
                          .getTranslation()
                          .getDistance(snapshot.expectedPose().getTranslation());
                  tracking[1] +=
                      snapshot
                          .actualPose()
                          .getTranslation()
                          .getDistance(snapshot.nearestPose().getTranslation());
                  samples[0]++;
                }
                if (disturbance == 3 && index == 55) {
                  sim.shove(0.1, 0.35);
                }
              });
    } finally {
      sim.disable();
    }
    Pose2d truth = sim.container().driveSimulation().simulation.getSimulatedDriveTrainPose();
    double error = truth.getTranslation().getDistance(end.getTranslation());
    double headingError = Math.abs(truth.getRotation().minus(end.getRotation()).getRadians());
    System.out.printf(
        java.util.Locale.ROOT,
        "[StandardControl] repeat=%d tune=%d disturbance=%d turning=%s finished=%s error_m=%.9f heading_error_rad=%.9f duration_s=%.3f variation=%.9f mean_position_m=%.9f mean_cross_m=%.9f latency_s=%.3f%n",
        repeat,
        tune,
        disturbance,
        turning,
        result.commandFinished(),
        error,
        headingError,
        result.ticksRun() * .02,
        variation[0],
        tracking[0] / Math.max(1, samples[0]),
        tracking[1] / Math.max(1, samples[0]),
        Tempo.config().followerLatencyS());
    assertTrue(result.commandFinished(), "Standard route exceeded the simulation timeout");
    assertTrue(error < 0.08, "Standard route did not reach its final pose: " + error);
    assertTrue(
        headingError < 0.1, "Standard route did not reach its final heading: " + headingError);
    assertTrue(samples[0] > 0, "Standard route did not publish tracking diagnostics");
  }
}
