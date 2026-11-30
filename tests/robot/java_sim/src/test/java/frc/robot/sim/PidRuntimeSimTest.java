// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.Control;
import com.tempo.FollowerGains;
import com.tempo.PIDConstants;
import com.tempo.Tempo;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.ReplanningConfigs;
import com.tempo.internal.ComposerAccess;
import com.tempo.wpi.TempoCommand;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Consumer;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/**
 * follower gains reach route driving: configured, inherited by a leg, and live from suppliers that
 * change while a route runs.
 */
class PidRuntimeSimTest {
  private static final String[] TERMS = {"kPXy", "kIXy", "kDXy", "kPTheta", "kITheta", "kDTheta"};
  private static final FollowerGains ZERO = new FollowerGains(0, 0, 0, 0, 0, 0);
  private static final FollowerGains TUNED = new FollowerGains(3, 0, .1, 4, 0, .1);
  private static final Pose2d START = new Pose2d(6, 4.03, Rotation2d.kZero);
  private static SimSession sim;
  // what the live config's gain suppliers answer.
  private static final AtomicReference<FollowerGains> live = new AtomicReference<>();

  @BeforeAll
  static void setup() {
    sim = SimSession.get();
    SimHooks.pauseTiming();
  }

  @AfterAll
  static void shutdown() {
    sim.disable();
    SimHooks.resumeTiming();
  }

  private static void configure(FollowerGains gains) {
    Tempo.configure(
        sim.drive()
            .tempoConfig()
            .withPID(
                new PIDConstants(gains.kpXy(), gains.kiXy(), gains.kdXy()),
                new PIDConstants(gains.kpTheta(), gains.kiTheta(), gains.kdTheta())));
  }

  /** a live config whose gain suppliers start at {@code initial}. */
  private static void configureLive(FollowerGains initial) {
    live.set(initial);
    Tempo.configure(
        sim.drive()
            .tempoConfig()
            .withTunablePID(() -> live.get().translation(), () -> live.get().rotation()));
  }

  private static void publish(FollowerGains gains) {
    live.set(gains);
  }

  private static Composer path(FollowerGains override) {
    Composer path =
        Composer.startAt(new Pose2d(6, 4.03, new Rotation2d(0)))
            .resetOdometry(false)
            .originAlliance(Alliance.BLUE)
            .limits(new TrajectoryConstraints(1.5, 1, 5, 0, 0))
            .to(9.5, 4.03)
                .control(Control.standard())
                .replanning(ReplanningConfigs.off());
    return override == null ? path : path.gains(override);
  }

  private static final class Run {
    final AtomicReference<Pose2d> feedback = new AtomicReference<>(START);
    final List<double[]> outputs = new ArrayList<>();
    final Command command;

    Run(FollowerGains legGains, boolean warm) {
      Consumer<ChassisSpeeds> output =
          speeds -> {
            outputs.add(
                new double[] {
                  speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, speeds.omegaRadiansPerSecond
                });
            sim.drive().runVelocityRaw(speeds);
          };
      Composer route = path(legGains);
      if (warm) {
        route.resetOdometry(true);
      }
      TempoCommand auto =
          new TempoCommand(
              sim.drive(),
              feedback::get,
              ignored -> {},
              output,
              () -> ComposerAccess.newRuntime(route));
      if (warm) {
        auto.warmup();
      }
      command = auto;
    }

    List<double[]> run(FollowerGains edit) {
      sim.disable();
      sim.teleport(START);
      feedback.set(START);
      outputs.clear();
      sim.enableAutonomous();
      CommandScheduler.getInstance().schedule(command);
      try {
        for (int tick = 0; tick < 45; tick++) {
          double t = tick * .02;
          feedback.set(new Pose2d(6 + .1 * t, 4.13 + .015 * t, new Rotation2d(.1 + .02 * t)));
          if (edit != null && tick == 20) {
            publish(edit);
          }
          sim.tick();
          assertTrue(command.isScheduled(), "Command must remain driving during the measurement");
        }
        assertEquals(45, outputs.size());
        for (double[] output : outputs) {
          for (double component : output) {
            assertTrue(Double.isFinite(component));
          }
        }
        return new ArrayList<>(outputs);
      } finally {
        sim.disable();
      }
    }
  }

  private static double difference(List<double[]> a, List<double[]> b, int from, int to) {
    double delta = 0;
    for (int i = from; i < to; i++) {
      for (int axis = 0; axis < 3; axis++) {
        delta = Math.max(delta, Math.abs(a.get(i)[axis] - b.get(i)[axis]));
      }
    }
    return delta;
  }

  @Test
  void configuredAndInheritedGainsReachEveryPidTerm() {
    configure(ZERO);
    List<double[]> baseline = new Run(null, false).run(null);
    assertTrue(baseline.stream().anyMatch(v -> Math.abs(v[0]) > .1));
    for (int term = 0; term < TERMS.length; term++) {
      double[] values = new double[6];
      values[term] = new double[] {2, 1, .15, 2, 1, .15}[term];
      FollowerGains gains =
          new FollowerGains(values[0], values[1], values[2], values[3], values[4], values[5]);
      configure(gains);
      List<double[]> configured = new Run(null, false).run(null);
      configure(ZERO);
      List<double[]> inherited = new Run(gains, false).run(null);
      assertTrue(difference(baseline, configured, 1, 45) > 1e-5, "Configured " + TERMS[term]);
      assertEquals(0, difference(configured, inherited, 0, 45), 1e-6, "Inherited " + TERMS[term]);
    }
  }

  @Test
  void liveEditsReachRouteDriving() {
    configureLive(ZERO);
    List<double[]> baseline = new Run(null, false).run(null);
    for (int term = 0; term < TERMS.length; term++) {
      double[] values = new double[6];
      values[term] = new double[] {2, 1, .15, 2, 1, .15}[term];
      FollowerGains gains =
          new FollowerGains(values[0], values[1], values[2], values[3], values[4], values[5]);
      configureLive(ZERO);
      List<double[]> live = new Run(null, false).run(gains);
      assertEquals(0, difference(baseline, live, 0, 20), 1e-6);
      assertTrue(difference(baseline, live, 31, 45) > 1e-5, "Live " + TERMS[term]);
    }
  }

  @Test
  void liveGainsSurviveNewReusedAndWarmedCommands() {
    configure(TUNED);
    List<double[]> expected = new Run(null, false).run(null);
    configureLive(ZERO);
    Run reused = new Run(null, false);
    reused.run(TUNED);
    assertEquals(TUNED, Tempo.config().gains());
    assertEquals(0, difference(expected, reused.run(null), 0, 45), 1e-6, "Reused command");
    assertEquals(
        0, difference(expected, new Run(null, false).run(null), 0, 45), 1e-6, "New command");
    assertEquals(
        0, difference(expected, new Run(null, true).run(null), 0, 45), 1e-6, "Warmed command");
  }

  @Test
  void unchangedLiveGainsPreserveAuthoredGains() {
    configure(TUNED);
    List<double[]> expected = new Run(null, false).run(null);
    configureLive(ZERO);
    List<double[]> inherited = new Run(TUNED, true).run(null);
    assertEquals(0, difference(expected, inherited, 0, 45), 1e-6);
  }

  @Test
  void invalidLiveValuesPreserveLastValidGainsAcrossRestarts() {
    configure(TUNED);
    List<double[]> expected = new Run(null, false).run(null);
    configureLive(ZERO);
    new Run(null, false).run(TUNED);
    for (double bad :
        new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
      publish(new FollowerGains(bad, 0, .1, 4, 0, .1));
      List<double[]> restarted = new Run(null, true).run(null);
      assertEquals(0, difference(expected, restarted, 0, 45), 1e-6);
    }
  }
}
