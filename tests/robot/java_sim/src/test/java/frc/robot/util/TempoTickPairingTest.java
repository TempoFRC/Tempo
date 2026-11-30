// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * the tracking monitor compares Tempo's setpoint with the drive command of the same tick, however
 * late Tempo's telemetry thread publishes it. The simulation publishes on the loop and cannot show
 * this, so the publication here stands in for a helper thread that lags the loop.
 */
public class TempoTickPairingTest {
  private static final double DT = 0.02;

  private NetworkTableInstance nt;
  private DoublePublisher tickTime;
  private StructPublisher<ChassisSpeeds> setpoint;
  private StructPublisher<Pose2d> target;
  private StructArrayPublisher<Pose2d> path;

  @BeforeEach
  void setUp() {
    nt = NetworkTableInstance.create();
    tickTime = nt.getDoubleTopic("Tempo/TickTime").publish();
    setpoint = nt.getStructTopic("Tempo/Setpoint", ChassisSpeeds.struct).publish();
    target = nt.getStructTopic("Tempo/TargetPose", Pose2d.struct).publish();
    path = nt.getStructArrayTopic("Tempo/PlannedPath", Pose2d.struct).publish();
  }

  @AfterEach
  void tearDown() {
    nt.close();
  }

  /** the command Tempo's tick {@code k} asks for. */
  private static ChassisSpeeds command(int k) {
    return new ChassisSpeeds(0.5 + 0.01 * k, 0.0, 0.0);
  }

  /** the reference pose of tick {@code k}. */
  private static Pose2d reference(int k) {
    return new Pose2d(1.0 + 0.02 * k, 2.0, Rotation2d.kZero);
  }

  /** publish tick {@code k}'s topics together, the polyline first, at one timestamp. */
  private void publish(int k, double tickTimeS) {
    long stamp = 1_000L * (k + 1);
    path.set(new Pose2d[] {reference(0), reference(400)}, stamp);
    setpoint.set(command(k), stamp);
    target.set(reference(k), stamp);
    tickTime.set(tickTimeS, stamp);
  }

  @Test
  void aLaggingPublisherIsComparedWithTheCommandOfItsOwnTick() {
    TempoTickPairing pairing = new TempoTickPairing(nt, 50);
    // each loop: the monitor runs, then Tempo's tick k commands the drive; the helper publishes a
    // tick only `lag` loops later.
    int lag = 8;
    ChassisSpeeds driveHolds = new ChassisSpeeds();
    double[] tickTimes = new double[300];
    int paired = 0;
    double naiveWorst = 0.0;
    for (int k = 0; k < 300; k++) {
      double monitorS = 100.0 + DT * k;
      if (k - lag >= 0) {
        publish(k - lag, tickTimes[k - lag]);
      }
      pairing.record(new TempoTickPairing.Loop(monitorS, reference(k), driveHolds));
      TempoTickPairing.Sample sample = pairing.latest();
      if (sample != null) {
        // what comparing the newest setpoint with this loop's command would report
        naiveWorst =
            Math.max(
                naiveWorst,
                Math.abs(sample.setpoint().vxMetersPerSecond - driveHolds.vxMetersPerSecond));
        TempoTickPairing.Loop tick = pairing.pair(sample.tickTimeS());
        if (tick != null) {
          paired++;
          assertEquals(
              sample.setpoint().vxMetersPerSecond,
              tick.commanded().vxMetersPerSecond,
              0.0,
              "tick at " + sample.tickTimeS() + " compared with another tick's command");
        }
      }
      // Tempo's tick, after the monitor in the same loop
      tickTimes[k] = monitorS + 0.004;
      driveHolds = command(k);
    }
    assertTrue(paired > 250, "only " + paired + " ticks were compared");
    // the monitor warns past 0.05 m/s: a comparison with this loop's command would have.
    assertTrue(naiveWorst > 0.05, "the lag never separated a setpoint from its own command");
  }

  @Test
  void aTickIsComparedOnceAndOneOutsideTheLoopsHeldIsNot() {
    TempoTickPairing pairing = new TempoTickPairing(nt, 5);
    for (int k = 0; k < 10; k++) {
      pairing.record(new TempoTickPairing.Loop(100.0 + DT * k, reference(k), command(k)));
    }
    assertNull(pairing.pair(100.0 + DT * 2 + 0.004), "a tick older than the loops held paired");
    assertNotNull(pairing.pair(100.0 + DT * 7 + 0.004));
    assertNull(pairing.pair(100.0 + DT * 7 + 0.004), "a tick was compared twice");
  }

  @Test
  void aTickWhoseTopicsDisagreeIsNotRead() {
    TempoTickPairing pairing = new TempoTickPairing(nt, 5);
    assertNull(pairing.latest(), "a tick was read before Tempo published one");
    publish(0, 100.004);
    assertNotNull(pairing.latest());
    // the helper has published the next tick's setpoint, but not yet its tick time
    setpoint.set(command(1), 5_000L);
    assertNull(pairing.latest(), "a setpoint was read under another tick's time");
  }
}
