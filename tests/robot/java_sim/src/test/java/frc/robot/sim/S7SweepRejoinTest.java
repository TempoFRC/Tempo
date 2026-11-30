// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Composer;
import com.tempo.wpi.Pose;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.sim.ValidationHarness.ValidationResult;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

/**
 * S7: a route shaped to sweep over three points, shoved 1.2 m sideways partway along. The replan
 * gets back onto the planned sweep ahead of the robot and follows it, so the robot still passes
 * over every sweep point it had not reached, without contact, and completes.
 */
@Tag("fidelity")
class S7SweepRejoinTest extends SimScenario {
  private static final Translation2d[] SWEEP = {
    new Translation2d(2.90, 2.00), new Translation2d(2.00, 3.00), new Translation2d(2.90, 4.00)
  };
  private static final Translation2d END = new Translation2d(2.00, 5.00);

  /** how close the robot passes over a sweep point after the shove. */
  private static final double PASS_MAX_M = 0.15;

  @Test
  void s7SweepRejoin() {
    Composer sweep =
        Composer.startAt(Pose.at(2.00, 0.90))
            .resetOdometry(true)
            .limits(new com.tempo.TrajectoryConstraints(3.0, 3.0, 5.0, 0.0, 0.0));
    for (Translation2d point : SWEEP) {
      sweep = sweep.to(point.getX(), point.getY());
    }
    sweep = sweep.to(END.getX(), END.getY());

    List<Pose2d> truth = new ArrayList<>();
    ValidationResult r =
        ValidationHarness.run(
            container,
            path("s7SweepRejoin", sweep),
            new Pose2d(2.00, 0.90, Rotation2d.kZero),
            new Pose2d(END, Rotation2d.kZero),
            30.0,
            new ValidationHarness.Shove(1.5, -1.2, 0.0),
            VISION_HZ,
            snapshot -> truth.add(snapshot.truthPose()));
    System.out.println("[SimValidation] " + r.row("S7 sweep rejoin"));
    assertTrue(r.completed(), "S7 did not complete after the shove: " + r);
    assertTrue(
        r.maxTrackingErrorM() > 0.6,
        "S7 shove did not register as a tracking spike (was the kick applied?): " + r);
    int shoveTick = (int) Math.round(1.5 / 0.02);
    Translation2d shovedAt = truth.get(Math.min(shoveTick, truth.size() - 1)).getTranslation();
    for (int i = 0; i < SWEEP.length; i++) {
      Translation2d point = SWEEP[i];
      // a sweep point the robot had passed before the shove is not owed again
      boolean ahead = point.getY() > shovedAt.getY() + 0.3;
      if (!ahead) {
        continue;
      }
      double miss = Double.POSITIVE_INFINITY;
      for (Pose2d pose : truth.subList(Math.min(shoveTick, truth.size()), truth.size())) {
        miss = Math.min(miss, pose.getTranslation().getDistance(point));
      }
      System.out.printf("[S7] sweep point %d %s missed by %.3f m%n", i, point, miss);
      assertTrue(miss < PASS_MAX_M, "S7 passed " + miss + " m from sweep point " + point);
    }
    assertEquals(
        0,
        container.trackingMonitor().contactEvents(),
        "S7 recorded field-element contact on its way back onto the sweep");
  }
}
