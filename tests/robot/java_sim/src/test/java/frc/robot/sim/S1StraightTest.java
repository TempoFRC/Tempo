// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Composer;
import com.tempo.wpi.Pose;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.sim.ValidationHarness.ValidationResult;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

/** S1: clean straight-line tracking baseline (straightLine). Vision off. Asserts thresholds. */
@Tag("fidelity")
class S1StraightTest extends SimScenario {
  // thresholds from docs/contributing/simValidation.md: worst observed over 12 fresh-JVM runs,
  // times 1.4, rounded up.
  // calibration uses docs/contributing/simValidation.md's 2026-07-03 closed-loop ModuleIOMapleSim
  // dataset.
  // the 2026-06-14 dataset used open-loop steering, with different plant dynamics.
  private static final double TRACK_MAX =
      0.03; // from docs/contributing/simValidation.md: worst observed 0.019 x 1.4
  private static final double DRIFT_MAX =
      0.13; // from docs/contributing/simValidation.md: worst observed 0.091 x 1.4
  // the final position from the 2026-10-09 runs with the follower's 8 and 6 default gains, which
  // reach the arrival tolerance with the robot still slowing: worst observed 0.023 x 1.4
  private static final double FINAL_POS_MAX = 0.04;
  // S1 is the only scenario that ends at a known heading (kZero), so it is the only one that
  // asserts final rotation. S2 to S5 end at mode-dependent headings (~2-3 rad is normal) and only
  // record it. Worst observed heading error over 12 runs measured 0.000 (straight-line motion at
  // a fixed heading has no rotation to track); floored to a small clean nonzero bound rather than
  // asserting a literal 1.4x of zero.
  private static final double FINAL_ROT_MAX = 0.02;

  @Test
  void s1Straight() {
    // S1: a flat, obstacle-free 4.8 m leg (x=6.0->10.8) at y=4.03. The neutral-zone lane
    // clears the field's obstacles and terrain; the (1.5,7.4)->(6.5,7.4) lane intersects
    // trench-cap geometry. The follower tracks a time-parameterized straight trajectory
    // and completes through its trajectory-done gate.
    //
    // Vision is off for S1 (visionHz = 0): this scenario measures pure follower + odometry
    // tracking fidelity. (Simulated-vision pose correction is the stressor for the shove
    // scenario; raw-odometry drift is its own vision-off scenario.) S1 completes in ~5 s
    // (worst observed 5.34 s); the 12 s timeout is about 2.2x that measurement.
    ValidationResult r =
        ValidationHarness.run(
            container,
            path(
                "s1Straight",
                Composer.startAt(Pose.at(6.00, 4.03))
                    .resetOdometry(true)
                    // fixed limits keep the measurement envelope independent of robot config.
                    .limits(new com.tempo.TrajectoryConstraints(4.0, 3.0, 5.0, 0.0, 0.0))
                    .to(10.80, 4.03)),
            new Pose2d(6.00, 4.03, Rotation2d.kZero),
            new Pose2d(10.80, 4.03, Rotation2d.kZero),
            12.0,
            (ValidationHarness.Shove) null,
            0.0);
    System.out.println("[SimValidation] " + r.row("S1 straight"));
    assertTrue(r.completed(), "S1 did not complete: " + r);
    assertTrue(r.maxTrackingErrorM() < TRACK_MAX, "S1 tracking error over bound: " + r);
    assertTrue(r.maxOdometryDriftM() < DRIFT_MAX, "S1 odometry drift over bound: " + r);
    assertTrue(r.finalPoseErrorM() < FINAL_POS_MAX, "S1 final pose error over bound: " + r);
    assertTrue(r.finalPoseErrorRad() < FINAL_ROT_MAX, "S1 final heading error over bound: " + r);
  }
}
