// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.sim.ValidationHarness.ValidationResult;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

/** S2: multi-segment + rotation (two-leg validation path). Vision on. Asserts thresholds. */
@Tag("fidelity")
class S2MultiSegmentTest extends SimScenario {
  // thresholds from docs/contributing/simValidation.md: worst observed over 12 fresh-JVM runs,
  // times 1.4, rounded up.
  // calibration uses docs/contributing/simValidation.md's 2026-07-03 closed-loop ModuleIOMapleSim
  // dataset.
  // the 2026-06-14 dataset used open-loop steering, with different plant dynamics.
  // S2 ends at a mode-dependent heading (~2-3 rad), so it does not assert final rotation.
  private static final double TRACK_MAX =
      0.05; // from docs/contributing/simValidation.md: worst observed 0.034 x 1.4
  private static final double DRIFT_MAX =
      0.06; // from docs/contributing/simValidation.md: worst observed 0.040 x 1.4
  private static final double FINAL_POS_MAX =
      0.19; // from docs/contributing/simValidation.md: worst observed 0.129 x 1.4

  @Test
  void s2MultiSegment() {
    // S2: the multi-segment + rotation baseline. Observed worst completion over 8 fresh-JVM
    // isolated runs (kP=8 detuned steer): 9.18 s. The 20 s timeout is about 2.2x that
    // measurement, allowing for completion-time variance from HashSet-ordered physics steps.
    ValidationResult r =
        ValidationHarness.run(
            container,
            twoLegPath("s2MultiSegment"),
            new Pose2d(1.50, 4.00, Rotation2d.kZero),
            new Pose2d(2.00, 5.50, Rotation2d.kZero),
            20.0,
            (ValidationHarness.Shove) null,
            VISION_HZ);
    System.out.println("[SimValidation] " + r.row("S2 multi-segment"));
    assertTrue(r.completed(), "S2 did not complete: " + r);
    assertTrue(r.maxTrackingErrorM() < TRACK_MAX, "S2 tracking error over bound: " + r);
    assertTrue(r.maxOdometryDriftM() < DRIFT_MAX, "S2 odometry drift over bound: " + r);
    assertTrue(r.finalPoseErrorM() < FINAL_POS_MAX, "S2 final pose error over bound: " + r);
  }
}
