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

/** S5: odometry-stress (two-leg path, vision off). Asserts thresholds. */
@Tag("fidelity")
class S5OdometryStressTest extends SimScenario {
  // thresholds from docs/contributing/simValidation.md: worst observed over 12 fresh-JVM runs,
  // times 1.4, rounded up.
  // calibration uses docs/contributing/simValidation.md's 2026-07-03 closed-loop ModuleIOMapleSim
  // dataset.
  // the 2026-06-14 dataset used open-loop steering, with different plant dynamics.
  // Vision is off, so drift is the stressor (hence a wider DRIFT_MAX than S1 to S3). S5 ends at a
  // mode-dependent heading, so it does not assert final rotation.
  private static final double TRACK_MAX =
      0.04; // from docs/contributing/simValidation.md: worst observed 0.022 x 1.4
  private static final double DRIFT_MAX =
      0.09; // from docs/contributing/simValidation.md: worst observed 0.064 x 1.4
  private static final double FINAL_POS_MAX =
      0.14; // from docs/contributing/simValidation.md: worst observed 0.098 x 1.4

  @Test
  void s5OdometryStress() {
    // S2's route with vision off: raw odometry drift is the stressor; must still complete.
    // Observed worst completion over 8 fresh-JVM isolated runs (kP=8 detuned steer): 12.42 s.
    // the 25 s timeout is about 2.01x that measurement and allows completion-time variance
    // from maple-sim's HashSet-ordered physics stepping between JVMs.
    ValidationResult r =
        ValidationHarness.run(
            container,
            twoLegPath("s5OdometryStress"),
            new Pose2d(1.50, 4.00, Rotation2d.kZero),
            new Pose2d(2.00, 5.50, Rotation2d.kZero),
            25.0,
            (ValidationHarness.Shove) null,
            0.0);
    System.out.println("[SimValidation] " + r.row("S5 odometry stress"));
    assertTrue(r.completed(), "S5 did not complete: " + r);
    assertTrue(r.maxTrackingErrorM() < TRACK_MAX, "S5 tracking error over bound: " + r);
    assertTrue(r.maxOdometryDriftM() < DRIFT_MAX, "S5 odometry drift over bound: " + r);
    assertTrue(r.finalPoseErrorM() < FINAL_POS_MAX, "S5 final pose error over bound: " + r);
  }
}
