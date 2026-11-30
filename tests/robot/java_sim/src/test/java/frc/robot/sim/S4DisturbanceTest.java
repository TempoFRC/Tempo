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

/** S4: mid-run disturbance recovery (two-leg path + shove). Vision on. Asserts thresholds. */
@Tag("fidelity")
class S4DisturbanceTest extends SimScenario {
  // thresholds from docs/contributing/simValidation.md: worst observed over 12 fresh-JVM runs,
  // times 1.4, rounded up.
  // calibration uses docs/contributing/simValidation.md's 2026-07-03 closed-loop ModuleIOMapleSim
  // dataset.
  // the 2026-06-14 dataset used open-loop steering, with different plant dynamics.
  // the S4 TRACK/DRIFT bounds come from the worst S4 run (the ~1.2 m shove spike), not the
  // small straight-line values of S1 to S3 and S5. S4 ends at a mode-dependent heading, so no
  // rotation assert. the 0.6 m lower bound below confirms the shove actually registered.
  // TRACK/DRIFT are exempt from the rule that bounds tighten as results improve, because they
  // measure the fixed ~1.2 m injected-shove displacement. Steering improvements need not
  // reduce these bounds.
  private static final double TRACK_MAX =
      1.68; // from docs/contributing/simValidation.md: worst observed 1.195 x 1.4
  private static final double DRIFT_MAX =
      1.71; // from docs/contributing/simValidation.md: worst observed 1.220 x 1.4
  private static final double FINAL_POS_MAX =
      0.17; // from docs/contributing/simValidation.md: worst observed 0.118 x 1.4

  @Test
  void s4Disturbance() {
    // S2's route + a 1.2 m lateral shove at t=2.0 s under physics. Vision discovers the
    // displacement; the replanner must recover and still complete.
    //
    // the 45 s timeout allows recovery-time variance from maple-sim's HashSet-ordered
    // physics stepping. With detuned sim steer (kP=8, which suppresses azimuth runaway),
    // the worst of 8 isolated fresh-JVM runs took 24.40 s, leaving 0.6 s under a 25 s cap.
    // the 45 s bound is about 1.84x that measurement.
    ValidationResult r =
        ValidationHarness.run(
            container,
            twoLegPath("s4Disturbance"),
            new Pose2d(1.50, 4.00, Rotation2d.kZero),
            new Pose2d(2.00, 5.50, Rotation2d.kZero),
            45.0,
            new ValidationHarness.Shove(2.0, 0.0, 1.2),
            VISION_HZ);
    System.out.println("[SimValidation] " + r.row("S4 disturbance"));
    assertTrue(r.completed(), "S4 did not complete after the shove: " + r);
    assertTrue(
        r.maxTrackingErrorM() > 0.6,
        "S4 shove did not register as a tracking spike (was the kick applied?): " + r);
    assertTrue(r.maxTrackingErrorM() < TRACK_MAX, "S4 tracking error over bound: " + r);
    assertTrue(r.maxOdometryDriftM() < DRIFT_MAX, "S4 odometry drift over bound: " + r);
    assertTrue(r.finalPoseErrorM() < FINAL_POS_MAX, "S4 final pose error over bound: " + r);
  }
}
