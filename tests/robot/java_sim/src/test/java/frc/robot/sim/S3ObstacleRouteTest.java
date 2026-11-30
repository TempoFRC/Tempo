// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Composer;
import com.tempo.Region;
import com.tempo.wpi.Pose;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.sim.ValidationHarness.ValidationResult;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

/**
 * S3: obstacle-avoidance route through the neutral-zone lane. Vision on. Asserts thresholds.
 *
 * <p>the 50 s timeout is based on 8 isolated fresh-JVM measurements of a five-piece obstacle route
 * with detuned sim steer (kP=8, which suppresses maple-sim azimuth runaway). The worst completed
 * run took 25.32 s; another was still progressing at 30 s with 0.37 m final pose error. The timeout
 * is about 1.97x the worst completed measurement. HashSet-ordered physics stepping produces
 * completion-time variance between JVMs.
 */
@Tag("fidelity")
class S3ObstacleRouteTest extends SimScenario {
  // thresholds from docs/contributing/simValidation.md: worst observed over 12 fresh-JVM runs,
  // times 1.4, rounded up.
  // calibration uses docs/contributing/simValidation.md's 2026-07-03 closed-loop ModuleIOMapleSim
  // dataset.
  // the 2026-06-14 dataset used open-loop steering, with different plant dynamics.
  // S3 ends at a mode-dependent heading, so it does not assert final rotation.
  private static final double TRACK_MAX =
      0.27; // from docs/contributing/simValidation.md: worst observed 0.187 x 1.4
  private static final double DRIFT_MAX =
      0.06; // from docs/contributing/simValidation.md: worst observed 0.042 x 1.4
  private static final double FINAL_POS_MAX =
      0.15; // from docs/contributing/simValidation.md: worst observed 0.106 x 1.4

  @Test
  void s3ObstacleRoute() {
    ValidationResult r =
        ValidationHarness.run(
            container,
            path(
                "s3ObstacleRoute",
                Composer.startAt(Pose.at(6.00, 4.03))
                    .resetOdometry(true)
                    // fixed limits keep the measurement envelope independent of robot config.
                    .limits(new com.tempo.TrajectoryConstraints(4.0, 3.0, 5.0, 0.0, 0.0))
                    // same obstacle-free neutral lane S1 measures in, so the only thing making
                    // this route curve is the zone below, not field geometry. Centred on the
                    // straight line with ~2 m of clearance at each end, it forces a real detour
                    // that the planner always has room to solve.
                    .to(10.80, 4.03)
                        .avoid(Region.circle(8.40, 4.03, 0.80))),
            new Pose2d(6.00, 4.03, Rotation2d.kZero),
            new Pose2d(10.80, 4.03, Rotation2d.kZero),
            50.0,
            (ValidationHarness.Shove) null,
            VISION_HZ);
    System.out.println("[SimValidation] " + r.row("S3 obstacle route"));
    assertTrue(r.completed(), "S3 did not complete: " + r);
    assertTrue(r.maxTrackingErrorM() < TRACK_MAX, "S3 tracking error over bound: " + r);
    assertTrue(r.maxOdometryDriftM() < DRIFT_MAX, "S3 odometry drift over bound: " + r);
    assertTrue(r.finalPoseErrorM() < FINAL_POS_MAX, "S3 final pose error over bound: " + r);
  }
}
