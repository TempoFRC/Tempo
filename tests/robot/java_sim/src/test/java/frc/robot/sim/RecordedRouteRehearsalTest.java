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
import com.tempo.Speed;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.sim.ValidationHarness.ValidationResult;
import frc.robot.util.WaypointRecorder;
import java.util.List;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

/**
 * Records three poses through {@link WaypointRecorder} and drives the emitted route in physics
 * simulation. This checks reachable speed, odometry reset, and start-pose anchoring beyond the
 * snippet-format and controller-binding tests.
 */
@Tag("fidelity")
class RecordedRouteRehearsalTest extends SimScenario {

  // S1's neutral lane is clear of the hub, trench caps, and both ramp bands.
  private static final Pose2d W1 = new Pose2d(6.500, 4.030, Rotation2d.fromDegrees(0.0));
  private static final Pose2d W2 = new Pose2d(8.000, 5.000, Rotation2d.fromDegrees(0.0));
  private static final Pose2d W3 = new Pose2d(9.500, 4.030, Rotation2d.fromDegrees(90.0));

  // Field-day arrival tolerance for reproducing the recorded position and heading.
  private static final double ARRIVE_MAX_M = 0.25;
  private static final double ARRIVE_MAX_DEG = 10.0;
  // a .to(...) leg with no arrival(STOP) is a flow-through corner, so the follower rounds it rather
  // than stopping on it; passing within this counts as a visit.
  private static final double VISIT_MAX_M = 0.35;
  // Catches a stall, not normal variance: the route runs in a few seconds.
  private static final double TIMEOUT_S = 20.0;

  @Test
  void recordedRouteDrivesToItsWaypoints() {
    // capture the supplied pose, matching the D-pad binding's RobotState estimate.
    Pose2d[] parked = {W1};
    WaypointRecorder recorder = new WaypointRecorder(() -> parked[0]);
    recorder.record();
    parked[0] = W2;
    recorder.record();
    parked[0] = W3;
    recorder.record();

    String snippet = WaypointRecorder.snippet(recorder.captured());

    // Assertions below require the driven chain to match WaypointRecorder.snippet():
    // identical call order, arguments, and rounded coordinates.
    Composer route =
        Composer.startAt(new Pose2d(6.500, 4.030, Rotation2d.fromDegrees(0.0)))
            .originAlliance(Alliance.BLUE)
            .resetOdometry(true)
            .speed(Speed.HALF)
            .to(new Pose2d(8.000, 5.000, Rotation2d.fromDegrees(0.0)))
            .to(new Pose2d(9.500, 4.030, Rotation2d.fromDegrees(90.0)));

    for (String line :
        List.of(
            "Composer.startAt(new Pose2d(6.500, 4.030, Rotation2d.fromDegrees(0.0)))",
            ".originAlliance(Alliance.BLUE)",
            ".resetOdometry(true)",
            ".speed(Speed.HALF)",
            ".to(new Pose2d(8.000, 5.000, Rotation2d.fromDegrees(0.0)))",
            ".to(new Pose2d(9.500, 4.030, Rotation2d.fromDegrees(90.0)))")) {
      assertTrue(
          snippet.contains(line),
          "the driven chain has drifted from what the recorder prints; missing '"
              + line
              + "' in:\n"
              + snippet);
    }

    // Registered the way TempoRoutines registers a pasted route: composer.command().
    double[] closestToW2 = {Double.MAX_VALUE};
    ValidationResult r =
        ValidationHarness.run(
            container,
            route.command(),
            W1,
            W3,
            TIMEOUT_S,
            (ValidationHarness.Shove) null,
            VISION_HZ,
            tick ->
                closestToW2[0] =
                    Math.min(
                        closestToW2[0],
                        tick.truthPose().getTranslation().getDistance(W2.getTranslation())));

    System.out.println("[SimValidation] " + r.row("Recorded route rehearsal"));
    System.out.printf("[SimValidation] closest approach to waypoint #2: %.3f m%n", closestToW2[0]);

    assertTrue(r.completed(), "recorded route never finished: " + r);
    assertTrue(
        closestToW2[0] < VISIT_MAX_M,
        String.format(
            "recorded route skipped waypoint #2 (closest approach %.3f m): %s", closestToW2[0], r));
    assertTrue(
        r.finalPoseErrorM() < ARRIVE_MAX_M,
        String.format("recorded route ended %.3f m off waypoint #3: %s", r.finalPoseErrorM(), r));
    assertTrue(
        Math.abs(MathUtil.inputModulus(Math.toDegrees(r.finalPoseErrorRad()), -180.0, 180.0))
            < ARRIVE_MAX_DEG,
        String.format(
            "recorded route ended %.1f deg off waypoint #3's heading: %s",
            Math.toDegrees(r.finalPoseErrorRad()), r));
  }
}
