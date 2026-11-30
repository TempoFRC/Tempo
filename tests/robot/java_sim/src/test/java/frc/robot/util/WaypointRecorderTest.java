// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import java.util.List;
import org.junit.jupiter.api.Test;

/** checks the generated TempoRoutines source format without starting HAL. */
public class WaypointRecorderTest {

  @Test
  void snippetUsesPlainHeaderWithWaypointCount() {
    List<Pose2d> poses =
        List.of(Pose2d.kZero, new Pose2d(1.0, 2.0, Rotation2d.kZero), new Pose2d());

    for (int count : new int[] {1, 3}) {
      String snippet = WaypointRecorder.snippet(poses.subList(0, count));
      String expectedHeader =
          "// Recorded route (" + count + (count == 1 ? " waypoint)" : " waypoints)");
      assertEquals(
          List.of(expectedHeader),
          snippet.lines().filter(line -> line.startsWith("//")).toList(),
          snippet);
    }
  }

  @Test
  void snippetChainsCapturesFromStartAt() {
    String snippet =
        WaypointRecorder.snippet(
            List.of(
                new Pose2d(3.1415, 5.6789, Rotation2d.fromDegrees(90.0)),
                new Pose2d(2.7, 4.03, Rotation2d.kZero),
                new Pose2d(1.5, 1.25, Rotation2d.fromDegrees(-45.0))));

    // the first capture becomes the start pose, not a leg.
    assertTrue(
        snippet.contains(
            "Composer.startAt(new Pose2d(3.142, 5.679, Rotation2d.fromDegrees(90.0)))"),
        snippet);
    assertTrue(
        snippet.contains(".to(new Pose2d(2.700, 4.030, Rotation2d.fromDegrees(0.0)))"), snippet);
    assertTrue(
        snippet.contains(".to(new Pose2d(1.500, 1.250, Rotation2d.fromDegrees(-45.0)))"), snippet);

    // three captures, one start plus two legs.
    assertEquals(2, snippet.split("\\.to\\(", -1).length - 1, snippet);
    assertTrue(snippet.contains(".originAlliance(Alliance.BLUE)"), snippet);
    assertTrue(snippet.trim().endsWith(";"), snippet);
  }

  @Test
  void recordThenDumpClearsForTheNextRoute() {
    Pose2d[] pose = {new Pose2d(1.0, 2.0, Rotation2d.kZero)};
    WaypointRecorder recorder = new WaypointRecorder(() -> pose[0]);

    recorder.record();
    pose[0] = new Pose2d(4.0, 5.0, Rotation2d.kPi);
    recorder.record();
    assertEquals(2, recorder.captured().size());

    String snippet = WaypointRecorder.snippet(recorder.captured());
    assertTrue(snippet.contains("Composer.startAt(new Pose2d(1.000, 2.000"), snippet);
    assertTrue(
        snippet.contains(".to(new Pose2d(4.000, 5.000, Rotation2d.fromDegrees(180.0)))"), snippet);

    recorder.dump();
    assertEquals(List.of(), recorder.captured());
  }
}
