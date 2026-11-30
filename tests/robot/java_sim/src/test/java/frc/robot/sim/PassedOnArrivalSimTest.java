// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Arrival;
import com.tempo.Composer;
import com.tempo.Condition;
import com.tempo.TrajectoryConstraints;
import com.tempo.wpi.Pose;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.sim.ValidationHarness.ValidationResult;
import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * a {@code passed} trigger whose element lies past the end of its leg runs its command under the
 * real command scheduler when the leg arrives.
 *
 * <p>The first leg runs from (1.50, 6.50) to (2.50, 5.00), heading toward the hub, whose center at
 * (4.63, 4.03) projects to 2.10 along it. The robot stops at the leg's end inside its arrival
 * tolerance, short of the hub, so the command runs there once, on the loop the leg arrives, no
 * later than the leg's runAfter. The route then goes on to (2.50, 2.50).
 */
class PassedOnArrivalSimTest extends SimScenario {
  private static final Pose2d START = new Pose2d(1.50, 6.50, Rotation2d.kZero);
  private static final Pose2d LEG_END = new Pose2d(2.50, 5.00, Rotation2d.kZero);
  private static final Pose2d END = new Pose2d(2.50, 2.50, Rotation2d.kZero);
  private static final String LINE =
      "[Tempo] passed(hub) on the way to waypoint 1 fires on arrival: hub projects to 2.10 of"
          + " the way there, which ends at 1.00";
  // the command runs on the arrival tick, within the leg's tolerance plus a tick of travel.
  private static final double AT_LEG_END_MAX = 0.15;
  private static final double FINAL_POS_MAX = 0.30;
  private static final double LOOP_S = 0.02;

  @Test
  void theCommandRunsOnceWhenTheLegArrives() {
    List<Pose2d> ranAt = new ArrayList<>();
    List<Double> hubStartedAt = new ArrayList<>();
    List<Double> afterStartedAt = new ArrayList<>();
    Command atHub =
        Commands.runOnce(
            () -> {
              ranAt.add(container.drive().getPose());
              hubStartedAt.add(Timer.getFPGATimestamp());
            });
    Command after = Commands.runOnce(() -> afterStartedAt.add(Timer.getFPGATimestamp()));
    PrintStream realErr = System.err;
    ByteArrayOutputStream console = new ByteArrayOutputStream();
    System.setErr(new PrintStream(console, true, StandardCharsets.UTF_8));
    ValidationResult r;
    try {
      r =
          ValidationHarness.run(
              container,
              path(
                  "passed on arrival",
                  Composer.startAt(Pose.at(START.getX(), START.getY()))
                      .resetOdometry(true)
                      // fixed limits keep the run independent of robot config.
                      .limits(new TrajectoryConstraints(4.0, 3.0, 5.0, 0.0, 0.0))
                      .to(LEG_END.getX(), LEG_END.getY())
                          .arrival(Arrival.STOP)
                          .run(Condition.passed("hub"), atHub)
                          .runAfter(after)
                      .to(END.getX(), END.getY())),
              START,
              END,
              20.0,
              (ValidationHarness.Shove) null,
              VISION_HZ);
    } finally {
      System.setErr(realErr);
    }
    String printed = console.toString(StandardCharsets.UTF_8);
    realErr.print(printed);
    System.out.println("[SimValidation] " + r.row("passed on arrival"));
    assertTrue(r.completed(), "the route did not complete: " + r);
    assertEquals(1, printed.lines().filter(LINE::equals).count(), printed);
    assertEquals(1, ranAt.size(), "the command runs once: " + ranAt);
    double fromLegEnd = ranAt.get(0).getTranslation().getDistance(LEG_END.getTranslation());
    assertTrue(
        fromLegEnd < AT_LEG_END_MAX,
        "the command runs at the first leg's end, not " + fromLegEnd + " m from it");
    assertEquals(1, afterStartedAt.size(), "the runAfter runs once: " + afterStartedAt);
    // a leg that arrives inside its tick starts its runAfter on that loop; one the host's
    // arrival check ends starts it on the next. The simulated clock also carries the loop's own
    // run time, well under half a loop.
    double afterLoops = (afterStartedAt.get(0) - hubStartedAt.get(0)) / LOOP_S;
    assertTrue(
        Math.abs(afterLoops - Math.rint(afterLoops)) < 0.5
            && Math.rint(afterLoops) >= 0
            && Math.rint(afterLoops) <= 1,
        "the command runs on the loop the leg arrives, no later than its runAfter: "
            + afterLoops
            + " loops apart");
    assertTrue(r.finalPoseErrorM() < FINAL_POS_MAX, "the route ends at its last target: " + r);
  }
}
