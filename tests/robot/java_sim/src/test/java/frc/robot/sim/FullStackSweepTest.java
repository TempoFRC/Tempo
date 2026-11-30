// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.FieldConstants;
import frc.robot.RobotState;
import frc.robot.auto.tempo.TempoRoutines;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

/**
 * the everything sweep: every Tempo routine x both alliances x {clean, shoved mid-run, mechanisms
 * busy}, each run scored with the TempoDiag tools (distance, contacts, command-path integrity,
 * tracking error). This is the sim-side dress rehearsal for field day; the red-alliance column in
 * particular is coverage no other test has: it exercises the runtime mirroring of every start pose,
 * waypoint, zone, and terrain crossing end to end.
 *
 * <p>Assertions are soft-collected per run (drove, no wall contact on clean runs, command path
 * never rescaled, blue/red travel symmetry) and reported together; the per-run numbers print as a
 * matrix at the end.
 *
 * <p>{@code sweep}-tagged and excluded from the default test task (see build.gradle): run it on
 * demand with {@code ./gradlew test -Psweep --tests frc.robot.sim.FullStackSweepTest}. It is the
 * dress-rehearsal tool, not a CI gate, because one finding it exposes is still open: deep into a
 * long mixed-alliance sequence in one JVM, an occasional run executes against a wrong-frame
 * (mirrored) plan; tracking error jumps to ~7 m with the planned path on the opposite side of the
 * field. Isolated repros (blue-then-red, wedge-then-red: RedCrossExperimentTest) do not reproduce
 * it; suspicion is library-side alliance/frame state, recorded for the Tempo repo.
 */
@Tag("sweep")
public class FullStackSweepTest {

  private static final double RUN_SECONDS = 15.0;
  private static final Pose2d BLUE_START = new Pose2d(1.75, 4.03, Rotation2d.kZero);

  private record Row(
      String routine,
      String alliance,
      String condition,
      double travelledM,
      boolean finished,
      int contacts,
      double cmdPathMaxMps,
      double trackMaxM,
      Pose2d endPose) {}

  private static final List<Row> rows = new ArrayList<>();
  private static final List<String> violations = new ArrayList<>();
  private static SimSession sim;
  private static Map<String, Command> routines;

  @BeforeAll
  static void setUp() {
    sim = SimSession.get();
    routines =
        new TempoRoutines(
                sim.container().drive(), sim.container().intake(), sim.container().superstructure())
            .routines();
  }

  @AfterAll
  static void printMatrix() {
    System.out.println(
        "\n[sweep] routine              | alli | cond  | trav m | done | hit | cmdPath | trkMax");
    for (Row r : rows) {
      System.out.printf(
          "[sweep] %-20s | %-4s | %-5s | %6.2f | %4s | %3d | %7.4f | %5.2f | end=(%.2f,%.2f)%n",
          r.routine,
          r.alliance,
          r.condition,
          r.travelledM,
          r.finished ? "yes" : "no",
          r.contacts,
          r.cmdPathMaxMps,
          r.trackMaxM,
          r.endPose.getX(),
          r.endPose.getY());
    }
  }

  private static Pose2d mirror(Pose2d blue) {
    return new Pose2d(
        FieldConstants.fieldLength - blue.getX(),
        FieldConstants.fieldWidth - blue.getY(),
        blue.getRotation().plus(Rotation2d.kPi));
  }

  /** one scored run; returns the row after coarse health assertions. */
  private Row runCase(String label, AllianceStationID station, String condition) {
    String alliance = station == AllianceStationID.Blue1 ? "blue" : "red";
    sim.disable();
    sim.setAllianceStation(station);
    sim.forceIntake(null);
    sim.forceSuperstructure(null);
    // Composer routines teleport themselves via resetOdometry; the seed keeps the travel
    // metric stable.
    sim.teleport(station == AllianceStationID.Blue1 ? BLUE_START : mirror(BLUE_START));
    sim.coast(0.1); // DS + state propagation while disabled

    if ("busy".equals(condition)) {
      sim.forceIntake(RobotState.IntakeActivity.INTAKING);
    }
    sim.enableAutonomous();
    SimSession.RunResult result =
        sim.run(
            routines.get(label),
            RUN_SECONDS,
            "shove".equals(condition)
                ? (tick, pose) -> {
                  if (tick == 100) { // 2 s in: a firm sideways shove
                    sim.shove(0.0, alliance.equals("blue") ? 0.60 : -0.60);
                  }
                }
                : null);

    Row row =
        new Row(
            label,
            alliance,
            condition,
            result.travelledM(),
            result.commandFinished(),
            sim.monitor().contactEvents(),
            sim.monitor().maxCommandPathMismatch(),
            sim.monitor().maxTrackingErrorM(),
            result.endPose());
    rows.add(row);
    sim.disable();

    // Soft-assert: record violations and keep sweeping so one bad cell doesn't hide the rest of
    // the matrix; everything found is reported together at the end.
    String id = label + " " + alliance + " " + condition;
    double minTravel =
        label.equals("Hub Backout") || label.startsWith("Workshop") ? 0.3 : 1.0; // tiny routines
    if (!(row.travelledM > minTravel)) {
      violations.add(String.format("%s: barely moved (%.2f m)", id, row.travelledM));
    }
    if (!Double.isFinite(row.endPose.getX()) || !Double.isFinite(row.endPose.getY())) {
      violations.add(id + ": non-finite end pose");
    }
    if ("clean".equals(condition) && row.contacts != 0) {
      violations.add(
          String.format("%s: %d wall/obstacle contact(s) on a clean run", id, row.contacts));
    }
    if (!(row.cmdPathMaxMps < 1e-6)) {
      violations.add(
          String.format("%s: follower output rescaled by up to %.4f m/s", id, row.cmdPathMaxMps));
    }
    return row;
  }

  @Test
  void everyRoutineBothAlliancesCleanShovedAndBusy() {
    for (String label : routines.keySet()) {
      for (AllianceStationID station :
          new AllianceStationID[] {AllianceStationID.Blue1, AllianceStationID.Red1}) {
        for (String condition : new String[] {"clean", "shove", "busy"}) {
          runCase(label, station, condition);
        }
      }
    }

    // Symmetry spot check: a Composer routine's clean-run travel should be alliance-independent
    // (the mirrored field is exactly rotationally symmetric). A big gap means mirroring is broken
    // for some waypoint/zone/crossing even though both runs individually "drove".
    Map<String, double[]> travel = new LinkedHashMap<>();
    for (Row r : rows) {
      if (!"clean".equals(r.condition)) {
        continue;
      }
      travel.computeIfAbsent(r.routine, k -> new double[2])[r.alliance.equals("blue") ? 0 : 1] =
          r.travelledM;
    }
    for (var e : travel.entrySet()) {
      double blue = e.getValue()[0];
      double red = e.getValue()[1];
      if (!(Math.abs(blue - red) < 0.35 * Math.max(blue, red))) {
        violations.add(
            String.format(
                "%s: blue/red clean travel differ badly (%.2f vs %.2f m); mirroring suspect",
                e.getKey(), blue, red));
      }
    }

    assertEquals(
        0, violations.size(), () -> "sweep violations:\n  " + String.join("\n  ", violations));
  }
}
