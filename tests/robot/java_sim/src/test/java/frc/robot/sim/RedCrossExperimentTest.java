// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArraySubscriber;
import frc.robot.auto.tempo.TempoRoutines;
import org.junit.jupiter.api.Test;

/** Dumps the red-alliance Half: Bump Cross planned path + pose trail for offline analysis. */
@org.junit.jupiter.api.Tag("sweep")
public class RedCrossExperimentTest {

  @Test
  void blueThenRedSameCommandObject() {
    SimSession sim = SimSession.get();
    var routine =
        new TempoRoutines(
                sim.container().drive(), sim.container().intake(), sim.container().superstructure())
            .routines()
            .get("Half: Bump Cross");

    // blue first.
    sim.setAllianceStation(AllianceStationID.Blue1);
    sim.teleport(new Pose2d(1.75, 4.03, edu.wpi.first.math.geometry.Rotation2d.kZero));
    sim.coast(0.1);
    sim.enableAutonomous();
    SimSession.RunResult blue = sim.run(routine, 20.0, null);
    System.out.printf(
        "[b2r] BLUE finished=%s travelled=%.2f end=(%.2f, %.2f)%n",
        blue.commandFinished(), blue.travelledM(), blue.endPose().getX(), blue.endPose().getY());
    sim.disable();

    // same Command object, alliance flipped to red.
    sim.setAllianceStation(AllianceStationID.Red1);
    sim.teleport(new Pose2d(14.79, 4.02, edu.wpi.first.math.geometry.Rotation2d.kPi));
    sim.coast(0.1);
    sim.enableAutonomous();
    SimSession.RunResult red = sim.run(routine, 20.0, null);
    System.out.printf(
        "[b2r] RED  finished=%s travelled=%.2f end=(%.2f, %.2f)  (mirror target ~(8.27, 4.02))%n",
        red.commandFinished(), red.travelledM(), red.endPose().getX(), red.endPose().getY());
    sim.disable();
  }

  @Test
  void sweepLikeSequenceBlueShoveBusyThenRed() {
    SimSession sim = SimSession.get();
    var routine =
        new TempoRoutines(
                sim.container().drive(), sim.container().intake(), sim.container().superstructure())
            .routines()
            .get("Half: Bump Cross");

    String[] conditions = {"clean", "shove", "busy"};
    for (String condition : conditions) {
      sim.disable();
      sim.setAllianceStation(AllianceStationID.Blue1);
      sim.forceIntake(null);
      sim.teleport(new Pose2d(1.75, 4.03, edu.wpi.first.math.geometry.Rotation2d.kZero));
      sim.coast(0.1);
      if ("busy".equals(condition)) {
        sim.forceIntake(frc.robot.RobotState.IntakeActivity.INTAKING);
      }
      sim.enableAutonomous();
      SimSession.RunResult r =
          sim.run(
              routine,
              15.0,
              "shove".equals(condition)
                  ? (tick, pose) -> {
                    if (tick == 100) {
                      sim.shove(0.0, 0.60);
                    }
                  }
                  : null);
      System.out.printf(
          "[seq] BLUE %-5s finished=%s travelled=%.2f end=(%.2f, %.2f)%n",
          condition, r.commandFinished(), r.travelledM(), r.endPose().getX(), r.endPose().getY());
    }

    sim.disable();
    sim.setAllianceStation(AllianceStationID.Red1);
    sim.forceIntake(null);
    sim.teleport(new Pose2d(14.79, 4.02, edu.wpi.first.math.geometry.Rotation2d.kPi));
    sim.coast(0.1);
    sim.enableAutonomous();
    SimSession.RunResult red = sim.run(routine, 15.0, null);
    System.out.printf(
        "[seq] RED  clean finished=%s travelled=%.2f end=(%.2f, %.2f) trkMax=%.2f%n",
        red.commandFinished(),
        red.travelledM(),
        red.endPose().getX(),
        red.endPose().getY(),
        sim.monitor().maxTrackingErrorM());
    sim.disable();
  }

  @Test
  void dumpRedCrossField() {
    SimSession sim = SimSession.get();
    StructArraySubscriber<Pose2d> path =
        NetworkTableInstance.getDefault()
            .getStructArrayTopic("Tempo/PlannedPath", Pose2d.struct)
            .subscribe(new Pose2d[0]);

    sim.setAllianceStation(AllianceStationID.Red1);
    sim.teleport(new Pose2d(14.79, 4.02, edu.wpi.first.math.geometry.Rotation2d.kPi));
    sim.coast(0.1);
    var routine =
        new TempoRoutines(
                sim.container().drive(), sim.container().intake(), sim.container().superstructure())
            .routines()
            .get("Half: Bump Cross");

    final boolean[] printedPath = {false};
    sim.enableAutonomous();
    SimSession.RunResult r =
        sim.run(
            routine,
            20.0,
            (tick, pose) -> {
              if (tick % 50 == 0) {
                System.out.printf(
                    "[red] t=%.1fs pose=(%.2f, %.2f, %.0fdeg)%n",
                    tick * 0.02, pose.getX(), pose.getY(), pose.getRotation().getDegrees());
              }
              if (!printedPath[0] && path.get().length > 0) {
                printedPath[0] = true;
                Pose2d[] p = path.get();
                StringBuilder sb = new StringBuilder("[red] plannedPath:");
                for (int i = 0; i < p.length; i += Math.max(1, p.length / 12)) {
                  sb.append(String.format(" (%.2f,%.2f)", p[i].getX(), p[i].getY()));
                }
                System.out.println(sb);
              }
            });
    System.out.printf(
        "[red] finished=%s travelled=%.2f end=(%.2f, %.2f)%n",
        r.commandFinished(), r.travelledM(), r.endPose().getX(), r.endPose().getY());
    sim.disable();
  }
}
