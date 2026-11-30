// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static org.junit.jupiter.api.Assumptions.assumeTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.BooleanSubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.IntegerSubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringSubscriber;
import edu.wpi.first.networktables.StructArraySubscriber;
import edu.wpi.first.networktables.StructSubscriber;
import edu.wpi.first.util.datalog.BooleanLogEntry;
import edu.wpi.first.util.datalog.DataLog;
import edu.wpi.first.util.datalog.DataLogWriter;
import edu.wpi.first.util.datalog.DoubleLogEntry;
import edu.wpi.first.util.datalog.IntegerLogEntry;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.auto.tempo.TempoRoutines;
import java.io.File;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;

/**
 * records each routine in a headless WPILib sim (scheduler + HAL + maple-sim). the {@code .wpilog}
 * carries the robot's {@code TempoDiag/Seq/*} channels, tracking measurements, and contact counts.
 * Each routine runs once through Tempo's Rust sequencer.
 *
 * <p>AdvantageKit's Logger refuses to start outside a {@code LoggedRobot} (it exits the JVM), so
 * this writes with WPILib's own {@link DataLog}, sourcing everything from the NT topics {@code
 * TempoCommand} publishes plus the tracking monitor's contact counter.
 *
 * <p>Gated behind {@code TEMPO_FIELDDAY_DRYRUN=1}; the log lands in {@code build/fieldday-dryrun/}.
 */
public class FieldDayDryRunTest {

  private static final List<String> LABELS =
      List.of(
          "Hub Backout",
          "Workshop: Box Drill",
          "Workshop: Avoid Weave",
          "Workshop: Aim Triangle",
          "Half: Straight Sprint",
          "Half: Smooth Weave",
          "Half: Trigger Gauntlet",
          "Half: Keep-In Patrol",
          "Half: Bump Cross");

  /** authored start pose per routine, so each run begins physically aligned. */
  private static Pose2d startOf(String label) {
    if (label.startsWith("Workshop") || label.equals("Hub Backout")) {
      return new Pose2d(3.58, 4.03, Rotation2d.kZero); // the one tape mark
    }
    return switch (label) {
      case "Half: Straight Sprint" -> new Pose2d(2.90, 1.30, Rotation2d.fromRadians(Math.PI / 2));
      case "Half: Keep-In Patrol" -> new Pose2d(1.5, 1.5, Rotation2d.kZero); // startBlueRight
      default -> new Pose2d(1.75, 4.03, Rotation2d.kZero); // startBlueCenter
    };
  }

  /** the authored final target, for an end-of-run shortfall measurement. */
  private static edu.wpi.first.math.geometry.Translation2d targetOf(String label) {
    return switch (label) {
      case "Hub Backout" -> new edu.wpi.first.math.geometry.Translation2d(2.60, 4.03);
      case "Workshop: Box Drill" -> new edu.wpi.first.math.geometry.Translation2d(3.25, 4.03);
      case "Workshop: Avoid Weave" -> new edu.wpi.first.math.geometry.Translation2d(3.45, 4.03);
      case "Workshop: Aim Triangle" -> new edu.wpi.first.math.geometry.Translation2d(3.35, 4.03);
      case "Half: Straight Sprint" -> new edu.wpi.first.math.geometry.Translation2d(2.90, 6.80);
      case "Half: Smooth Weave" -> new edu.wpi.first.math.geometry.Translation2d(2.20, 1.50);
      case "Half: Trigger Gauntlet" -> new edu.wpi.first.math.geometry.Translation2d(2.60, 4.03);
      case "Half: Keep-In Patrol" -> new edu.wpi.first.math.geometry.Translation2d(3.4, 6.5);
      case "Half: Bump Cross" -> new edu.wpi.first.math.geometry.Translation2d(8.27, 4.03);
      default -> throw new IllegalArgumentException("no authored target for " + label);
    };
  }

  @Test
  void recordEveryRoutineToAWpilog() {
    assumeTrue(
        "1".equals(System.getenv("TEMPO_FIELDDAY_DRYRUN")),
        "opt-in: TEMPO_FIELDDAY_DRYRUN=1 (writes build/fieldday-dryrun/dryrun.wpilog)");

    File outDir = new File("build/fieldday-dryrun");
    outDir.mkdirs();
    try (DataLog log = newLog(outDir)) {
      driveAll(SimSession.get(), new Recorder(log));
    }
  }

  private static DataLog newLog(File outDir) {
    try {
      return new DataLogWriter(new File(outDir, "dryrun.wpilog").getPath());
    } catch (java.io.IOException e) {
      throw new RuntimeException(e);
    }
  }

  /** builds the routines and drives each one into the recorder. */
  private void driveAll(SimSession sim, Recorder recorder) {
    Map<String, Command> routines =
        new TempoRoutines(
                sim.container().drive(), sim.container().intake(), sim.container().superstructure())
            .routines();
    for (String label : LABELS) {
      sim.disable();
      sim.teleport(startOf(label));
      sim.coast(0.5);
      recorder.betweenRuns(); // idle samples so the report splits runs cleanly
      int contactsBefore = sim.container().trackingMonitor().contactEvents();
      sim.enableAutonomous();
      SimSession.RunResult result =
          sim.run(routines.get(label), 20.0, (tick, pose) -> recorder.sample(sim, pose));
      Pose2d end = sim.container().drive().getPose();
      int contacts = sim.container().trackingMonitor().contactEvents() - contactsBefore;
      System.out.printf(
          "[DryRun] %-28s finished=%b travelled=%.2f m endShortfall=%.2f m contacts=%d%n",
          label,
          result.commandFinished(),
          result.travelledM(),
          end.getTranslation().getDistance(targetOf(label)),
          contacts);
      sim.disable();
      sim.coast(0.3);
      recorder.betweenRuns();
    }
  }

  /** mirrors the channels TempoTrackingMonitor logs on a real robot, fed from the same NT data. */
  private static final class Recorder {
    private final NetworkTableInstance nt = NetworkTableInstance.getDefault();
    private final DoubleSubscriber autoElapsed =
        nt.getDoubleTopic("Tempo/AutoElapsed").subscribe(0.0);
    private final IntegerSubscriber replans = nt.getIntegerTopic("Tempo/Replans").subscribe(0);
    private final BooleanSubscriber replanFailed =
        nt.getBooleanTopic("Tempo/ReplanFailed").subscribe(false);
    private final IntegerSubscriber segment =
        nt.getIntegerTopic("Tempo/CurrentSegment").subscribe(-1);
    private final StringSubscriber phase = nt.getStringTopic("Tempo/Phase").subscribe("");
    private final StructSubscriber<Pose2d> target =
        nt.getStructTopic("Tempo/TargetPose", Pose2d.struct).subscribe(Pose2d.kZero);
    private final StructArraySubscriber<Pose2d> plannedPath =
        nt.getStructArrayTopic("Tempo/PlannedPath", Pose2d.struct).subscribe(new Pose2d[0]);

    private final DoubleLogEntry outElapsed;
    private final DoubleLogEntry outTrackErr;
    private final DoubleLogEntry outExpErr;
    private final BooleanLogEntry outReplanFailed;
    private final IntegerLogEntry outReplans;
    private final IntegerLogEntry outSegment;
    private final IntegerLogEntry outContacts;

    private long timeUs = 0;

    Recorder(DataLog log) {
      outElapsed = new DoubleLogEntry(log, "TempoDiag/Seq/AutoElapsedS");
      outTrackErr = new DoubleLogEntry(log, "TempoDiag/TrackingErrorM");
      outExpErr = new DoubleLogEntry(log, "TempoDiag/ExpectedErrorM");
      outReplanFailed = new BooleanLogEntry(log, "TempoDiag/Seq/ReplanFailed");
      outReplans = new IntegerLogEntry(log, "TempoDiag/Seq/Replans");
      outSegment = new IntegerLogEntry(log, "TempoDiag/Seq/CurrentSegment");
      outContacts = new IntegerLogEntry(log, "TempoDiag/WallContactEvents");
    }

    void sample(SimSession sim, Pose2d pose) {
      timeUs += 20_000;
      outElapsed.append(autoElapsed.get(), timeUs);
      outReplans.append(replans.get(), timeUs);
      outReplanFailed.append(replanFailed.get(), timeUs);
      outSegment.append(segment.get(), timeUs);
      outContacts.append(sim.container().trackingMonitor().contactEvents(), timeUs);
      if ("DRIVING".equals(phase.get())) {
        Pose2d[] plan = plannedPath.get();
        double nearest = Double.MAX_VALUE;
        for (Pose2d p : plan) {
          nearest = Math.min(nearest, p.getTranslation().getDistance(pose.getTranslation()));
        }
        if (plan.length > 0) {
          outTrackErr.append(nearest, timeUs);
        }
        outExpErr.append(target.get().getTranslation().getDistance(pose.getTranslation()), timeUs);
      }
    }

    /** a few disabled-time samples: AutoElapsed resets are what split runs in the report. */
    void betweenRuns() {
      for (int i = 0; i < 5; i++) {
        timeUs += 20_000;
        outElapsed.append(0.0, timeUs);
      }
    }
  }
}
