// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.diag;

import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.Replanner;
import com.tempo.Tempo;
import com.tempo.internal.CorePose;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.subsystems.drive.Drive;
import java.io.IOException;
import java.io.PrintWriter;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/**
 * tracking diagnostic for Tempo's follower ({@link Replanner}) against a kinematic plant. The
 * perfect plant executes the commanded chassis velocity, isolating planner and follower error from
 * physics simulation. The lagged plant measures the effect of delayed drivetrain response.
 *
 * <p>for each representative leg it logs, per 20 ms tick: the planned/commanded speed (|chassis
 * velocity| Tempo asks for), the actual speed achieved, and the cross-track error to the planned
 * path. It runs two plants:
 *
 * <ul>
 *   <li><b>perfect</b>: actual = commanded exactly (isolates the follower/planner; error here is
 *       pure Tempo).
 *   <li><b>lagged</b>: a clean first-order velocity lag (tau = 0.12 s), a realistic-but-simple
 *       drivetrain with none of maple-sim's quirks, to show how much a benign plant lags.
 * </ul>
 *
 * <p>run: {@code ./gradlew test --tests "frc.robot.diag.TrackingDiagnosticTest"}. CSVs are written
 * to {@code build/tracking-diag/}.
 */
public class TrackingDiagnosticTest {

  private static final double DT = 0.02;
  private static final double MAX_T = 30.0;
  private static final double LAG_TAU = 0.12;

  @BeforeAll
  static void configure() {
    // no maple-sim, no WPILib HAL; just the Tempo core (native lib) + the real robot config.
    // These scenarios use the bundled pack's open top lane. The measured field
    // fixture's red-far trench cap closes that lane.
    com.tempo.Tempo.useGamePackForTesting(
        com.tempo.GamePack.bundled(com.tempo.GamePacks.REBUILT_2026));
    Tempo.configure(Drive.tempoConfig());
  }

  @AfterAll
  static void teardown() {
    Tempo.resetForTesting();
  }

  // the bundled pack's hub-column gaps are about 1.234 m wide, clearing the 0.88 m robot
  // footprint (0.7 m frame plus 0.09 m bumpers) by about 0.354 m. Bump Y placement in this
  // pack is approximate; these lane tests do not validate a physical field layout.
  @Test
  void topLaneCrossing() {
    run(
        "top-lane-crossing",
        new Pose2d(2.0, 7.42, new Rotation2d(0.0)),
        new Translation2d(14.5, 7.42),
        Rotation2d.kZero);
  }

  @Test
  void bottomLaneCrossing() {
    run(
        "bottom-lane-crossing",
        new Pose2d(14.5, 0.62, new Rotation2d(0.0)),
        new Translation2d(2.0, 0.62),
        Rotation2d.kZero);
  }

  @Test
  void curvature() {
    // a straight leg in the open: shortest path => straight (this is why open-field autos look
    // straight). A leg whose straight line would cut through the bundled "hub" obstacle
    // (x 4.0-5.2, y 3.4-4.7): the planner must bow around it => a curve.
    reportCurvature(
        "OPEN straight (6.5,6)->(10.5,6)",
        new Pose2d(6.5, 6.0, new Rotation2d(0)),
        new Translation2d(10.5, 6.0));
    reportCurvature(
        "AROUND hub (3.0,4.05)->(6.5,4.05)",
        new Pose2d(3.0, 4.05, new Rotation2d(0)),
        new Translation2d(6.5, 4.05));
    reportCurvature(
        "diagonal (2,6.5)->(8.27,4.03)",
        new Pose2d(2.0, 6.5, new Rotation2d(0)),
        new Translation2d(8.27, 4.03));
  }

  @Test
  void replanOnDisturbance() {
    // Drive a clear leg; partway, SHOVE the robot 1.5 m off the path (simulating hitting something
    // / a big push). The replanner should detect tracking error > 0.25 m and re-route from the new
    // pose. Detect it two ways: tracking error vs the *current* trajectory should collapse right
    // after the replan tick, and the planned path's start should jump to the shoved pose.
    Replanner r =
        Replanner.build(
            Tempo.pack(),
            Tempo.config(),
            Alliance.BLUE,
            Rotation2d.kZero,
            new Pose2d(2.0, 7.42, new Rotation2d(0.0)),
            new Translation2d(14.5, 7.42),
            0.0);
    Pose2d pose = new Pose2d(2.0, 7.42, new Rotation2d(0.0));
    double t = 0;
    boolean shoved = false, completed = false;
    double errBeforeReplan = -1, errAfterReplan = -1;
    Pose2d planStartBefore = null, planStartAfter = null;
    while (t < 25) {
      if (r.isComplete(t)) {
        completed = true;
        break;
      }
      if (!shoved && pose.getX() > 6.0) {
        Pose2d[] before = r.plannedPoses(5);
        planStartBefore = before != null && before.length > 0 ? before[0] : null;
        pose =
            new Pose2d(
                pose.getX(),
                pose.getY() - 1.5,
                new Rotation2d(pose.getRotation().getRadians())); // shove off-path
        errBeforeReplan = r.trackingErrorM(pose, t); // vs the OLD path (~1.5 m)
        ChassisSpeeds cmd = r.tick(pose, t); // this tick should trigger the replan
        errAfterReplan = r.trackingErrorM(pose, t); // vs the (possibly new) path
        Pose2d[] after = r.plannedPoses(5);
        planStartAfter = after != null && after.length > 0 ? after[0] : null;
        pose = step(pose, cmd);
        shoved = true;
        t += DT;
        continue;
      }
      pose = step(pose, r.tick(pose, t));
      t += DT;
    }
    r.close();
    System.out.printf("%n===== replan-on-disturbance =====%n");
    System.out.printf("  tracking error right after a 1.5 m shove: %.2f m%n", errBeforeReplan);
    System.out.printf(
        "  tracking error after the replan tick:      %.2f m   %s%n",
        errAfterReplan,
        errAfterReplan < 0.30 ? "<-- REPLANNED (re-routed from new pose)" : "<-- NOT replanned");
    if (planStartBefore != null && planStartAfter != null) {
      System.out.printf(
          "  planned-path start moved: (%.1f,%.1f) -> (%.1f,%.1f)%n",
          planStartBefore.getX(),
          planStartBefore.getY(),
          planStartAfter.getX(),
          planStartAfter.getY());
    }
    System.out.printf("  recovered & completed to the goal: %s%n", completed);
    assertTrue(errAfterReplan >= 0, "no shove happened");
  }

  @Test
  void stuckRobot() {
    // the robot is physically stuck (frozen on the path), e.g. wedged against a wall. Time keeps
    // advancing and the replanner re-routes in place, so is_complete (time-based) never fires. The
    // core's stuck watchdog now catches this: after ~STALL_TIMEOUT (0.75s)
    // commanded-but-not-moving,
    // isStalled() latches true, so the wrapper can fail the segment instead of spinning forever.
    System.out.printf("%n===== stuck robot (frozen on path at x=4.0, goal x=14.5) =====%n");
    System.out.printf("   %5s | %10s | %9s | %s%n", "t(s)", "cmd |v|", "moved", "isStalled");
    System.out.printf(
        "   %5s-+-%10s-+-%9s-+-%s%n", "-----", "----------", "---------", "---------");
    Replanner r =
        Replanner.build(
            Tempo.pack(),
            Tempo.config(),
            Alliance.BLUE,
            Rotation2d.kZero,
            new Pose2d(2.0, 7.42, new Rotation2d(0.0)),
            new Translation2d(14.5, 7.42),
            0.0);
    Pose2d stuck =
        new Pose2d(
            4.0, 7.42, new Rotation2d(0.0)); // frozen on the path, wedged against an obstacle
    double t = 0, stalledAt = -1;
    int tick = 0;
    boolean printedLatch = false;
    while (t < 1.5) {
      ChassisSpeeds cmd = r.tick(stuck, t); // robot never moves, no matter what's commanded
      boolean now = r.isStalled();
      if (now && stalledAt < 0) {
        stalledAt = t;
      }
      boolean latchTick = now && !printedLatch; // always print the exact tick it flips
      if (tick % 5 == 0 || latchTick) {
        System.out.printf(
            "   %5.2f | %7.2f m/s | %6.2f m | %s%n",
            t,
            Math.hypot(cmd.vxMetersPerSecond, cmd.vyMetersPerSecond),
            0.0,
            now ? "TRUE  <-- segment will be failed" : "false");
        if (latchTick) {
          printedLatch = true;
        }
      }
      tick++;
      t += DT;
    }
    boolean stalled = r.isStalled();
    r.close();
    System.out.printf(
        "  => isStalled() latched at t=%.2fs: commanded ~full speed but 0 m of progress.%n",
        stalledAt);

    // CONTRAST: an identical leg where the robot actually executes the commands (genuinely
    // progresses) must never be flagged, proving the watchdog keys on no-progress, not on time.
    Replanner r2 =
        Replanner.build(
            Tempo.pack(),
            Tempo.config(),
            Alliance.BLUE,
            Rotation2d.kZero,
            new Pose2d(2.0, 7.42, new Rotation2d(0.0)),
            new Translation2d(14.5, 7.42),
            0.0);
    Pose2d moving = new Pose2d(2.0, 7.42, new Rotation2d(0.0));
    boolean everStalledMoving = false;
    for (double tm = 0; tm < 1.5; tm += DT) {
      moving = step(moving, r2.tick(moving, tm)); // execute the command -> robot advances
      everStalledMoving |= r2.isStalled();
    }
    r2.close();
    System.out.printf(
        "  contrast: same leg, robot drives normally to x=%.2f -> isStalled()=%s (never flagged)%n",
        moving.getX(), everStalledMoving);

    assertTrue(stalled, "core stuck watchdog should flag a wedged robot");
    assertTrue(
        stalledAt > 0 && stalledAt < 2.0, "stall should trip within ~1s, got t=" + stalledAt);
    assertTrue(!everStalledMoving, "a normally-moving robot must never be flagged stalled");
  }

  private Pose2d step(Pose2d pose, ChassisSpeeds cmd) {
    double h = pose.getRotation().getRadians(), cos = Math.cos(h), sin = Math.sin(h);
    double vxF = cmd.vxMetersPerSecond * cos - cmd.vyMetersPerSecond * sin;
    double vyF = cmd.vxMetersPerSecond * sin + cmd.vyMetersPerSecond * cos;
    return new Pose2d(
        pose.getX() + vxF * DT,
        pose.getY() + vyF * DT,
        new Rotation2d(h + cmd.omegaRadiansPerSecond * DT));
  }

  /** Print the planned-path curvature (total turning + max deviation from the straight chord). */
  private void reportCurvature(String name, Pose2d start, Translation2d end) {
    Pose2d[] p;
    try {
      Replanner r =
          Replanner.build(
              Tempo.pack(), Tempo.config(), Alliance.BLUE, Rotation2d.kZero, start, end, 0.0);
      p = r.plannedPoses(60);
      r.close();
    } catch (RuntimeException e) {
      System.out.printf("  [curve] %-34s -> BUILD THREW: %s%n", name, e.getMessage());
      return;
    }
    if (p == null || p.length < 3) {
      System.out.printf("  [curve] %-34s -> EMPTY PATH (%d pts)%n", name, p == null ? 0 : p.length);
      return;
    }
    double turning = 0;
    for (int i = 1; i < p.length - 1; i++) {
      double a = Math.atan2(p[i].getY() - p[i - 1].getY(), p[i].getX() - p[i - 1].getX());
      double b = Math.atan2(p[i + 1].getY() - p[i].getY(), p[i + 1].getX() - p[i].getX());
      turning += Math.abs(Math.IEEEremainder(b - a, 2 * Math.PI));
    }
    double x0 = p[0].getX(),
        y0 = p[0].getY(),
        x1 = p[p.length - 1].getX(),
        y1 = p[p.length - 1].getY();
    double L = Math.hypot(x1 - x0, y1 - y0), maxDev = 0;
    for (Pose2d q : p) {
      if (L > 0)
        maxDev =
            Math.max(
                maxDev, Math.abs((x1 - x0) * (y0 - q.getY()) - (x0 - q.getX()) * (y1 - y0)) / L);
    }
    System.out.printf(
        "  [curve] %-34s -> %2d pts, turning=%5.1f deg, maxDev=%.2f m  %s%n",
        name,
        p.length,
        Math.toDegrees(turning),
        maxDev,
        maxDev > 0.15 ? "<-- CURVED" : "(straight)");
  }

  @Test
  void diagonalToNeutral() {
    run(
        "diagonal-to-neutral",
        new Pose2d(2.0, 6.5, new Rotation2d(0.0)),
        new Translation2d(8.27, 4.03),
        Rotation2d.kZero);
  }

  @Test
  void goToPoseViaComposerPerfect() {
    // the exact teleop go-to-pose command path: Composer.startAt(pose).resetOdometry(false)
    // .to(Pose2d(3,3,0)) -> TempoAuto (phase machine + segment tolerance + stall watchdog), but
    // driven by a perfect plant (robot executes the command exactly; no maple-sim). If the raw
    // Replanner (goToPoseLeg) reaches the target but this wanders, the bug is in the auto/composer
    // layer, not physics.
    System.out.printf("%n===== go-to-pose via Composer->TempoAuto (perfect plant) =====%n");
    Composer definition =
        Composer.startAt(
                new edu.wpi.first.math.geometry.Pose2d(
                    9.79, 5.43, edu.wpi.first.math.geometry.Rotation2d.fromDegrees(28)))
            .resetOdometry(false)
            .to(
                new edu.wpi.first.math.geometry.Pose2d(
                    3.0, 3.0, edu.wpi.first.math.geometry.Rotation2d.kZero));
    try (com.tempo.TempoAuto auto = runtimeForDiagnostic(definition)) {

      Pose2d[] plan = CorePose.toWpi(auto.coordination().plannedPoses(5));
      if (plan != null) {
        for (Pose2d p : plan) {
          System.out.printf(
              "     plan (%6.2f,%6.2f,%4.0f)%n",
              p.getX(), p.getY(), Math.toDegrees(p.getRotation().getRadians()));
        }
      }

      Pose2d pose = new Pose2d(9.79, 5.43, new Rotation2d(Math.toRadians(28)));
      double t = 0;
      boolean completed = false;
      int tick = 0;
      String lastPhase = "";
      while (t < 15) {
        if (auto.isComplete(t)) {
          completed = true;
          break;
        }
        // tick and drain command queues in TempoCommand.execute() order.
        ChassisSpeeds cmd = auto.tick(pose, t);
        pose = step(pose, cmd); // perfect plant
        auto.coordination().drainPendingScheduleCommands();

        com.tempo.TempoAuto.Phase phase = auto.phase();
        if (phase == com.tempo.TempoAuto.Phase.PRE_BLOCKING
            || phase == com.tempo.TempoAuto.Phase.POST_BLOCKING) {
          if (auto.coordination().drainPendingBlockingCommands().isEmpty()) {
            auto.coordination().notifyBlockingDone(t);
          }
        } else if (phase == com.tempo.TempoAuto.Phase.DRIVING) {
          com.tempo.internal.AutoCoordination leg = auto.coordination();
          if (leg.hasCurrentLeg()) {
            double transTol =
                leg.currentTranslationToleranceM() != null
                    ? leg.currentTranslationToleranceM()
                    : Tempo.config().defaultTranslationToleranceM();
            double rotTol =
                leg.currentRotationToleranceRad() != null
                    ? leg.currentRotationToleranceRad()
                    : Tempo.config().defaultRotationToleranceRad();
            com.tempo.internal.Point2d target = auto.coordination().currentSegmentTarget();
            double dist = Math.hypot(pose.getX() - target.xM(), pose.getY() - target.yM());
            boolean transOk = dist <= transTol;
            boolean rotOk = true;
            java.util.OptionalDouble tgtOpt = auto.coordination().currentTargetHeadingRad();
            Double tgtHdg = tgtOpt.isPresent() ? tgtOpt.getAsDouble() : null;
            if (tgtHdg != null) {
              double e =
                  Math.abs(
                      Math.atan2(
                          Math.sin(pose.getRotation().getRadians() - tgtHdg),
                          Math.cos(pose.getRotation().getRadians() - tgtHdg)));
              rotOk = e <= rotTol;
            }
            if (transOk && rotOk) {
              auto.coordination().notifySegmentArrivedByTolerance(t);
            } else {
              boolean stalled = auto.wedged();
              boolean timedOut =
                  leg.currentFailCaseTimeoutS() != null
                      && auto.coordination().currentSegmentElapsedS(t)
                          >= leg.currentFailCaseTimeoutS();
              if (stalled || timedOut) {
                auto.coordination().notifySegmentFailed(t);
              }
            }
          }
        }

        if (!phase.toString().equals(lastPhase) || tick % 15 == 0) {
          Pose2d tgt = auto.expectedPose(t);
          System.out.printf(
              "  t=%.2f pose=(%6.2f,%6.2f,%4.0f) |cmd|=%.2f tgt=(%.2f,%.2f) seg=%d stalled=%b %s%n",
              t,
              pose.getX(),
              pose.getY(),
              Math.toDegrees(pose.getRotation().getRadians()),
              Math.hypot(cmd.vxMetersPerSecond, cmd.vyMetersPerSecond),
              tgt == null ? -9 : tgt.getX(),
              tgt == null ? -9 : tgt.getY(),
              auto.coordination().currentSegment(),
              auto.wedged(),
              phase);
          lastPhase = phase.toString();
        }
        tick++;
        t += DT;
      }
      double err = Math.hypot(pose.getX() - 3.0, pose.getY() - 3.0);
      System.out.printf(
          "  RESULT completed=%b finalPose=(%.2f,%.2f,%.0f) errToTarget=%.3f m%n",
          completed,
          pose.getX(),
          pose.getY(),
          Math.toDegrees(pose.getRotation().getRadians()),
          err);
    }
  }

  /** Diagnostic-only inspection seam; robot code executes Composer through Setlist. */
  private static com.tempo.TempoAuto runtimeForDiagnostic(Composer definition) {
    try {
      java.lang.reflect.Method method = Composer.class.getDeclaredMethod("newRuntimeForTesting");
      method.setAccessible(true);
      return (com.tempo.TempoAuto) method.invoke(definition);
    } catch (ReflectiveOperationException e) {
      throw new IllegalStateException("could not lower Composer diagnostic runtime", e);
    }
  }

  @Test
  void goToPoseLeg() {
    // the exact teleop go-to-pose leg: far downfield (9.79,5.43,28deg) -> (3,3,0deg), which the
    // planner routes around the hub (down through the bottom gap). Perfect plant => is the
    // follower/planner able to complete its own plan, or is the wander/give-up purely maple-sim's
    // detuned steer?
    run(
        "go-to-pose (9.79,5.43)->(3,3)",
        new Pose2d(9.79, 5.43, new Rotation2d(Math.toRadians(28))),
        new Translation2d(3.0, 3.0),
        Rotation2d.kZero);
  }

  /** Drive one Replanner leg with both a perfect and a lagged kinematic plant; log + assert. */
  private void run(String name, Pose2d start, Translation2d end, Rotation2d rot) {
    Result perfect = simulate(name, start, end, rot, false);
    Result lagged = simulate(name, start, end, rot, true);

    System.out.printf("%n===== %s =====%n", name);
    System.out.printf(
        "Tempo PLAN (perfect plant): completed=%s  time=%.2fs  topSpeed=%.2f m/s  meanSpeed=%.2f m/s%n",
        perfect.completed, perfect.timeS, perfect.maxSpeed, perfect.meanSpeed);
    System.out.printf(
        "  follower cross-track error (perfect): max=%.3f m  mean=%.3f m   (pure Tempo, no physics)%n",
        perfect.maxError, perfect.meanError);
    System.out.printf(
        "  lagged plant (tau=%.2fs): cross-track max=%.3f m mean=%.3f m  speed shortfall mean=%.2f m/s%n",
        LAG_TAU, lagged.maxError, lagged.meanError, lagged.meanSpeedShortfall);

    // Pure-Tempo sanity: with a perfect plant the follower should hug its own plan tightly. If this
    // fails, the problem is Tempo (planner/follower), not maple-sim.
    assertTrue(perfect.completed, name + ": Tempo follower did not complete its own plan");
    assertTrue(
        perfect.maxError < 0.30,
        name + ": pure-Tempo follower cross-track error too high (" + perfect.maxError + " m)");
  }

  /**
   * a scenario name turned into a filename that is legal on every platform. Scenario names read
   * like {@code go-to-pose (9.79,5.43)->(3,3)}, and Windows forbids {@code < > : " / \ | ? *} in
   * filenames, so the arrow alone made this diagnostic throw InvalidPathException there while
   * working fine on Linux. Collapses every reserved character (plus whitespace) to '_' and trims
   * the trailing dots/spaces Windows also refuses.
   */
  private static String csvFileName(String name) {
    String safe = name.replaceAll("[<>:\"/\\\\|?*\\s]+", "_").replaceAll("[. ]+$", "");
    return (safe.isEmpty() ? "scenario" : safe) + ".csv";
  }

  private record Result(
      boolean completed,
      double timeS,
      double maxSpeed,
      double meanSpeed,
      double maxError,
      double meanError,
      double meanSpeedShortfall) {}

  private Result simulate(
      String name, Pose2d start, Translation2d end, Rotation2d rot, boolean lag) {
    Replanner r =
        Replanner.build(Tempo.pack(), Tempo.config(), Alliance.BLUE, rot, start, end, 0.0);
    Pose2d pose = start;
    double vx = 0, vy = 0; // robot-frame achieved velocity (for the lagged plant)
    double t = 0;
    double maxSpeed = 0, sumSpeed = 0, maxErr = 0, sumErr = 0, sumShortfall = 0;
    int n = 0;
    boolean completed = false;

    PrintWriter csv = null;
    try {
      if (!lag) {
        Path dir = Path.of("build", "tracking-diag");
        Files.createDirectories(dir);
        csv = new PrintWriter(Files.newBufferedWriter(dir.resolve(csvFileName(name))));
        csv.println("t,plannedSpeed,actualSpeed,crossTrackError,x,y");
      }

      while (t < MAX_T) {
        if (r.isComplete(t)) {
          completed = true;
          break;
        }
        ChassisSpeeds cmd = r.tick(pose, t); // robot-frame commanded velocity (Tempo's plan)
        double plannedSpeed = Math.hypot(cmd.vxMetersPerSecond, cmd.vyMetersPerSecond);
        double err = r.trackingErrorM(pose, t);

        // Plant: perfect executes the command exactly; lagged slews toward it.
        if (lag) {
          double a = DT / (LAG_TAU + DT);
          vx += a * (cmd.vxMetersPerSecond - vx);
          vy += a * (cmd.vyMetersPerSecond - vy);
        } else {
          vx = cmd.vxMetersPerSecond;
          vy = cmd.vyMetersPerSecond;
        }
        double actualSpeed = Math.hypot(vx, vy);

        double h = pose.getRotation().getRadians();
        double cos = Math.cos(h), sin = Math.sin(h);
        double vxF = vx * cos - vy * sin;
        double vyF = vx * sin + vy * cos;
        pose =
            new Pose2d(
                pose.getX() + vxF * DT,
                pose.getY() + vyF * DT,
                new Rotation2d(h + cmd.omegaRadiansPerSecond * DT));

        maxSpeed = Math.max(maxSpeed, plannedSpeed);
        sumSpeed += plannedSpeed;
        maxErr = Math.max(maxErr, err);
        sumErr += err;
        sumShortfall += Math.max(0, plannedSpeed - actualSpeed);
        n++;
        if (csv != null) {
          csv.printf(
              "%.3f,%.3f,%.3f,%.4f,%.3f,%.3f%n",
              t, plannedSpeed, actualSpeed, err, pose.getX(), pose.getY());
        }
        t += DT;
      }
    } catch (IOException e) {
      throw new RuntimeException(e);
    } finally {
      if (csv != null) csv.close();
      r.close();
    }
    return new Result(
        completed,
        t,
        maxSpeed,
        n > 0 ? sumSpeed / n : 0,
        maxErr,
        n > 0 ? sumErr / n : 0,
        n > 0 ? sumShortfall / n : 0);
  }
}
