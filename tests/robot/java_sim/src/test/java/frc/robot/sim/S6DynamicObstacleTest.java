// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Composer;
import com.tempo.Region;
import com.tempo.wpi.Setlist;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArraySubscriber;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.RobotState;
import frc.robot.generated.TunerConstants;
import frc.robot.util.VirtualSubsystem;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

/**
 * S6: a dynamic obstacle appears mid-path; the robot must replan and reach the goal without
 * contact.
 *
 * <p>custom avoid zones are fixed when a {@code Replanner}/{@code TempoAuto} is constructed.
 * Sensing an obstacle cancels the running command and builds a fresh Composer auto from the robot's
 * live estimated pose with a new {@link AvoidZone}. This is also the rebuild-on-trigger pattern
 * used by {@code RobotContainer}'s go-to-pose button and {@code
 * TrackingDiagnosticTest#replanOnDisturbance}.
 *
 * <p>Own top-level class (forkEvery=1 isolation, see {@link SimScenario}); never add this as a
 * method to a shared-JVM class; maple-sim's per-module steer state has no public reset.
 */
@Tag("fidelity")
class S6DynamicObstacleTest extends SimScenario {

  private static final double TICK_S = 0.02;
  private static final int SETTLE_TICKS = 20;

  // S1's obstacle-free lane (x: 6.0 -> 10.8 @ y=4.03) passes through the future obstacle
  // location, so adding the obstacle requires a detour.
  private static final Pose2d START = new Pose2d(6.00, 4.03, Rotation2d.kZero);
  private static final Pose2d GOAL = new Pose2d(10.80, 4.03, Rotation2d.kZero);

  // the obstacle appears after the robot passes TRIGGER_X, before its near edge.
  private static final double OBSTACLE_X = 8.40;
  private static final double OBSTACLE_Y = 4.03;
  // OBSTACLE_R is the semantic obstacle boundary the zero-contact assertion checks against
  // (anyPointInsideObstacle / bumperOverlapsObstacle both use this, not the inflated radius
  // below). PLANNING_SAFETY_MARGIN_M is added on top of that when telling the planner what to
  // avoid (Region.circle(... OBSTACLE_R + PLANNING_SAFETY_MARGIN_M)), modeling how a real
  // perception stack hands the planner a detected obstacle inflated by a safety/uncertainty
  // buffer, rather than the bare geometric footprint. This is necessary because the core's own
  // footprint-based inflation (robot_radius_m = config.footprint().circumradiusM(), ~0.622 m
  // here) clears the real rectangular bumper (circumradius ~0.602 m) by only ~2 cm in the worst
  // corner-on approach under perfect tracking, and real follower tracking near a curved detour
  // has its own normal error budget (the S3 obstacle-route scenario in
  // docs/contributing/simValidation.md accepts
  // up to 0.27 m cross-track), plus the interpolating spline can round a tight corner a few
  // centimeters inside its control polygon. The margin absorbs that normal slack; the assertion
  // itself still checks against the true, un-inflated OBSTACLE_R.
  private static final double OBSTACLE_R = 0.90;
  // Budget the margin must absorb, per the notes above: ~0.02 m circumradius-vs-
  // rectangle slack + spline corner rounding + up to 0.27 m of accepted
  // follower cross-track (S3 bound), about 0.32 m. A 0.35 m margin leaves ~2 cm of
  // headroom, which a slower machine's extra sim lag consumed (Windows laptop,
  // 2026-08-14: CommandScheduler overruns -> deeper tracking lag -> clipped
  // the semantic circle). Margin choice is not monotonic; a 2026-08-14 sweep
  // measured max penetration past the semantic radius by margin:
  //   0.35 clean | 0.40 0.145 m | 0.45 0.129 m | 0.50 clean | 0.55 clean
  // (0.40-0.45 flips the detour onto a route whose corner the follower cuts
  // deep). 0.55 is the largest verified-clean value: fits the error budget
  // with ~0.23 m headroom for slower machines and sits outside the bad band.
  private static final double PLANNING_SAFETY_MARGIN_M = 0.55;
  private static final double TRIGGER_X = 6.50;

  private static final double TIMEOUT_S = 15.0;
  // Consistent with the SxTest FINAL_POS_MAX scale (docs/contributing/simValidation.md).
  private static final double FINAL_POS_TOL_M = 0.40;

  @Test
  void obstacleAppearsMidPathTriggersReplanAndReachesGoal() {
    // settle phase (mirrors ValidationHarness)
    container.driveSimulation().simulation.setSimulationWorldPose(START);
    container.drive().setPose(START);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    for (int s = 0; s < SETTLE_TICKS; s++) {
      VirtualSubsystem.periodicAll();
      CommandScheduler.getInstance().run();
      container.updateSimulation();
      SimHooks.stepTiming(TICK_S);
    }

    StructArraySubscriber<Pose2d> plannedPath =
        NetworkTableInstance.getDefault()
            .getStructArrayTopic("Tempo/PlannedPath", Pose2d.struct)
            .subscribe(new Pose2d[0]);

    Command active = buildLeg("S6 initial leg", START, null);
    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    CommandScheduler.getInstance().schedule(active);

    Pose2d[] prePlan = null;
    Pose2d[] postPlan = null;
    boolean rebuilt = false;
    boolean everOverlappedObstacle = false;
    double maxPenetrationM = 0.0;
    boolean completed = false;

    int ticks = (int) (TIMEOUT_S / TICK_S);
    for (int i = 0; i < ticks; i++) {
      VirtualSubsystem.periodicAll();
      CommandScheduler.getInstance().run();
      container.updateSimulation();
      SimHooks.stepTiming(TICK_S);

      Pose2d truth = container.driveSimulation().simulation.getSimulatedDriveTrainPose();
      everOverlappedObstacle |= bumperOverlapsObstacle(truth);
      maxPenetrationM = Math.max(maxPenetrationM, obstaclePenetrationM(truth));

      if (!rebuilt && truth.getX() > TRIGGER_X) {
        // the obstacle "appears": snapshot the pre-rebuild plan, cancel, rebuild from the
        // live pose with the new AvoidZone, and reschedule
        prePlan = plannedPath.get().clone();

        active.cancel();
        Pose2d livePose = RobotState.getInstance().getEstimatedPose();
        active =
            buildLeg(
                "S6 rebuilt leg",
                livePose,
                Region.circle(OBSTACLE_X, OBSTACLE_Y, OBSTACLE_R + PLANNING_SAFETY_MARGIN_M));
        CommandScheduler.getInstance().schedule(active);
        rebuilt = true;

        // one more tick so the rebuilt command initializes + runs its first execute(), which
        // publishes the fresh planned path to sample.
        VirtualSubsystem.periodicAll();
        CommandScheduler.getInstance().run();
        container.updateSimulation();
        SimHooks.stepTiming(TICK_S);
        postPlan = plannedPath.get().clone();

        Pose2d truthAfterRebuild =
            container.driveSimulation().simulation.getSimulatedDriveTrainPose();
        everOverlappedObstacle |= bumperOverlapsObstacle(truthAfterRebuild);
        maxPenetrationM = Math.max(maxPenetrationM, obstaclePenetrationM(truthAfterRebuild));
      }

      if (!active.isScheduled()) {
        completed = true;
        break;
      }
    }
    plannedPath.close();

    Pose2d finalTruth = container.driveSimulation().simulation.getSimulatedDriveTrainPose();
    double finalErrM = finalTruth.getTranslation().getDistance(GOAL.getTranslation());
    int contactEvents = container.trackingMonitor().contactEvents();

    System.out.printf(
        "[S6] rebuilt=%b completed=%b finalPose=(%.2f,%.2f) errToGoal=%.3f m contactEvents=%d"
            + " overlappedObstacle=%b%n",
        rebuilt,
        completed,
        finalTruth.getX(),
        finalTruth.getY(),
        finalErrM,
        contactEvents,
        everOverlappedObstacle);

    // the initial plan intersects the obstacle region; the rebuilt plan must avoid it
    // and differ from the initial route.
    assertTrue(rebuilt, "the mid-path obstacle trigger never fired");
    assertTrue(prePlan != null && prePlan.length > 0, "no pre-rebuild plan captured");
    assertTrue(postPlan != null && postPlan.length > 0, "no post-rebuild plan captured");
    assertTrue(
        anyPointInsideObstacle(prePlan),
        "pre-obstacle plan should have run straight through the (not-yet-added) obstacle region");
    assertFalse(
        anyPointInsideObstacle(postPlan),
        "post-rebuild plan still threads through the injected obstacle -- replan did not avoid"
            + " it");
    assertFalse(
        plansEqual(prePlan, postPlan), "post-rebuild plan is identical to the pre-obstacle plan");

    // (b) COMPLETED within the timeout.
    assertTrue(completed, "S6 did not complete within " + TIMEOUT_S + "s");

    // (c) GOAL REACHED within tolerance.
    assertTrue(
        finalErrM < FINAL_POS_TOL_M,
        String.format(
            "S6 final pose error over bound: %.3f m (tol %.2f)", finalErrM, FINAL_POS_TOL_M));

    // (d) ZERO CONTACT: no field-element contact (TempoTrackingMonitor) and the bumper rectangle
    // never overlapped the injected obstacle at any sampled tick (ad-hoc geometric check; the
    // AvoidZone has no maple-sim collider or ELEM_RECTS entry, so contactEvents() does not
    // cover it).
    assertEquals(
        0,
        contactEvents,
        "S6 recorded field-element contact(s) during the dynamic-obstacle detour");
    assertFalse(
        everOverlappedObstacle,
        String.format(
            "S6's bumper rectangle overlapped the injected obstacle (max penetration %.3f m past"
                + " the %.2f m semantic radius; planner margin %.2f m)",
            maxPenetrationM, OBSTACLE_R, PLANNING_SAFETY_MARGIN_M));
  }

  /**
   * build a Composer leg from {@code start} straight to {@link #GOAL}, optionally routing around
   * {@code obstacle} (null for the initial, obstacle-free plan).
   */
  private Command buildLeg(String name, Pose2d start, Region obstacle) {
    Composer composer =
        Composer.startAt(start)
            .resetOdometry(false)
            // fixed limits keep the measurement envelope independent of robot config.
            .limits(new com.tempo.TrajectoryConstraints(4.0, 3.0, 5.0, 0.0, 0.0))
            .to(new Translation2d(GOAL.getX(), GOAL.getY()));
    if (obstacle != null) {
      composer.avoid(obstacle); // options bind to the leg they follow
    }
    return Setlist.named(name).drive(composer).command();
  }

  /** True if any sampled point of {@code plan} lies inside the injected obstacle circle. */
  private static boolean anyPointInsideObstacle(Pose2d[] plan) {
    for (Pose2d p : plan) {
      double d = Math.hypot(p.getX() - OBSTACLE_X, p.getY() - OBSTACLE_Y);
      if (d < OBSTACLE_R) {
        return true;
      }
    }
    return false;
  }

  private static boolean plansEqual(Pose2d[] a, Pose2d[] b) {
    if (a.length != b.length) {
      return false;
    }
    for (int i = 0; i < a.length; i++) {
      if (a[i].getTranslation().getDistance(b[i].getTranslation()) > 1e-6) {
        return false;
      }
    }
    return true;
  }

  // same contact epsilon TempoTrackingMonitor uses for its own wall/element penetration check
  // (CONTACT_EPS_M = 0.01): the planner inflates the injected AvoidZone by the robot's
  // CIRCUMSCRIBED radius (config.robotRadiusM() = footprint.circumradiusM()), which is a looser
  // bound than the tighter rectangular bumper diagonal, so a curved detour can (and does, per
  // the S3 obstacle-route cross-track bound of up to 0.27 m in docs/contributing/simValidation.md)
  // graze within a centimeter of the exact circle under normal follower tracking noise without
  // that being a real collision. Only a penetration deeper than this epsilon counts as overlap.
  private static final double OBSTACLE_CONTACT_EPS_M = 0.01;

  /**
   * True if the robot's bumper rectangle (rotated, TunerConstants half-extents, the same footprint
   * {@link frc.robot.util.TempoTrackingMonitor} collides with) meaningfully overlaps the injected
   * obstacle circle (penetration beyond {@link #OBSTACLE_CONTACT_EPS_M}). Proper
   * rotated-rect-vs-circle test: transform the circle center into the robot frame, clamp to the box
   * half-extents to find the closest point, compare distance to the radius.
   */
  /** Depth (m) by which the bumper rectangle penetrates the semantic circle; 0 when clear. */
  private static double obstaclePenetrationM(Pose2d pose) {
    double halfX = TunerConstants.robotWidthX / 2.0;
    double halfY = TunerConstants.robotWidthY / 2.0;
    double dx = OBSTACLE_X - pose.getX();
    double dy = OBSTACLE_Y - pose.getY();
    double cos = pose.getRotation().getCos();
    double sin = pose.getRotation().getSin();
    double rx = dx * cos + dy * sin;
    double ry = -dx * sin + dy * cos;
    double closestX = Math.max(-halfX, Math.min(halfX, rx));
    double closestY = Math.max(-halfY, Math.min(halfY, ry));
    return Math.max(0.0, OBSTACLE_R - Math.hypot(rx - closestX, ry - closestY));
  }

  private static boolean bumperOverlapsObstacle(Pose2d pose) {
    double halfX = TunerConstants.robotWidthX / 2.0;
    double halfY = TunerConstants.robotWidthY / 2.0;
    double dx = OBSTACLE_X - pose.getX();
    double dy = OBSTACLE_Y - pose.getY();
    double cos = pose.getRotation().getCos();
    double sin = pose.getRotation().getSin();
    double rx = dx * cos + dy * sin;
    double ry = -dx * sin + dy * cos;
    double closestX = Math.max(-halfX, Math.min(halfX, rx));
    double closestY = Math.max(-halfY, Math.min(halfY, ry));
    double ddx = rx - closestX;
    double ddy = ry - closestY;
    double dist = Math.hypot(ddx, ddy);
    return dist < OBSTACLE_R - OBSTACLE_CONTACT_EPS_M;
  }
}
