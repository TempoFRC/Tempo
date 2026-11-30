// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static edu.wpi.first.units.Units.Meters;

import com.tempo.Alliance;
import com.tempo.Angles;
import com.tempo.Arrival;
import com.tempo.Composer;
import com.tempo.Region;
import com.tempo.Speed;
import com.tempo.Terrain;
import com.tempo.Zone;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.function.Supplier;

/**
 * the follower benchmark's routes: this example's routines, two match autos after the team's
 * PathPlanner autos, and autos that turn the square footprint through large heading changes. The
 * geometry matches the hardware bench's autos with every mechanism hook removed, so a run measures
 * driving alone. Each entry builds a fresh {@link Composer}, since the benchmark drives one route
 * several times.
 */
final class BenchRoutes {
  private static final Translation2d HUB = new Translation2d(4.6265, 4.0346);
  private static final Pose2d WORKSHOP_START = pose(3.58, 4.03, 0);
  private static final Pose2d START_BLUE_CENTER = pose(1.75, 4.03, 0);
  private static final Pose2d START_BLUE_RIGHT = pose(1.5, 1.5, 0);
  private static final Pose2d NEUTRAL_FAR = pose(8.27, 4.03, 0);

  /**
   * routes measured but left out of the summary rows. Bump Cross stalls on maple-sim's bump overlay
   * under every follower (the crossing needs about 1.8 m/s at the ascending face), so its error is
   * the bump's, not the follower's.
   */
  static final java.util.Set<String> SUMMARY_EXCLUDED = java.util.Set.of("Bump Cross");

  /** this example's routines, laid out on its own field; the rest use the bundled pack. */
  private static final java.util.Set<String> EXAMPLE_ROUTINES =
      java.util.Set.of(
          "Hub Backout",
          "Box Drill",
          "Avoid Weave",
          "Aim Triangle",
          "Straight Sprint",
          "Smooth Weave",
          "Trigger Gauntlet",
          "Keep-In Patrol",
          "Bump Cross");

  private BenchRoutes() {}

  /**
   * the point leg {@code leg} of {@code route} faces, or null when the leg follows a heading
   * profile: every leg of Aim Triangle and the last leg of Trigger Gauntlet face the hub
   */
  static Translation2d aimPoint(String route, int leg) {
    if (route.equals("Aim Triangle") || (route.equals("Trigger Gauntlet") && leg == 2)) {
      return HUB;
    }
    return null;
  }

  static boolean onExamplePack(String route) {
    return EXAMPLE_ROUTINES.contains(route);
  }

  /** name -> route builder, in report order. */
  static Map<String, Supplier<Composer>> all() {
    Map<String, Supplier<Composer>> routes = new LinkedHashMap<>();
    routes.put("Hub Backout", BenchRoutes::hubBackout);
    routes.put("Box Drill", BenchRoutes::boxDrill);
    routes.put("Avoid Weave", BenchRoutes::avoidWeave);
    routes.put("Aim Triangle", BenchRoutes::aimTriangle);
    routes.put("Straight Sprint", BenchRoutes::straightSprint);
    routes.put("Smooth Weave", BenchRoutes::smoothWeave);
    routes.put("Trigger Gauntlet", BenchRoutes::triggerGauntlet);
    routes.put("Keep-In Patrol", BenchRoutes::keepInPatrol);
    routes.put("Bump Cross", BenchRoutes::bumpCross);
    routes.put("Midline Arc", BenchRoutes::midlineArc);
    routes.put("Full Sweep Out", BenchRoutes::fullSweepOut);
    routes.put("Full Sweep Back", BenchRoutes::fullSweepBack);
    routes.put("Field Midline", BenchRoutes::fieldMidline);
    routes.put("Spin Circuit", BenchRoutes::spinCircuit);
    routes.put("Corridor Spin", BenchRoutes::corridorSpin);
    routes.put("Spin Steps", BenchRoutes::spinSteps);
    routes.put("Cross-Field Spin", BenchRoutes::crossFieldSpin);
    routes.put("Snug Spin", BenchRoutes::snugSpin);
    return routes;
  }

  private static Composer hubBackout() {
    return from(WORKSHOP_START)
        .speed(Speed.HALF)
        .to(2.95, 4.03, Angles.deg(0))
            .arrival(Arrival.STOP)
            .limits(0.3, 1.5, 3.0)
        .to(2.60, 4.03, Rotation2d.kPi);
  }

  private static Composer boxDrill() {
    return from(WORKSHOP_START)
        .speed(Speed.HALF)
        .to(2.70, 4.03, Angles.deg(0))
            .arrival(Arrival.STOP)
        .to(2.70, 4.60, Angles.deg(90))
            .arrival(Arrival.STOP)
        .to(3.25, 4.60, Angles.deg(180))
            .arrival(Arrival.STOP)
        .to(3.25, 4.03, Angles.deg(0))
            .arrival(Arrival.STOP);
  }

  private static Composer avoidWeave() {
    return from(WORKSHOP_START)
        .avoid(Region.circle(2.95, 4.03, 0.20))
        .speed(Speed.HALF)
        .to(2.35, 4.03, Angles.deg(0))
            .arrival(Arrival.STOP)
        .to(3.45, 4.03, Angles.deg(0))
            .arrival(Arrival.STOP);
  }

  private static Composer aimTriangle() {
    return from(WORKSHOP_START)
        .speed(Speed.HALF)
        .to(2.65, 4.55)
            .aimTarget(HUB)
            .arrival(Arrival.through(0.3))
        .to(2.65, 3.55)
            .aimTarget(HUB)
            .arrival(Arrival.through(0.3))
        .to(3.35, 4.03)
            .aimTarget(HUB)
            .arrival(Arrival.STOP);
  }

  private static Composer straightSprint() {
    return from(pose(2.90, 1.30, Math.PI / 2))
        .speed(Speed.FULL)
        .to(2.90, 6.80, Angles.deg(90))
            .arrival(Arrival.STOP);
  }

  private static Composer smoothWeave() {
    return from(START_BLUE_CENTER)
        .speed(Speed.CAREFUL)
        .to(2.60, 5.80)
            .arrival(Arrival.through(0.6))
        .to(3.40, 4.60)
            .arrival(Arrival.through(0.6))
        .to(3.30, 2.30)
            .arrival(Arrival.through(0.6))
        .to(2.20, 1.50)
            .arrival(Arrival.STOP);
  }

  private static Composer triggerGauntlet() {
    return from(START_BLUE_CENTER)
        .speed(Speed.CAREFUL)
        .to(2.0, 5.5)
        .to(2.0, 2.5)
        .to(2.60, 4.03)
            .aimTarget(HUB);
  }

  private static Composer keepInPatrol() {
    return from(START_BLUE_RIGHT)
        .avoid(Region.circle(2.0, 4.03, 0.6))
        .speed(Speed.HALF)
        .to(3.3, 1.5)
            .stayWithin(Zone.named("allianceZone"))
            .arrival(Arrival.through(0.8))
        .to(3.3, 6.5)
            .stayWithin(Zone.named("allianceZone"));
  }

  private static Composer bumpCross() {
    return from(START_BLUE_CENTER)
        .speed(Speed.FULL)
        .to(3.30, 5.55)
            .arrival(Arrival.through(0.8))
        .to(5.60, 5.55)
            .cross(Terrain.named("bumpLeft").crossingDepth(Meters.of(1)))
        .to(NEUTRAL_FAR);
  }

  private static Composer midlineArc() {
    return from(pose(4.41, 7.44, 0))
        .speed(Speed.FULL)
        .to(6.04, 7.44)
            .arrival(Arrival.through(0.5))
        .to(7.59, 6.45, Angles.deg(80))
            .arrival(Arrival.through(0.5))
        .to(7.97, 4.53, Angles.deg(90))
            .arrival(Arrival.through(0.5))
        .to(6.6, 4.65, Angles.deg(-80))
            .arrival(Arrival.through(0.5))
        .to(6.12, 7.39, Angles.deg(0))
            .arrival(Arrival.through(0.5))
        .to(3.14, 7.2)
            .arrival(Arrival.through(0.5))
        .to(2.59, 5.08, Angles.deg(-30))
            .arrival(Arrival.STOP);
  }

  private static Composer fullSweepOut() {
    return from(pose(4.39, 7.38, 0))
        .speed(Speed.FULL)
        .to(8.33, 7.38)
            .arrival(Arrival.through(0.6))
        .to(8.33, 0.99)
            .arrival(Arrival.STOP);
  }

  private static Composer fullSweepBack() {
    return from(pose(8.33, 0.99, 0))
        .speed(Speed.FULL)
        .to(5.9, 0.7)
            .arrival(Arrival.through(0.6))
        .to(3.2, 0.7)
            .arrival(Arrival.through(0.6))
        .to(2.6, 2.6, Angles.deg(30))
            .arrival(Arrival.STOP);
  }

  private static Composer fieldMidline() {
    return from(pose(3.3, 6.65, 0))
        .speed(Speed.FULL)
        .to(6.3, 6.65)
            .arrival(Arrival.through(0.5))
        .to(7.7, 5.4, Angles.deg(90))
            .arrival(Arrival.STOP)
        .to(6.4, 5.25, Angles.deg(180))
            .arrival(Arrival.STOP)
        .to(3.3, 5.25)
            .arrival(Arrival.through(0.5))
        .to(2.7, 4.6, Angles.deg(-30))
            .arrival(Arrival.STOP);
  }

  private static Composer spinCircuit() {
    return from(pose(2.4, 2.2, 0))
        .speed(Speed.CAREFUL)
        .to(3.3, 2.6, Angles.deg(150))
            .arrival(Arrival.STOP)
        .to(3.2, 5.5, Angles.deg(-60))
            .arrival(Arrival.STOP)
        .to(2.2, 6.9, Angles.deg(120))
            .arrival(Arrival.STOP)
        .to(1.9, 4.9, Angles.deg(-150))
            .arrival(Arrival.STOP)
        .to(2.0, 3.0, Angles.deg(45))
            .arrival(Arrival.STOP)
        .to(3.0, 4.03, Angles.deg(180))
            .arrival(Arrival.STOP)
        .to(2.6, 1.6, Angles.deg(0))
            .arrival(Arrival.STOP);
  }

  private static Composer corridorSpin() {
    return from(pose(2.6, 2.0, 0))
        .speed(Speed.CAREFUL)
        .to(3.4, 0.68, Angles.deg(90))
            .arrival(Arrival.STOP)
        .to(6.0, 0.68)
            .arrival(Arrival.through(0.5))
        .to(6.8, 3.2, Angles.deg(-90))
            .arrival(Arrival.STOP)
        .to(6.4, 7.38, Angles.deg(0))
            .arrival(Arrival.STOP)
        .to(3.6, 7.38)
            .arrival(Arrival.through(0.5))
        .to(2.7, 5.2, Angles.deg(180))
            .arrival(Arrival.STOP);
  }

  private static Composer spinSteps() {
    return from(pose(7.0, 2.5, 0))
        .speed(Speed.CAREFUL)
        .to(7.6, 3.2, Angles.deg(180))
            .arrival(Arrival.STOP)
        .to(8.4, 3.2, Angles.deg(0))
            .arrival(Arrival.STOP)
        .to(9.0, 4.0, Angles.deg(-90))
            .arrival(Arrival.STOP)
        .to(8.4, 4.8, Angles.deg(90))
            .arrival(Arrival.STOP)
        .to(7.6, 4.8, Angles.deg(180))
            .arrival(Arrival.STOP)
        .to(7.0, 5.5, Angles.deg(0))
            .arrival(Arrival.STOP);
  }

  private static Composer crossFieldSpin() {
    return from(pose(2.4, 6.2, 0))
        .speed(Speed.CAREFUL)
        .to(7.2, 7.35, Angles.deg(150))
            .arrival(Arrival.STOP)
        .to(7.4, 0.75, Angles.deg(-60))
            .arrival(Arrival.STOP)
        .to(2.6, 0.75, Angles.deg(90))
            .arrival(Arrival.STOP)
        .to(2.8, 5.6, Angles.deg(-90))
            .arrival(Arrival.STOP);
  }

  private static Composer snugSpin() {
    return from(pose(2.2, 2.2, 0))
        .speed(Speed.CAREFUL)
        .to(3.358, 3.8, Angles.deg(45))
            .arrival(Arrival.STOP)
        .to(1.797, 3.75, Angles.deg(135))
            .arrival(Arrival.STOP)
        .to(3.54, 4.2, Angles.deg(0))
            .arrival(Arrival.STOP)
        .to(1.615, 4.2, Angles.deg(90))
            .arrival(Arrival.STOP)
        .to(3.358, 4.4, Angles.deg(-45))
            .arrival(Arrival.STOP)
        .to(2.4, 2.4, Angles.deg(0))
            .arrival(Arrival.STOP);
  }

  private static Pose2d pose(double x, double y, double headingRad) {
    return new Pose2d(x, y, new Rotation2d(headingRad));
  }

  private static Composer from(Pose2d start) {
    return Composer.startAt(start).originAlliance(Alliance.BLUE).resetOdometry(true);
  }
}
