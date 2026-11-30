// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.auto.tempo;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Seconds;

import com.tempo.Alliance;
import com.tempo.Angles;
import com.tempo.Arrival;
import com.tempo.Auto;
import com.tempo.Composer;
import com.tempo.Condition;
import com.tempo.Control;
import com.tempo.Region;
import com.tempo.Speed;
import com.tempo.TempoCommand;
import com.tempo.Terrain;
import com.tempo.Zone;
import com.tempo.wpi.Pose;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.FieldConstants;
import frc.robot.auto.AutoProvider;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.superstructure.Superstructure;
import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Tempo test routines exercise individual planning and command-integration behaviors.
 *
 * <p>everything is authored in the <b>blue</b> frame; {@code originAlliance(BLUE)} mirrors it for
 * red at runtime.
 *
 * <p><b>Workshop set</b> ("Workshop: ..." + "Hub Backout"): every one starts at the same pose
 * (front bumper against the hub's west point, center at (3.51, 4.03), facing +x), so one tape mark
 * on the floor sets up all four. They stay inside roughly x in [2.2, 3.6], y in [3.2, 4.9]: about
 * 1.4 m of backing-out room and ±0.9 m of side room. Speeds are HALF.
 *
 * <p><b>Half-field set</b> ("Half: ..."): blue half (x ≤ ~8.2), each targeting a feature:
 * straight-line speed envelope, merged smooth junctions, command triggers, keep-in + avoid, and
 * terrain crossing.
 */
public class TempoRoutines implements AutoProvider {
  private static final Translation2d HUB =
      new Translation2d(
          FieldConstants.Hub.topCenterPoint.getX(), FieldConstants.Hub.topCenterPoint.getY());

  /**
   * workshop start: front bumper flat against the hub's west wall. The official AprilTag layout
   * places the wall at x = 4.0219; a hexagonal approximation gives 3.9286. The 2026-08-14 field
   * check uses robot center = 4.0219 - 0.44 = (3.58, 4.03), facing +x.
   */
  private static final Pose WORKSHOP_START = Pose.at(3.58, 4.03).heading(0);

  private final Drive drive;
  private final Intake intake;
  private final Superstructure superstructure;

  /** Offered by name in the Tempo editor's command list. */
  @TempoCommand private final Command intakeCommand;

  public TempoRoutines(Drive drive, Intake intake, Superstructure superstructure) {
    this.drive = drive;
    this.intake = intake;
    this.superstructure = superstructure;
    this.intakeCommand = intake.intakeCommand();
  }

  @Override
  public String name() {
    return "Tempo";
  }

  @Override
  public Map<String, Command> routines() {
    Map<String, Command> routines = new LinkedHashMap<>();
    composers().forEach((label, route) -> routines.put(label, route.command()));
    return routines;
  }

  @Override
  public Map<String, Auto> autos() {
    return new LinkedHashMap<>(composers());
  }

  /** every routine, fresh, by label. */
  private Map<String, Composer> composers() {
    Map<String, Composer> routines = new LinkedHashMap<>();
    routines.put("Hub Backout", hubBackout());
    routines.put("Workshop: Box Drill", boxDrill());
    routines.put("Workshop: Avoid Weave", avoidWeave());
    routines.put("Workshop: Aim Triangle", aimTriangle());
    routines.put("Half: Straight Sprint", straightSprint());
    routines.put("Half: Smooth Weave", smoothWeave());
    routines.put("Half: Trigger Gauntlet", triggerGauntlet());
    routines.put("Half: Keep-In Patrol", keepInPatrol());
    routines.put("Half: Bump Cross", bumpCross());
    return routines;
  }

  // workshop set

  /**
   * start nose against the hub inside the alliance zone, back straight out two feet, then spin 180
   * in place. The bumper rectangle sweeps a 0.60 m half-diagonal when rotating, so the robot holds
   * heading until it has backed clear of the hub. The 2026-08-08 sweep observed corner contact when
   * rotating at a tower-adjacent start pose.
   */
  private Composer hubBackout() {
    return Composer.startAt(WORKSHOP_START)
        .originAlliance(Alliance.BLUE)
        .resetOdometry(true)
        // back out ~2 ft holding heading 0; do not rotate against the hub.
        .speed(Speed.HALF)
        .to(2.95, 4.03, Angles.deg(0))
            .arrival(Arrival.STOP)
        // the spin needs time, not distance: heading slews at 2.5 rad/s, so a slow
        // 0.35 m leg buys the ~1.5 s window.
        .limits(0.3, 1.5, 3.0)
        .to(2.60, 4.03, Rotation2d.kPi);
  }

  /**
   * TESTS: stop-junction chaining, per-corner heading targets, and repeatability. Four HALF legs
   * tracing a ~0.8 x 0.6 m rectangle with a full stop and a new facing at each corner. Run it twice
   * back-to-back in the workshop: the second lap's corners should land on the first lap's tape
   * marks.
   */
  private Composer boxDrill() {
    // East corners at 3.25: the rotating bumper sweeps a 0.60 m half-diagonal and
    // must clear the hub wall at 4.00.
    return workshop()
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

  /**
   * TESTS: custom avoid regions and the planner's clearance math in tight quarters. Backs away from
   * the hub, then weaves around a 0.20 m "cone" at (2.95, 4.03); put a real cone there in the
   * workshop; the robot should bow around it with ~0.62 m of clearance (its own footprint radius)
   * and never touch it. The return leg forces the detour in the opposite direction.
   */
  private Composer avoidWeave() {
    return workshop()
        .avoid(Region.circle(2.95, 4.03, 0.20))
        .speed(Speed.HALF)
        .to(2.35, 4.03, Angles.deg(0))
            .arrival(Arrival.STOP)
        .to(3.45, 4.03, Angles.deg(0))
            .arrival(Arrival.STOP);
  }

  /**
   * TESTS: reactive toward-point aims while translating. Drives a small triangle while always
   * facing the hub point; the heading should track smoothly through every leg, never snapping.
   * Watch the robot in the workshop: the nose stays locked on the hub through both direction
   * changes.
   */
  private Composer aimTriangle() {
    return workshop()
        .speed(Speed.HALF)
        .to(2.65, 4.55)
            .aimTarget(HUB)
            .arrival(Arrival.through(0.3))
        .to(2.65, 3.55)
            .aimTarget(HUB)
            .arrival(Arrival.through(0.3))
        // 3.35, not closer: the hub's inflated boundary (west face 4.0005 + 0.622 m
        // circumradius) starts at x = 3.378; a goal east of that is refused outright.
        .to(3.35, 4.03)
            .aimTarget(HUB)
            .arrival(Arrival.STOP);
  }

  // half-field set

  /**
   * TESTS: the raw speed envelope. Full acceleration to cruise to full braking on one straight
   * line, with nothing else in play. A 5.5 m north-south sprint along the open west lane. The
   * baseline every other routine's timing is judged against; also the ControlPathPinsTest target.
   */
  private Composer straightSprint() {
    return Composer.startAt(Pose.at(2.90, 1.30).heading(Math.PI / 2))
        .originAlliance(Alliance.BLUE)
        .resetOdometry(true)
        .speed(Speed.FULL)
        .to(2.90, 6.80, Angles.deg(90))
            .arrival(Arrival.STOP);
  }

  /**
   * TESTS: smooth-junction merging. Three through-arrival legs that should fuse into one flowing
   * plan with velocity carried through both interior waypoints (watch Tempo/Replans stay flat and
   * the speed never dip to zero mid-route).
   */
  private Composer smoothWeave() {
    return from("startBlueCenter")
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

  /**
   * TESTS: the trigger vocabulary end to end on a real scheduler. runBefore, run over a window and
   * at a progress fraction, zone entry/exit conditions, runAfter, and the giveUpAfter fail-case
   * (which should not fire on a healthy run). Console prints record each firing and its order.
   */
  private Composer triggerGauntlet() {
    return from("startBlueCenter")
        .speed(Speed.CAREFUL)
        .to(Pose.named("pickupBlueLeft"))
            .runBefore(Commands.print("[Gauntlet] runBefore: leg 1 armed"))
            .run(0, 1, intakeCommand)
            .run(Condition.progress(0.5), Commands.print("[Gauntlet] leg 1 half-way"))
            .runAfter(Commands.print("[Gauntlet] leg 1 arrived"))
        .to(Pose.named("pickupBlueRight"))
            .run(Condition.exited("allianceZone"), Commands.print("[Gauntlet] left the alliance zone"))
            .run(
                Condition.entered("allianceZone"),
                Commands.print("[Gauntlet] back in the alliance zone"))
            .giveUpAfter(Seconds.of(8))
            .runOnFailure(Commands.print("[Gauntlet] FAIL-CASE FIRED: should not happen"))
        .to(2.60, 4.03)
            .aimTarget(HUB)
            .runAfter(Commands.print("[Gauntlet] done"));
  }

  /**
   * TESTS: keep-in regions plus a custom avoid region at once. Patrols the alliance-zone boundary;
   * the keep-in applies to the footprint, so the robot should shave the x = 4.02 line by half a
   * width without ever poking out, while bowing around the avoid circle on the way.
   */
  private Composer keepInPatrol() {
    return from("startBlueRight")
        .avoid(Region.circle(2.0, 4.03, 0.6))
        .speed(Speed.HALF)
        // Trench walls with west face x = 3.952 have an inflated boundary at 3.33.
        // a waypoint at 3.3 clears it; one at 3.4 is refused.
        .to(3.3, 1.5)
            .stayWithin(Zone.named("allianceZone"))
            .arrival(Arrival.through(0.8))
        .to(3.3, 6.5)
            .stayWithin(Zone.named("allianceZone"));
  }

  /**
   * TESTS: terrain crossings + background replanning + standard control law. Stages west of the
   * left ramp, crosses on a dedicated pure-x leg (squared-up, full run-up; the sim's bump is an
   * energy model and needs ~1.8 m/s of field-x speed at the edge to crest), and parks just past it.
   * covers .cross() under a real scheduler and reproduces the standing #4 crest-margin flake.
   */
  private Composer bumpCross() {
    return from("startBlueCenter")
        .speed(Speed.FULL)
        .control(Control.standard())
        // Stage at 3.30 with a through-arrival: the crossing needs ~1.8 m/s at the
        // edge. Standing #4 crest-margin repro; a wedge here is the margin.
        .to(3.30, 5.55)
            .arrival(Arrival.through(0.8))
        .to(5.60, 5.55)
            .replanning(new com.tempo.config.ReplanningConfigs().openingFirst(true))
        // "bumpLeft" must match the deployed pack's id.
        .cross(Terrain.named("bumpLeft").crossingDepth(Meters.of(1)))
        // Through-legs merge into one plan. The final down-and-right target maintains
        // crossing speed; a target directly ahead can produce a crest-wedging profile.
        .to(Pose.named("neutralFar"));
  }

  // helpers

  /** Workshop-set start: one tape mark serves every "Workshop:" routine plus Hub Backout. */
  private static Composer workshop() {
    return Composer.startAt(WORKSHOP_START).originAlliance(Alliance.BLUE).resetOdometry(true);
  }

  /** Blue-frame start with alliance mirroring and odometry reset, the same for every routine. */
  private static Composer from(String startPose) {
    return Composer.startAt(Pose.named(startPose))
        .originAlliance(Alliance.BLUE)
        .resetOdometry(true);
  }
}
