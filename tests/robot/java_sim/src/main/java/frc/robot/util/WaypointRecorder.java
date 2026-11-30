// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * Author a Tempo route by driving it: park the robot, press record, repeat, then press dump and
 * paste the printed snippet into {@link frc.robot.auto.tempo.TempoRoutines}.
 *
 * <p>the pose supplier is {@code RobotState.getEstimatedPose()}, matching the follower's pose
 * source: maple-sim ground truth on SIMBOT and the vision-corrected estimate on the real robot.
 *
 * <p>captures are also published as a {@code Pose2d[]} so AdvantageScope draws them on the field.
 */
public class WaypointRecorder {
  private final Supplier<Pose2d> poseSupplier;
  private final List<Pose2d> captured = new ArrayList<>();

  public WaypointRecorder(Supplier<Pose2d> poseSupplier) {
    this.poseSupplier = poseSupplier;
  }

  /** allows recording while the disabled robot is positioned by hand. */
  public Command recordCommand() {
    return Commands.runOnce(this::record).ignoringDisable(true).withName("Record Waypoint");
  }

  public Command dumpCommand() {
    return Commands.runOnce(this::dump).ignoringDisable(true).withName("Dump Waypoints");
  }

  public void record() {
    Pose2d pose = poseSupplier.get();
    captured.add(pose);
    System.out.println("[Waypoints] #" + captured.size() + "  " + leg(pose));
    publish();
  }

  /** Prints the full snippet and clears, so the next press starts a fresh route. */
  public void dump() {
    System.out.println(snippet(captured));
    captured.clear();
    publish();
  }

  public List<Pose2d> captured() {
    return List.copyOf(captured);
  }

  private void publish() {
    Logger.recordOutput("Waypoints/Poses", captured.toArray(new Pose2d[0]));
    Logger.recordOutput("Waypoints/Count", captured.size());
    Logger.recordOutput("Waypoints/Snippet", snippet(captured));
  }

  /**
   * the paste-ready Composer chain. Shape matches the {@code workshop()} / {@code from()} helpers
   * in TempoRoutines: blue-frame authoring, alliance mirroring at runtime, odometry reset at the
   * start and HALF speed. Static generation requires no HAL.
   */
  public static String snippet(List<Pose2d> poses) {
    if (poses.isEmpty()) {
      return "// [Waypoints] nothing recorded yet.";
    }
    StringBuilder out = new StringBuilder();
    out.append("\n// Recorded route (")
        .append(poses.size())
        .append(poses.size() == 1 ? " waypoint" : " waypoints")
        .append(")\n");
    out.append("Composer.startAt(").append(leg(poses.get(0))).append(")\n");
    out.append("    .originAlliance(Alliance.BLUE)\n");
    out.append("    .resetOdometry(true)\n");
    out.append("    .speed(Speed.HALF)");
    for (int i = 1; i < poses.size(); i++) {
      out.append("\n    .to(").append(leg(poses.get(i))).append(")");
    }
    out.append(";\n");
    return out.toString();
  }

  /**
   * one pose as Java source, rounded to millimetres and tenths of a degree. {@link Locale#ROOT}
   * preserves decimal points in comma-decimal locales; {@code new Pose2d(3,142, ...)} would parse
   * as separate arguments.
   */
  public static String leg(Pose2d pose) {
    return String.format(
        Locale.ROOT,
        "new Pose2d(%.3f, %.3f, Rotation2d.fromDegrees(%.1f))",
        pose.getX(),
        pose.getY(),
        pose.getRotation().getDegrees());
  }
}
