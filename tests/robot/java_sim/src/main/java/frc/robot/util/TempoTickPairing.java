// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArraySubscriber;
import edu.wpi.first.networktables.StructSubscriber;
import edu.wpi.first.networktables.TimestampedDouble;
import edu.wpi.first.networktables.TimestampedObject;

/**
 * Pairs what Tempo published for one tick with what the robot did on that tick.
 *
 * <p>{@code TempoTopics} publishes each tick's topics as the route's loop ends, so the values a
 * reader earlier in the loop sees can be from an earlier tick than the drive command it holds now.
 * Every topic one tick sets carries the same NetworkTables timestamp, and {@code Tempo/TickTime}
 * carries the robot clock of that tick. {@link #latest()} reads the newest tick whose setpoint and
 * reference share that timestamp, and {@link #pair(double)} finds the loop this monitor recorded
 * right after that tick: the first loop recorded later than the tick, whose predecessor was
 * recorded at or before it. Its drive command is the one that tick produced and its pose the one
 * the monitor compared it with, so one tick's values are never compared with another's.
 */
public final class TempoTickPairing {
  /** what Tempo published for one tick, read coherently. */
  public record Sample(
      double tickTimeS, long stamp, ChassisSpeeds setpoint, Pose2d target, Pose2d[] path) {}

  /** what the monitor recorded on one loop. */
  public record Loop(double timeS, Pose2d actual, ChassisSpeeds commanded) {}

  private final DoubleSubscriber tickTime;
  private final StructSubscriber<ChassisSpeeds> setpoint;
  private final StructSubscriber<Pose2d> target;
  private final StructArraySubscriber<Pose2d> plannedPath;
  private final Loop[] loops;
  private int newest = -1;
  private int count;
  private double lastPairedTickS = Double.NaN;

  /** reads Tempo's topics on {@code nt} and keeps the last {@code history} loops. */
  public TempoTickPairing(NetworkTableInstance nt, int history) {
    tickTime = nt.getDoubleTopic("Tempo/TickTime").subscribe(Double.NaN);
    setpoint =
        nt.getStructTopic("Tempo/Setpoint", ChassisSpeeds.struct).subscribe(new ChassisSpeeds());
    target = nt.getStructTopic("Tempo/TargetPose", Pose2d.struct).subscribe(Pose2d.kZero);
    plannedPath =
        nt.getStructArrayTopic("Tempo/PlannedPath", Pose2d.struct).subscribe(new Pose2d[0]);
    loops = new Loop[history];
  }

  /** forget every loop and tick: a new run starts. */
  public void reset() {
    newest = -1;
    count = 0;
    lastPairedTickS = Double.NaN;
  }

  /** record this loop: its clock, the robot's pose and the drive command it holds. */
  public void record(Loop loop) {
    newest = (newest + 1) % loops.length;
    loops[newest] = loop;
    count = Math.min(count + 1, loops.length);
  }

  /**
   * the newest tick whose setpoint and reference carry its timestamp, with the polyline that stood
   * on it, or null while none does: before Tempo publishes, or between one tick's topics and the
   * next.
   */
  public Sample latest() {
    for (int attempt = 0; attempt < 3; attempt++) {
      TimestampedDouble time = tickTime.getAtomic();
      if (time.timestamp == 0 || Double.isNaN(time.value)) {
        return null;
      }
      TimestampedObject<ChassisSpeeds> speeds = setpoint.getAtomic();
      TimestampedObject<Pose2d> reference = target.getAtomic();
      TimestampedObject<Pose2d[]> path = plannedPath.getAtomic();
      if (speeds.timestamp == time.timestamp
          && reference.timestamp == time.timestamp
          && path.timestamp <= time.timestamp) {
        return new Sample(time.value, time.timestamp, speeds.value, reference.value, path.value);
      }
    }
    return null;
  }

  /**
   * the loop recorded right after the tick at {@code tickTimeS}, or null when that tick was paired
   * already or falls outside the loops held.
   */
  public Loop pair(double tickTimeS) {
    if (count < 2 || tickTimeS == lastPairedTickS) {
      return null;
    }
    for (int back = 0; back < count - 1; back++) {
      Loop after = loops[Math.floorMod(newest - back, loops.length)];
      Loop before = loops[Math.floorMod(newest - back - 1, loops.length)];
      if (before.timeS() <= tickTimeS && tickTimeS < after.timeS()) {
        lastPairedTickS = tickTimeS;
        return after;
      }
    }
    return null;
  }
}
