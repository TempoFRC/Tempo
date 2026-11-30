// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.auto.tempo;

import com.tempo.logging.TempoLogging;
import com.tempo.logging.TempoReplan;
import com.tempo.logging.TempoState;
import com.tempo.logging.TempoTiming;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTablesJNI;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.Timer;

/**
 * publishes the Tempo values the tracking monitor and the simulation tests read, under {@code
 * Tempo/}, through Tempo's logging consumers.
 *
 * <p>{@code Tempo/TargetPose} is the planned pose while a leg drives; on a loop with none, such as
 * one held for a {@code runBefore}, it repeats the last one, or the robot's pose as the run
 * started.
 *
 * <p>Every value one loop hands over is set at one NetworkTables timestamp, taken when the loop's
 * first value (the robot pose) arrives, and {@code Tempo/TickTime} goes last, at that timestamp,
 * with the robot clock of the loop. A reader that finds a value at the timestamp of {@code
 * Tempo/TickTime} knows which loop it came from ({@code TempoTickPairing}).
 */
public final class TempoTopics {
  // a loop that follows the last one by more than this starts a new run, whose clock
  // Tempo/AutoElapsed counts from.
  private static final double NEW_RUN_GAP_S = 0.1;
  private static final PubSubOption[] STAMPED = {PubSubOption.keepDuplicates(true)};

  private final StructPublisher<ChassisSpeeds> setpoint;
  private final StructPublisher<Pose2d> targetPose;
  private final StructArrayPublisher<Pose2d> plannedPath;
  private final StringPublisher phase;
  private final IntegerPublisher currentSegment;
  private final IntegerPublisher replans;
  private final BooleanPublisher replanFailed;
  private final DoublePublisher autoElapsed;
  private final DoublePublisher tickTime;
  private long stamp;
  private double loopS = Double.NaN;
  private double runStartS = Double.NaN;
  private long replanCount;
  // the reference Tempo/TargetPose carries: the planned pose while a leg drives, else the last
  // one, or the robot's pose as its run started.
  private Pose2d target;
  private boolean targetSet;

  private TempoTopics(NetworkTableInstance nt) {
    setpoint = nt.getStructTopic("Tempo/Setpoint", ChassisSpeeds.struct).publish(STAMPED);
    targetPose = nt.getStructTopic("Tempo/TargetPose", Pose2d.struct).publish(STAMPED);
    plannedPath = nt.getStructArrayTopic("Tempo/PlannedPath", Pose2d.struct).publish(STAMPED);
    phase = nt.getStringTopic("Tempo/Phase").publish(STAMPED);
    currentSegment = nt.getIntegerTopic("Tempo/CurrentSegment").publish(STAMPED);
    replans = nt.getIntegerTopic("Tempo/Replans").publish(STAMPED);
    replanFailed = nt.getBooleanTopic("Tempo/ReplanFailed").publish(STAMPED);
    autoElapsed = nt.getDoubleTopic("Tempo/AutoElapsed").publish(STAMPED);
    tickTime = nt.getDoubleTopic("Tempo/TickTime").publish(STAMPED);
  }

  /** publish the topics from every route that starts from now on. */
  public static void install() {
    TempoTopics topics = new TempoTopics(NetworkTableInstance.getDefault());
    TempoLogging.pose(topics::loopStarted)
        .speeds(speeds -> topics.setpoint.set(speeds, topics.stamp))
        .plannedPose(topics::plannedPose)
        .path(path -> topics.plannedPath.set(path, topics.stamp))
        .state(topics::state)
        .replans(topics::replan)
        .timing(topics::loopEnded)
        .apply();
  }

  private void loopStarted(Pose2d robotPose) {
    stamp = NetworkTablesJNI.now();
    double now = Timer.getTimestamp();
    if (Double.isNaN(loopS) || now - loopS > NEW_RUN_GAP_S) {
      runStartS = now;
      target = robotPose;
      replanCount = 0;
      replans.set(0, stamp);
      replanFailed.set(false, stamp);
    }
    loopS = now;
    targetSet = false;
  }

  private void plannedPose(Pose2d pose) {
    target = pose;
    targetSet = true;
    targetPose.set(pose, stamp);
  }

  private void state(TempoState state) {
    phase.set(state.phase().toString(), stamp);
    currentSegment.set(state.waypoint(), stamp);
  }

  private void replan(TempoReplan replan) {
    if (replan.installed()) {
      replans.set(++replanCount, stamp);
    } else {
      replanFailed.set(true, stamp);
    }
  }

  private void loopEnded(TempoTiming timing) {
    if (!targetSet) {
      targetPose.set(target, stamp);
    }
    autoElapsed.set(loopS - runStartS, stamp);
    tickTime.set(loopS, stamp);
  }
}
