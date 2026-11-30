// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.auto.tempo;

import com.tempo.Tempo;
import frc.robot.subsystems.drive.Drive;

/**
 * binds Tempo to the drivetrain.
 *
 * <p>Call once from RobotContainer after Drive is constructed. Drive itself knows nothing about any
 * auto provider, so swapping Tempo for PathPlanner or Choreo is a change to that one call.
 */
public final class TempoSetup {

  private TempoSetup() {}

  public static void configureDrive(Drive drive) {
    // select the field pack, apply the robot description, and wire the drive.
    // the Rust core owns sequencing; unsupported routes fail at freeze during robotInit.
    // runVelocityRaw: the follower is closed-loop; the teleop speed multiplier
    // must not rescale it. The measured robot-relative speeds let a route, or
    // the leg after an arriveWith command, start from the robot's motion
    // within its limits instead of from rest.
    Tempo.configure(
        drive::getPose,
        drive::setPose,
        drive::getMeasuredChassisSpeeds,
        drive::runVelocityRaw,
        Drive.tempoConfig(),
        drive);
    // the Tempo/ topics the tracking monitor and the simulation tests read.
    TempoTopics.install();
  }
}
