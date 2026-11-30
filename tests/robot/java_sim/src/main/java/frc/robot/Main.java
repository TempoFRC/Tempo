// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;

/** JVM entry point; robot initialization belongs in the class passed to {@code startRobot}. */
public final class Main {
  private Main() {}

  /** starts the robot through WPILib's initialization sequence. */
  public static void main(String... args) {
    RobotBase.startRobot(Robot::new);
  }
}
