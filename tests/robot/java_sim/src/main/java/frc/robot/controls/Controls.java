// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.controls;

import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/**
 * what the driver wants, not which button they pressed.
 *
 * <p>Robot code binds to intent ({@code controls.intake()}, never {@code controller.a()}), so
 * changing controller, layout, or hardware is a new implementation of this interface and nothing
 * else in the robot moves. Every layout needs a sim variant too, since a simulated joystick reports
 * its axes in a different order than the real one.
 *
 * <p>Actions a layout does not offer return {@link #never()} rather than null, so bindings are
 * always safe to write.
 */
public interface Controls {

  double getForward();

  double getStrafe();

  double getTurn();

  Trigger resetGyro();

  Trigger lockWheels();

  Trigger intake();

  Trigger stowIntake();

  Trigger spit();

  Trigger shoot();

  Trigger shootBackup();

  Trigger stowHood();

  Trigger unclog();

  Trigger forceFerryLeft();

  Trigger forceFerryRight();

  Trigger goToPose();

  /** capture the robot's current pose as an auto waypoint; see {@code WaypointRecorder}. */
  Trigger recordWaypoint();

  /** Print the recorded waypoints as a Composer chain and start over. */
  Trigger dumpWaypoints();

  /** whether the driver's controller is actually plugged in. */
  default boolean driverConnected() {
    return true;
  }

  default void rumbleDriver(double value) {}

  default void clearRumble() {
    rumbleDriver(0.0);
  }

  /** called every robot loop; override to log or to poll layout state. */
  default void periodic() {}

  /** a trigger that never fires, for actions a layout does not bind. */
  static Trigger never() {
    return new Trigger(() -> false);
  }

  static void rumble(GenericHID hid, double value) {
    hid.setRumble(GenericHID.RumbleType.kBothRumble, value);
  }
}
