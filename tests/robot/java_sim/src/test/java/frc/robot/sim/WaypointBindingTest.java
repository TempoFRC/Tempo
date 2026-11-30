// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import org.junit.jupiter.api.Test;

/**
 * a simulated Xbox controller on port 0 records with D-pad left and dumps with L3+R3. both bindings
 * must reach the recorder while disabled, allowing manual field positioning.
 */
public class WaypointBindingTest {
  @Test
  public void bindingsRecordAndDump() {
    var container = SimRobot.get();
    var scheduler = CommandScheduler.getInstance();
    var controller = new XboxControllerSim(0);
    DriverStationSim.setJoystickPOVCount(0, 1);
    DriverStationSim.setJoystickButtonCount(0, 12);

    // keep the robot disabled to exercise the recorder commands' ignoringDisable(true).
    ByteArrayOutputStream captured = new ByteArrayOutputStream();
    PrintStream realOut = System.out;
    System.setOut(new PrintStream(captured, true));
    try {
      // Triggers fire on edges, so settle the scheduler once before pressing anything.
      DriverStationSim.notifyNewData();
      scheduler.run();

      // Press D-pad left twice: two recorded waypoints.
      for (int i = 0; i < 2; i++) {
        controller.setPOV(270);
        DriverStationSim.notifyNewData();
        scheduler.run();
        controller.setPOV(-1);
        DriverStationSim.notifyNewData();
        scheduler.run();
      }

      // L3+R3 chord: dump.
      controller.setLeftStickButton(true);
      controller.setRightStickButton(true);
      DriverStationSim.notifyNewData();
      scheduler.run();
      controller.setLeftStickButton(false);
      controller.setRightStickButton(false);
      DriverStationSim.notifyNewData();
      scheduler.run();
    } finally {
      System.setOut(realOut);
    }

    String out = captured.toString();
    assertTrue(out.contains("[Waypoints] #1"), "first record press printed nothing:\n" + out);
    assertTrue(out.contains("[Waypoints] #2"), "second record press printed nothing:\n" + out);
    assertTrue(out.contains("Composer.startAt("), "dump chord printed no snippet:\n" + out);
    // both captures made it into the route: startAt takes #1, so #2 must appear as a .to leg.
    assertTrue(out.contains(".to(new Pose2d("), "snippet is missing the .to leg:\n" + out);

    // the container was built once for the JVM; leave the scheduler idle for any test that
    // follows in this process.
    scheduler.cancelAll();
    assertTrue(container != null);
  }
}
