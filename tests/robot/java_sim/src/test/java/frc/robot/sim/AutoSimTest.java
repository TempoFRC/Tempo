// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.RobotContainer;
import frc.robot.RobotState;
import frc.robot.util.VirtualSubsystem;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.MethodOrderer;
import org.junit.jupiter.api.Order;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.TestMethodOrder;

/**
 * headless autonomous simulation tests: no GUI or human input required.
 *
 * <p>each test builds a named PathPlanner auto, enables the robot in autonomous via
 * DriverStationSim, and ticks the sim loop manually until the auto finishes or the time budget
 * expires. All autos have resetOdom=true, so PathPlanner places the robot at the path's starting
 * pose; the test asserts the robot ends up somewhere real on the field (norm > 1 m).
 */
@TestMethodOrder(MethodOrderer.OrderAnnotation.class)
public class AutoSimTest {

  private static RobotContainer robotContainer;

  @BeforeAll
  static void initHal() {
    // one shared SIMBOT container for all sim tests (see SimRobot); the WPILib /
    // PathPlanner / Tempo singletons are process-global.
    robotContainer = SimRobot.get();
  }

  @BeforeEach
  void disableRobot() {
    CommandScheduler.getInstance().cancelAll();
    DriverStationSim.setEnabled(false);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.notifyNewData();
  }

  @AfterEach
  void cancelCommands() {
    CommandScheduler.getInstance().cancelAll();
  }

  /**
   * enables the robot in autonomous, schedules the named PathPlanner auto, and runs the sim loop
   * for up to {@code seconds} simulated seconds (20 ms per tick). Returns early when the auto
   * command finishes. Returns the final estimated pose.
   */
  private Pose2d runAuto(String autoName, double seconds) {
    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    Command auto = AutoBuilder.buildAuto(autoName);
    CommandScheduler.getInstance().schedule(auto);

    int ticks = (int) (seconds / 0.02);
    for (int i = 0; i < ticks; i++) {
      VirtualSubsystem.periodicAll();
      CommandScheduler.getInstance().run();
      robotContainer.updateSimulation();
      SimHooks.stepTiming(0.02);
      if (!auto.isScheduled()) {
        System.out.printf("[AutoSim] '%s' finished at t=%.2fs%n", autoName, (i + 1) * 0.02);
        break;
      }
    }

    return RobotState.getInstance().getEstimatedPose();
  }

  /**
   * asserts the robot ended up somewhere real on the field. All autos reset odometry to the path
   * start (never at the field origin), so norm > 1 m confirms the auto ran and PathPlanner placed
   * the robot correctly.
   */
  private static void assertOnField(String autoName, Pose2d pose) {
    double norm = pose.getTranslation().getNorm();
    assertTrue(
        norm > 1.0,
        String.format("'%s' ended too close to origin (norm=%.3f m): %s", autoName, norm, pose));
  }

  @Test
  @Order(1)
  void mhbShootPreload() {
    Pose2d end = runAuto("MHB Shoot Preload", 12.0);
    System.out.println("[AutoSim] MHB Shoot Preload final pose: " + end);
    assertOnField("MHB Shoot Preload", end);
  }

  @Test
  @Order(2)
  void ltFullSweep() {
    Pose2d end = runAuto("LT Full Sweep", 15.0);
    System.out.println("[AutoSim] LT Full Sweep final pose: " + end);
    assertOnField("LT Full Sweep", end);
  }

  @Test
  @Order(3)
  void rtFullSweep() {
    Pose2d end = runAuto("RT Full Sweep", 15.0);
    System.out.println("[AutoSim] RT Full Sweep final pose: " + end);
    assertOnField("RT Full Sweep", end);
  }

  @Test
  @Order(4)
  void ltNopSweep() {
    Pose2d end = runAuto("LT NOP Sweep", 15.0);
    System.out.println("[AutoSim] LT NOP Sweep final pose: " + end);
    assertOnField("LT NOP Sweep", end);
  }

  @Test
  @Order(5)
  void rtNopSweep() {
    Pose2d end = runAuto("RT NOP Sweep", 15.0);
    System.out.println("[AutoSim] RT NOP Sweep final pose: " + end);
    assertOnField("RT NOP Sweep", end);
  }

  @Test
  @Order(6)
  void ltMidlineArcScoreMiddle() {
    Pose2d end = runAuto("LT Midline Arc Score Middle", 20.0);
    System.out.println("[AutoSim] LT Midline Arc Score Middle final pose: " + end);
    assertOnField("LT Midline Arc Score Middle", end);
  }

  @Test
  @Order(7)
  void leftTrenchDisruptLeftSide() {
    Pose2d end = runAuto("Left Trench Disrupt Left Side", 15.0);
    System.out.println("[AutoSim] Left Trench Disrupt Left Side final pose: " + end);
    assertOnField("Left Trench Disrupt Left Side", end);
  }

  @Test
  @Order(8)
  void rightTrenchDisruptRightSide() {
    Pose2d end = runAuto("Right Trench Disrupt Right Side", 15.0);
    System.out.println("[AutoSim] Right Trench Disrupt Right Side final pose: " + end);
    assertOnField("Right Trench Disrupt Right Side", end);
  }
}
