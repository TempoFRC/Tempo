// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.RobotContainer;
import frc.robot.RobotState;
import frc.robot.auto.tempo.TempoRoutines;
import frc.robot.util.TempoTrackingMonitor;
import frc.robot.util.VirtualSubsystem;
import java.util.Map;
import java.util.stream.Stream;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;

/**
 * every Tempo routine, built and driven headlessly.
 *
 * <p>the cases come from the provider's own routine map, so a routine added to {@link
 * TempoRoutines} is covered here without touching this file, and one that cannot build (an
 * unresolved pose name, a bad zone id) fails on the spot.
 *
 * <p>the assertion is coarse: the robot must actually move and end somewhere sane. Tracking
 * accuracy is the scenario tests' job (S1 to S6); this one answers "does every routine run at all",
 * which is the question that breaks a competition day.
 */
public class TempoAutoSimTest {

  private static final double DRIVE_SECONDS = 12.0;
  private static final double MIN_TRAVEL_M = 1.0;
  private static final Pose2d START = new Pose2d(1.75, 4.03, Rotation2d.kZero);

  private static RobotContainer robotContainer;
  private static Map<String, Command> routines;

  @BeforeAll
  static void initHal() {
    robotContainer = SimRobot.get();
    routines =
        new TempoRoutines(
                robotContainer.drive(), robotContainer.intake(), robotContainer.superstructure())
            .routines();
  }

  static Stream<String> routineLabels() {
    // Built the same way as the fixture: the parameter source runs before @BeforeAll.
    RobotContainer container = SimRobot.get();
    return new TempoRoutines(container.drive(), container.intake(), container.superstructure())
        .routines().keySet().stream();
  }

  @BeforeEach
  void disableRobot() {
    CommandScheduler.getInstance().cancelAll();
    DriverStationSim.setEnabled(false);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.notifyNewData();

    // seed a known start. The Composer routines teleport themselves via resetOdometry; a
    // routine that does not would begin at the previous case's end pose, and "did it drive"
    // would depend on test order.
    robotContainer.drive().setPose(START);
  }

  @AfterEach
  void cancelCommands() {
    CommandScheduler.getInstance().cancelAll();
    robotContainer.drive().stop();
  }

  /**
   * Places the sim robot's maple-sim world pose and odometry at {@code pose}, then lets the sim
   * settle while disabled. resetOdometry(true) only teleports odometry; the physical robot
   * otherwise retains the previous test's world pose. Resetting both makes contact and ramp-band
   * assertions independent of test order.
   */
  private void teleportPhysical(Pose2d pose) {
    robotContainer.driveSimulation().simulation.setSimulationWorldPose(pose);
    robotContainer.drive().setPose(pose);
    for (int i = 0; i < 25; i++) {
      VirtualSubsystem.periodicAll();
      CommandScheduler.getInstance().run();
      robotContainer.updateSimulation();
      SimHooks.stepTiming(0.02);
    }
  }

  /**
   * every routine lowers a runtime and takes ownership of the drivetrain.
   *
   * <p>this is the portable half: it catches a bad pose name or an unresolvable zone id, neither of
   * which depends on how fast the host is.
   */
  @ParameterizedTest(name = "{0}")
  @MethodSource("routineLabels")
  void routineBuilds(String label) {
    Command routine = routines.get(label);
    assertNotNull(routine, label);

    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    CommandScheduler.getInstance().schedule(routine);
    assertTrue(routine.isScheduled(), String.format("'%s' did not start", label));

    // a few ticks is enough to prove the runtime resolved and is driving the chassis.
    for (int i = 0; i < 25; i++) {
      VirtualSubsystem.periodicAll();
      CommandScheduler.getInstance().run();
      robotContainer.updateSimulation();
      SimHooks.stepTiming(0.02);
    }
  }

  /**
   * every routine actually moves the robot a sensible distance.
   *
   * <p>Tagged {@code fidelity} because it is not machine-portable: the follower is time-controlled,
   * so on a host that simulates fewer physics steps per simulated second the robot trails its
   * trajectory and covers less ground in the same budget. Measured on a two-core CI runner, "Leave"
   * covered 0.82 m of its 1.5 m route in the same 12 s that finishes it locally.
   */
  @Tag("fidelity")
  @ParameterizedTest(name = "{0}")
  @MethodSource("routineLabels")
  void routineDrives(String label) {
    double travelled = run(routines.get(label), DRIVE_SECONDS);
    Pose2d end = RobotState.getInstance().getEstimatedPose();

    // Hub Backout is tiny (2 ft back + a spin); everything else covers >1 m.
    double minTravel = label.equals("Hub Backout") ? 0.4 : MIN_TRAVEL_M;
    assertTrue(
        travelled > minTravel,
        String.format("'%s' never drove (travelled %.2f m, ended at %s)", label, travelled, end));
    assertTrue(
        end.getTranslation().getNorm() > 1.0,
        String.format("'%s' ended too close to the origin: %s", label, end));
  }

  /**
   * Hub Backout ends where it says: backed ~2 ft off the hub, spun to 180, and it never touched the
   * hub on the way; the routine exists to demonstrate backing clear before rotating (the bumper
   * rectangle sweeps a 0.60 m half-diagonal, bigger than the at-hub gap).
   */
  @Tag("fidelity")
  @org.junit.jupiter.api.Test
  void hubBackoutBacksUpThenSpins() {
    TempoTrackingMonitor monitor = robotContainer.trackingMonitor();
    teleportPhysical(new Pose2d(3.58, 4.03, edu.wpi.first.math.geometry.Rotation2d.kZero));
    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    Command routine = routines.get("Hub Backout");
    CommandScheduler.getInstance().schedule(routine);
    for (int i = 0; i < (int) (10.0 / 0.02); i++) {
      VirtualSubsystem.periodicAll();
      CommandScheduler.getInstance().run();
      robotContainer.updateSimulation();
      SimHooks.stepTiming(0.02);
      if (!routine.isScheduled()) {
        break;
      }
    }

    Pose2d end = RobotState.getInstance().getEstimatedPose();
    assertTrue(
        end.getTranslation().getDistance(new Translation2d(2.60, 4.03)) < 0.25,
        String.format("Hub Backout ended at %s, expected near (2.60, 4.03)", end.getTranslation()));
    double headingErrDeg =
        Math.abs(
            edu.wpi.first.math.MathUtil.inputModulus(
                end.getRotation().getDegrees() - 180.0, -180.0, 180.0));
    assertTrue(
        headingErrDeg < 10.0,
        String.format("Hub Backout never spun around (ended %.0f deg off 180)", headingErrDeg));
    assertEquals(0, monitor.contactEvents(), "Hub Backout touched something while maneuvering");
  }

  /**
   * the Cross Field routine's {@code .cross(...)} directive actually drives through the ramp band
   * and the routine genuinely arrives at neutralFar.
   *
   * <p>two failure modes pinned (both found by the 2026-08-08 sweep): a drifted terrain id: the
   * library <b>silently skips</b> a crossing whose id is not in the loaded pack, so the routine
   * still drives but routes around the terrain; and a wedge: the crossing shaped so close to the
   * hub (or so far from the physical ramp) that the robot stalls on the ramp and the no-progress
   * watchdog quietly ends the auto mid-route with {@code isFinished() == true}. Requiring arrival
   * and a band pass catches both.
   */
  @Tag("fidelity")
  @org.junit.jupiter.api.Test
  void crossFieldRoutesOverTheBump() {
    // Opt-in because the crest entry speed depends on host timing. PhoenixOdometryThread
    // samples in real time while physics advances at host speed, so pose lag affects the
    // 1.8 m/s ramp-entry check. Run with TEMPO_CREST_TEST=1.
    org.junit.jupiter.api.Assumptions.assumeTrue(
        "1".equals(System.getenv("TEMPO_CREST_TEST")),
        "crest-margin test is opt-in (TEMPO_CREST_TEST=1); host timing affects entry speed");
    Command routine = routines.get("Half: Bump Cross");
    assertNotNull(routine);
    teleportPhysical(new Pose2d(1.75, 4.03, edu.wpi.first.math.geometry.Rotation2d.kZero));

    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    CommandScheduler.getInstance().schedule(routine);

    boolean crossedBand = false;
    int ticks = (int) (20.0 / 0.02);
    for (int i = 0; i < ticks; i++) {
      VirtualSubsystem.periodicAll();
      CommandScheduler.getInstance().run();
      robotContainer.updateSimulation();
      SimHooks.stepTiming(0.02);
      Pose2d p = RobotState.getInstance().getEstimatedPose();
      // the bumpLeft ramp band (matches RobotBumpSim's physical far ramp).
      crossedBand |= p.getX() > 3.96 && p.getX() < 5.18 && p.getY() > 4.626 && p.getY() < 6.482;
      if (!routine.isScheduled()) {
        break;
      }
    }
    Pose2d end = RobotState.getInstance().getEstimatedPose();
    assertTrue(
        crossedBand,
        "Bump Cross never entered the ramp band; the .cross id no longer matches the pack"
            + " (silently skipped) or the crossing routed elsewhere");
    double toGoal = end.getTranslation().getDistance(new Translation2d(8.27, 4.03));
    assertTrue(
        toGoal < 0.5,
        String.format(
            "Bump Cross ended %.2f m from neutralFar at %s; wedged on the ramp or gave up",
            toGoal, end.getTranslation()));
  }

  /**
   * schedules {@code command}, ticks the sim loop up to {@code seconds}, and returns the total
   * distance the robot travelled.
   *
   * <p>Path length rather than start-to-end displacement: a routine that loops back, such as a
   * drill that ends near its start, is correct behaviour but nets almost no displacement. Distance
   * travelled answers "did the drivetrain actually move" for both shapes.
   */
  private double run(Command command, double seconds) {
    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    CommandScheduler.getInstance().schedule(command);
    Pose2d previous = RobotState.getInstance().getEstimatedPose();
    double travelled = 0.0;

    int ticks = (int) (seconds / 0.02);
    for (int i = 0; i < ticks; i++) {
      VirtualSubsystem.periodicAll();
      CommandScheduler.getInstance().run();
      robotContainer.updateSimulation();
      SimHooks.stepTiming(0.02);

      Pose2d now = RobotState.getInstance().getEstimatedPose();
      travelled += now.getTranslation().getDistance(previous.getTranslation());
      previous = now;

      if (!command.isScheduled()) {
        break;
      }
    }
    return travelled;
  }
}
