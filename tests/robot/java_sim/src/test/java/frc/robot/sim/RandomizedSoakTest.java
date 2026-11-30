// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.RobotContainer;
import frc.robot.auto.tempo.TempoRoutines;
import frc.robot.util.VirtualSubsystem;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Random;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

/**
 * Randomized soak: every Tempo routine driven repeatedly in the physics sim with RANDOM mid-drive
 * shoves (the S4 disturbance, but at random times/magnitudes/directions across all routines).
 * Invariants per run: no exception escapes the loop, the robot's pose stays finite, and the routine
 * still makes progress (never-stop under disturbance). Fixed seed; tagged fidelity because
 * completion pace is host-speed-dependent.
 */
public class RandomizedSoakTest {

  private static final Pose2d START = new Pose2d(1.75, 4.03, Rotation2d.kZero);
  private static RobotContainer robotContainer;
  private static Map<String, Command> routines;

  @BeforeAll
  static void init() {
    robotContainer = SimRobot.get();
    routines =
        new TempoRoutines(
                robotContainer.drive(), robotContainer.intake(), robotContainer.superstructure())
            .routines();
  }

  @BeforeEach
  void reset() {
    CommandScheduler.getInstance().cancelAll();
    DriverStationSim.setEnabled(false);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.notifyNewData();
    robotContainer.drive().setPose(START);
  }

  @AfterEach
  void stop() {
    CommandScheduler.getInstance().cancelAll();
    robotContainer.drive().stop();
  }

  @Test
  @Tag("fidelity")
  void everyRoutineSurvivesRandomShoves() {
    Random rng = new Random(0x7e3a11c5L);
    List<String> labels = new ArrayList<>(routines.keySet());
    for (int run = 0; run < 12; run++) {
      String label = labels.get(run % labels.size());
      // a routine that starts clear of the field starts with the robot still moving from the
      // routine before; one that starts against the hub starts from rest
      if (startsAgainstTheHub(label)) {
        rest();
      }
      robotContainer.drive().setPose(START);
      DriverStationSim.setAutonomous(true);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();

      Command routine = routines.get(label);
      CommandScheduler.getInstance().schedule(routine);

      double travelled = 0.0;
      Pose2d previous = robotContainer.drive().getPose();
      int shoveTick = 60 + rng.nextInt(240);
      for (int i = 0; i < 500; i++) {
        if (i == shoveTick) {
          // a firm sideways shove: 0.4-1.2 m, random direction.
          double mag = 0.4 + rng.nextDouble() * 0.8;
          double dir = rng.nextDouble() * Math.PI * 2.0;
          robotContainer
              .drive()
              .setPose(
                  robotContainer
                      .drive()
                      .getPose()
                      .plus(
                          new Transform2d(
                              mag * Math.cos(dir), mag * Math.sin(dir), Rotation2d.kZero)));
        }
        VirtualSubsystem.periodicAll();
        CommandScheduler.getInstance().run();
        robotContainer.updateSimulation();
        SimHooks.stepTiming(0.02);

        Pose2d now = robotContainer.drive().getPose();
        assertTrue(
            Double.isFinite(now.getX()) && Double.isFinite(now.getY()),
            String.format("run %d ('%s'): non-finite pose at tick %d", run, label, i));
        travelled += now.getTranslation().getDistance(previous.getTranslation());
        previous = now;
        if (!routine.isScheduled()) {
          break;
        }
      }
      assertTrue(
          travelled > 0.8,
          String.format(
              "run %d ('%s'): barely moved (%.2f m); wedged under a shove?",
              run, label, travelled));
      CommandScheduler.getInstance().cancelAll();
      robotContainer.drive().stop();
    }
  }

  /**
   * whether {@code label} starts at the workshop pose, which stands against the hub: a robot still
   * turning when its odometry is reset there starts inside it, and its first leg has no route (it
   * found one 0.33 degrees off the start heading and none 0.34 off, 2026-11-13)
   */
  private static boolean startsAgainstTheHub(String label) {
    return label.startsWith("Workshop:") || label.equals("Hub Backout");
  }

  /** stops the robot and lets it come to rest, one second of loops. */
  private static void rest() {
    for (int i = 0; i < 50; i++) {
      robotContainer.drive().stop();
      VirtualSubsystem.periodicAll();
      CommandScheduler.getInstance().run();
      robotContainer.updateSimulation();
      SimHooks.stepTiming(0.02);
    }
  }
}
