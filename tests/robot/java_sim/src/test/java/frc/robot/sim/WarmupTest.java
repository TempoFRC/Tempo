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
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.auto.tempo.TempoRoutines;
import java.util.Map;
import org.junit.jupiter.api.Test;

/**
 * Warmed and cold runs must be indistinguishable: warming builds the runtime and first plan while
 * disabled (killing the roboRIO's first-enabled-tick stall), and the adopted runtime then drives
 * the identical route. Also proves the fresh-per-occurrence contract survives warming: a second,
 * unwarmed occurrence of the same command still works.
 */
public class WarmupTest {

  private static final Pose2d START = new Pose2d(3.58, 4.03, Rotation2d.kZero);
  private static final Translation2d TARGET = new Translation2d(2.60, 4.03);

  private SimSession.RunResult driveHubBackout(SimSession sim, Command routine, boolean warm) {
    sim.disable();
    sim.teleport(START);
    sim.coast(0.5);
    if (warm) {
      // what Robot.disabledPeriodic does for the selected auto.
      assertTrue(routine instanceof com.tempo.wpi.Warmable, "route commands must be warmable");
      for (int i = 0; i < 5; i++) {
        ((com.tempo.wpi.Warmable) routine).warmup(); // repeated calls must be cheap no-ops
      }
    }
    sim.enableAutonomous();
    return sim.run(routine, 15.0, null);
  }

  @Test
  void warmedRunDrivesIdenticallyAndReusesCleanly() {
    SimSession sim = SimSession.get();
    Map<String, Command> routines =
        new TempoRoutines(
                sim.container().drive(), sim.container().intake(), sim.container().superstructure())
            .routines();
    Command routine = routines.get("Hub Backout");

    SimSession.RunResult warmed = driveHubBackout(sim, routine, true);
    Pose2d warmedEnd = sim.container().drive().getPose();
    assertTrue(warmed.commandFinished(), "warmed run must complete");
    assertTrue(
        warmedEnd.getTranslation().getDistance(TARGET) < 0.25,
        "warmed run must arrive: ended " + warmedEnd.getTranslation());

    // second occurrence of the same command object, cold; the
    // fresh-per-occurrence contract must survive the warm machinery.
    SimSession.RunResult cold = driveHubBackout(sim, routine, false);
    Pose2d coldEnd = sim.container().drive().getPose();
    assertTrue(cold.commandFinished(), "cold rerun must complete");
    assertTrue(
        coldEnd.getTranslation().getDistance(TARGET) < 0.25,
        "cold rerun must arrive: ended " + coldEnd.getTranslation());

    assertTrue(
        warmedEnd.getTranslation().getDistance(coldEnd.getTranslation()) < 0.15,
        "warmed and cold runs must land in the same place");
    sim.disable();
  }
}
