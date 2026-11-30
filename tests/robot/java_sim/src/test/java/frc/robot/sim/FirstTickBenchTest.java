// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static org.junit.jupiter.api.Assumptions.assumeTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.auto.tempo.TempoRoutines;
import org.junit.jupiter.api.Test;

/** Times the first scheduled ticks of Hub Backout, hunting the 72 s real-robot hang. */
public class FirstTickBenchTest {
  @Test
  void hubBackoutFirstTicksTimed() {
    assumeTrue("1".equals(System.getenv("TEMPO_FIRST_TICK_BENCH")));
    SimSession sim = SimSession.get();
    sim.disable();
    sim.teleport(new Pose2d(3.58, 4.03, Rotation2d.kZero));
    sim.coast(0.5);
    Command routine =
        new TempoRoutines(
                sim.container().drive(), sim.container().intake(), sim.container().superstructure())
            .routines()
            .get("Hub Backout");
    sim.enableAutonomous();
    CommandScheduler.getInstance().schedule(routine);
    for (int i = 0; i < 30; i++) {
      long t0 = System.nanoTime();
      sim.container();
      edu.wpi.first.wpilibj.simulation.SimHooks.stepTiming(0.02);
      frc.robot.util.VirtualSubsystem.periodicAll();
      CommandScheduler.getInstance().run();
      sim.container().updateSimulation();
      long ms = (System.nanoTime() - t0) / 1_000_000;
      if (ms > 5 || i < 3) System.out.printf("[Bench] tick %d: %d ms%n", i, ms);
      if (!routine.isScheduled()) break;
    }
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
  }
}
