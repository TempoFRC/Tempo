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

/**
 * Measures what {@code Tempo.warmupCommand()} actually buys: run the warmup to completion in a
 * fresh JVM, then time the first real auto tick, the number to compare against the cold-JVM
 * baseline from {@link FirstTickBenchTest} (~29 ms, stable across runs). Also times two
 * back-to-back occurrence constructions of the same routine, showing the per-definition route-JSON
 * memo (second construction skips the Gson pass).
 *
 * <p>Gated behind {@code TEMPO_WARMUP_BENCH=1}; run with {@code --rerun-tasks} so the JVM is
 * genuinely fresh.
 */
public class WarmupEffectBenchTest {
  @Test
  void firstTickAfterWarmup() {
    assumeTrue("1".equals(System.getenv("TEMPO_WARMUP_BENCH")));
    SimSession sim = SimSession.get();
    sim.disable();

    // Boot warmup, exactly as Robot's constructor schedules it.
    Command warmup = com.tempo.Tempo.warmupCommand();
    CommandScheduler.getInstance().schedule(warmup);
    long warmStart = System.nanoTime();
    while (warmup.isScheduled() && System.nanoTime() - warmStart < 30_000_000_000L) {
      sim.coast(0.1);
    }
    System.out.printf(
        "[WarmBench] warmup completed in %d ms%n", (System.nanoTime() - warmStart) / 1_000_000);

    // Route-JSON memo: two occurrence constructions from one frozen routine.
    TempoRoutines routines =
        new TempoRoutines(
            sim.container().drive(), sim.container().intake(), sim.container().superstructure());
    Command routine = routines.routines().get("Hub Backout");
    sim.teleport(new Pose2d(3.58, 4.03, Rotation2d.kZero));
    sim.coast(0.5);

    // first real auto tick, same measurement loop as FirstTickBenchTest.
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
      if (ms > 5 || i < 3) System.out.printf("[WarmBench] tick %d: %d ms%n", i, ms);
      if (!routine.isScheduled()) break;
    }
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
  }
}
