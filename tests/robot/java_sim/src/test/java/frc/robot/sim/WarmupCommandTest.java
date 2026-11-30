// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.wpilibj2.command.Command;
import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import org.junit.jupiter.api.Test;

/**
 * runs {@code Tempo.warmupCommand()} (the PathPlanner-style boot warmup) to actual completion.
 * Robot.robotInit schedules it on the real robot, but the sim tests construct their container
 * directly and skip that path; without this test a defect inside the warm body would only ever
 * surface as a quiet "[Tempo] warmup skipped" line on the RIO.
 */
public class WarmupCommandTest {

  @Test
  void warmupCommandRunsCleanToCompletion() {
    SimSession sim = SimSession.get(); // boots HAL + TempoSetup (pack + config)
    ByteArrayOutputStream captured = new ByteArrayOutputStream();
    PrintStream realErr = System.err;
    System.setErr(new PrintStream(captured, true));
    try {
      Command warmup = com.tempo.Tempo.warmupCommand();
      edu.wpi.first.wpilibj2.command.CommandScheduler.getInstance().schedule(warmup);
      // the warm body runs on a background thread; pump the scheduler until
      // the command reports done (compiles ~5 throwaway routes, well under
      // the budget even on a loaded CI box).
      long deadline = System.nanoTime() + 30_000_000_000L;
      while (warmup.isScheduled() && System.nanoTime() < deadline) {
        sim.coast(0.1);
      }
      assertTrue(!warmup.isScheduled(), "warmup command should finish well within 30 s");
      String err = captured.toString();
      assertTrue(!err.contains("[Tempo] warmup skipped"), "warm body must run, not bail: " + err);
    } finally {
      System.setErr(realErr);
      realErr.print(captured);
    }
  }
}
