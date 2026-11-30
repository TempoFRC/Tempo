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

import com.tempo.Composer;
import com.tempo.wpi.Pose;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.util.TempoTickPairing;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * a route that holds at rest commands the same zero setpoint and reference pose every tick, and
 * Tempo still publishes each at its tick's timestamp, so the tracking monitor's pairing reads every
 * tick of the hold rather than only the first.
 */
public class TempoTickPairingSimTest {

  /** a hook that holds the route before its leg for 30 loops. */
  private static final class Hold extends Command {
    private int loops;

    @Override
    public void initialize() {
      loops = 0;
    }

    @Override
    public void execute() {
      loops++;
    }

    @Override
    public boolean isFinished() {
      return loops >= 30;
    }
  }

  @Test
  void aSetpointHeldConstantIsReadOnEveryTick() {
    SimSession sim = SimSession.get();
    sim.teleport(new Pose2d(6.00, 4.03, Rotation2d.kZero));
    TempoTickPairing pairing = new TempoTickPairing(NetworkTableInstance.getDefault(), 50);
    Command route =
        Composer.startAt(Pose.at(6.00, 4.03))
            .resetOdometry(true)
            .to(7.50, 4.03)
                .runBefore(new Hold())
                .command();
    List<Double> ticks = new ArrayList<>();
    List<Double> read = new ArrayList<>();
    sim.enableAutonomous();
    sim.run(
        route,
        0.5,
        (index, pose) -> {
          ticks.add(Timer.getFPGATimestamp());
          TempoTickPairing.Sample sample = pairing.latest();
          assertNotNull(sample, "no tick read after loop " + index);
          read.add(sample.tickTimeS());
          assertEquals(0.0, sample.setpoint().vxMetersPerSecond, 1e-9, "the route moved");
        });
    sim.disable();
    assertTrue(read.size() >= 20, "the hold lasted " + read.size() + " loops");
    for (int i = 1; i < read.size(); i++) {
      assertTrue(
          read.get(i) > read.get(i - 1),
          "loop " + i + " read the tick at " + read.get(i) + " again; ticks ran at " + ticks);
    }
  }
}
