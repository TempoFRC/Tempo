// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.*;

import com.tempo.Composer;
import com.tempo.TempoAutos;
import com.tempo.wpi.Pose;
import com.tempo.wpi.Setlist;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * a cancel reaches every route of a Setlist compiled to WPILib's own groups, a route a link starts
 * across a nested Setlist's boundary included: the route before it starts it on the loop it ends,
 * before WPILib's sequence reaches the nested Setlist.
 */
class SetlistNestedCancelTest {
  private SimSession sim;

  @BeforeEach
  void setup() {
    sim = SimSession.get();
    CommandScheduler.getInstance().cancelAll();
    TempoAutos.resetForTesting();
    sim.enableAutonomous();
  }

  @AfterEach
  void cleanup() {
    CommandScheduler.getInstance().cancelAll();
    sim.disable();
  }

  private static Composer route(double fromX, double toX) {
    return Composer.startAt(Pose.at(fromX, 4.03).heading(0)).to(toX, 4.03);
  }

  /**
   * runs first -> nested [brief, last] under the scheduler and cancels the auto on the loop {@code
   * cancelAt} ("brief" or "last") starts; returns how many times brief and last ended.
   */
  private int[] cancelWhenStarted(String cancelAt) {
    AtomicInteger briefEnds = new AtomicInteger();
    AtomicInteger lastEnds = new AtomicInteger();
    AtomicBoolean started = new AtomicBoolean();
    Composer first = route(3.51, 2.9).resetOdometry(true);
    Composer brief = route(2.9, 2.3).finallyDo(briefEnds::incrementAndGet);
    Composer last = route(2.9, 2.3).finallyDo(lastEnds::incrementAndGet);
    Setlist nested =
        new Setlist()
            .drive(brief)
            .runBefore(() -> started.compareAndSet(false, cancelAt.equals("brief")))
            .endWhen(() -> true)
            .drive(last)
            .runBefore(() -> started.compareAndSet(false, cancelAt.equals("last")));
    Command root = Setlist.named("nested cancel " + cancelAt).drive(first).then(nested).command();
    sim.run(
        root,
        10,
        (tick, pose) -> {
          if (started.get() && root.isScheduled()) {
            CommandScheduler.getInstance().cancel(root);
          }
        });
    assertTrue(started.get(), cancelAt + " never started");
    assertFalse(root.isScheduled());
    return new int[] {briefEnds.get(), lastEnds.get()};
  }

  @Test
  void aCancelReachesTheFirstRouteOfANestedSetlistTheRouteBeforeStarted() {
    int[] ends = cancelWhenStarted("brief");
    assertEquals(1, ends[0], "the cancel ended the nested Setlist's first route");
    assertEquals(0, ends[1], "the route after it never started");
  }

  @Test
  void aCancelReachesARouteStartedInsideANestedSetlist() {
    int[] ends = cancelWhenStarted("last");
    assertEquals(1, ends[0]);
    assertEquals(1, ends[1], "the cancel ended the route started inside the nested Setlist");
  }
}
