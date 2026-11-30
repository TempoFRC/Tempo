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
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Tempo's public v2 commands compose under the real scheduler and simulation clock. */
class TempoV2CompositionTest {
  private SimSession sim;
  private final List<String> events = new ArrayList<>();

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

  private Command step(String name) {
    return new Setlist()
        .then(
            () -> {
              events.add(name + "+");
            })
        .wait(0.06)
        .finallyDo(() -> events.add(name + "-"))
        .command();
  }

  private void finish(Command command) {
    assertTrue(sim.run(command, 3, null).commandFinished());
  }

  @Test
  void compiledGroupsKeepTheirIdentityInSchedulerCallbacks() {
    var adapter = com.tempo.internal.commands.Frameworks.get();
    var first = com.tempo.internal.commands.Lifecycle.from(Commands.none());
    var second = com.tempo.internal.commands.Lifecycle.from(Commands.none());
    var group =
        adapter.group(
            com.tempo.internal.commands.Lifecycles.Group.SEQUENCE,
            new com.tempo.internal.commands.Lifecycle[] {first, second});
    List<com.tempo.internal.commands.Lifecycle> started = new ArrayList<>();
    List<com.tempo.internal.commands.Lifecycle> ended = new ArrayList<>();
    adapter.onCommandInitialize(started::add);
    adapter.onCommandEnd(ended::add);
    Command command = group.command();
    assertSame(group, com.tempo.internal.commands.Lifecycle.from(command));
    finish(command);
    assertTrue(started.stream().anyMatch(value -> value == group));
    assertTrue(ended.stream().anyMatch(value -> value == group));
  }

  @Test
  void sequenceAndAndThenPreserveOrder() {
    finish(
        Commands.sequence(step("first"), step("second"))
            .andThen(Commands.runOnce(() -> events.add("last"))));
    assertEquals(List.of("first+", "first-", "second+", "second-", "last"), events);
  }

  @Test
  void parallelWaitsForEveryTempoCommand() {
    finish(Commands.parallel(step("left"), step("right")));
    assertEquals(4, events.size());
    assertTrue(events.indexOf("right+") < events.indexOf("left-"));
    assertTrue(events.containsAll(List.of("left-", "right-")));
  }

  @Test
  void deadlineCancelsItsCompanionOnce() {
    AtomicInteger cancellations = new AtomicInteger();
    Command companion =
        Commands.run(() -> {})
            .finallyDo(
                interrupted -> {
                  assertTrue(interrupted);
                  cancellations.incrementAndGet();
                });
    finish(Commands.deadline(step("leader"), companion));
    assertEquals(List.of("leader+", "leader-"), events);
    assertEquals(1, cancellations.get());
  }

  @Test
  void directWithTimeoutEndsTheRouteAndItsHookOnce() {
    AtomicInteger hookEnds = new AtomicInteger();
    AtomicInteger routeEnds = new AtomicInteger();
    Subsystem mechanism = new Subsystem() {};
    Command command =
        Composer.startAt(Pose.at(3.51, 4.03).heading(0))
            .resetOdometry(true)
            .to(2.6, 4.03)
                .runBefore(Commands.run(() -> {}, mechanism).finallyDo(hookEnds::incrementAndGet))
                .finallyDo(routeEnds::incrementAndGet)
                .command()
                .withTimeout(0.2)
                .andThen(Commands.runOnce(() -> events.add("after timeout")));
    finish(command);
    assertEquals(1, hookEnds.get());
    assertEquals(1, routeEnds.get());
    assertEquals(List.of("after timeout"), events);
    assertFalse(command.isScheduled());
  }
}
