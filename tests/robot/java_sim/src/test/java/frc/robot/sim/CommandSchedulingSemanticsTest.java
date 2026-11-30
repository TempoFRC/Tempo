// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Arrival;
import com.tempo.Composer;
import com.tempo.Condition;
import com.tempo.internal.ComposerAccess;
import com.tempo.wpi.Pose;
import com.tempo.wpi.Setlist;
import com.tempo.wpi.Step;
import com.tempo.wpi.TempoCommand;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * the command-scheduling semantics of a Tempo routine under the real WPILib stack: real
 * CommandScheduler, real HAL simulation, commands that take real (sim) time. The Tempo-repo suites
 * drive the coordination seam directly; this pins what a robot program actually observes:
 *
 * <ul>
 *   <li>a runBefore command BLOCKS driving until it finishes,
 *   <li>a run window from 0 starts as its leg starts moving,
 *   <li>runAfter runs with the robot arrived and stopped,
 *   <li>a giveUpAfter fallback outlives the auto in a tail that holds only its subsystems, taken up
 *       before their default commands, while run work ends with the route,
 *   <li>each recovery gets its own tail, so a driver command ends only the one on its subsystem,
 *   <li>a decorated auto keeps its recoveries inside it until they finish,
 *   <li>a route hook and a later step on the same subsystem both run,
 *   <li>a hand-built route command in an auto skips a hook on a subsystem the auto holds,
 *   <li>a hand-built route's recovery takes over from its own hook, and a hook run again by an
 *       operator after its route, or one the scheduler refused, is held like any other command,
 *   <li>a race that ends a hand-built route on the loop its hook fires leaves nothing running,
 *   <li>a later route that starts elsewhere is reached on the robot,
 *   <li>a when/otherwise branch checks once and drives the side it picks, and a false check with no
 *       otherwise runs nothing,
 *   <li>the first route the auto starts resets odometry, even after a branch that ran nothing,
 *   <li>a path run's own commands run inside sequence, parallel, race and deadline groups.
 * </ul>
 */
public class CommandSchedulingSemanticsTest {

  private static SimSession sim;

  @BeforeAll
  static void boot() {
    sim = SimSession.get();
  }

  @BeforeEach
  void reset() {
    sim.disable();
    CommandScheduler.getInstance().cancelAll();
    // each test's autos are its own; forget the ones earlier tests named.
    com.tempo.TempoAutos.resetForTesting();
  }

  @AfterEach
  void cleanUp() {
    CommandScheduler.getInstance().cancelAll();
    sim.disable();
  }

  private static Composer from(double x, double y) {
    return Composer.startAt(Pose.at(x, y).heading(0))
        .originAlliance(Alliance.BLUE)
        .resetOdometry(true);
  }

  @Test
  void runBeforeBlocksDrivingUntilTheCommandFinishes() {
    double[] tickClock = {0.0};
    double[] blockDone = {Double.NaN};
    double[] firstMove = {Double.NaN};
    Composer route = from(3.51, 4.03);
    route
        .to(2.60, 4.03)
            .runBefore(
                Commands.waitSeconds(0.6)
                    .andThen(Commands.runOnce(() -> blockDone[0] = tickClock[0]))
                    .withName("gate"));
    Command auto = route.command();

    sim.enableAutonomous();
    Translation2d start = new Translation2d(3.51, 4.03);
    sim.run(
        auto,
        12.0,
        (i, pose) -> {
          tickClock[0] = (i + 1) * 0.02;
          if (Double.isNaN(firstMove[0]) && pose.getTranslation().getDistance(start) > 0.05) {
            firstMove[0] = tickClock[0];
          }
        });

    assertFalse(Double.isNaN(blockDone[0]), "the runBefore command never finished");
    assertFalse(Double.isNaN(firstMove[0]), "the robot never moved");
    assertTrue(
        firstMove[0] >= 0.55,
        "robot moved at t=" + firstMove[0] + "s while a 0.6s runBefore was still running");
  }

  @Test
  void aRunWindowStartsWithTheLegAndRunAfterRunsArrivedAndStopped() {
    double[] tickClock = {0.0};
    Pose2d[] livePose = {null};
    double[] duringAt = {Double.NaN};
    double[] afterAt = {Double.NaN};
    Pose2d[] afterPose = {null};
    Composer route = from(3.51, 4.03);
    route
        // Gentle limits so the physically-lagged sim drivetrain tracks the
        // profile closely; the point is where runAfter fires, not speed.
        .limits(1.0, 1.5, 3.0)
        .to(2.40, 4.03)
            .arrival(Arrival.STOP)
            .run(0, 1, Commands.runOnce(() -> duringAt[0] = tickClock[0]).withName("during"))
            .runAfter(
                Commands.runOnce(
                        () -> {
                          afterAt[0] = tickClock[0];
                          afterPose[0] = livePose[0];
                        })
                    .withName("after"));
    Command auto = route.command();

    sim.enableAutonomous();
    SimSession.RunResult rr =
        sim.run(
            auto,
            15.0,
            (i, pose) -> {
              tickClock[0] = (i + 1) * 0.02;
              livePose[0] = pose;
            });
    System.out.println(
        "[sem] travelled="
            + rr.travelledM()
            + " finished="
            + rr.commandFinished()
            + " ticks="
            + rr.ticksRun()
            + " during="
            + duringAt[0]
            + " after="
            + afterAt[0]);

    assertFalse(Double.isNaN(duringAt[0]), "the run window never fired");
    assertFalse(Double.isNaN(afterAt[0]), "runAfter never fired");
    assertTrue(duringAt[0] < afterAt[0], "the run window after runAfter?");
    double arrivalTol = com.tempo.Tempo.config().defaultTranslationToleranceM() + 0.2;
    assertTrue(
        afterPose[0] == null
            || afterPose[0].getTranslation().getDistance(new Translation2d(2.40, 4.03))
                < arrivalTol,
        "runAfter fired away from the target (tol " + arrivalTol + "): " + afterPose[0]);
  }

  @Test
  void giveUpFallbackOutlivesTheAutoInATailThatReleasesTheDrivetrain() {
    double[] tickClock = {0.0};
    int[] fallbackStarts = {0};
    double[] fallbackEnded = {Double.NaN};
    double[] choreEnded = {Double.NaN};
    Command fallback =
        Commands.startRun(() -> fallbackStarts[0]++, () -> {})
            .withTimeout(1.0)
            .finallyDo(() -> fallbackEnded[0] = tickClock[0])
            .withName("recover");
    Command chore =
        Commands.run(() -> {})
            .withTimeout(30.0)
            .finallyDo(() -> choreEnded[0] = tickClock[0])
            .withName("chore");
    Composer route = from(3.51, 4.03);
    route
        // a crawl so the deadline strikes mid-leg.
        .limits(0.15, 0.5, 1.0)
        .to(2.60, 4.03)
            .run(0, 1, chore)
            .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.6))
            .runOnFailure(fallback);
    Command auto = route.command();

    sim.enableAutonomous();
    SimSession.RunResult result = sim.run(auto, 12.0, (i, pose) -> tickClock[0] = (i + 1) * 0.02);
    double autoEnded = tickClock[0];

    assertTrue(result.commandFinished(), "the crawling routine never gave up");
    assertFalse(Double.isNaN(choreEnded[0]), "the run chore was never ended");
    assertTrue(Double.isNaN(fallbackEnded[0]), "the recovery ended with the auto");
    // the auto ended with its steps; the drivetrain is no longer held by it or its tail.
    Command driveOwner = CommandScheduler.getInstance().requiring(sim.drive());
    assertTrue(
        driveOwner == null || driveOwner == sim.drive().getDefaultCommand(),
        "the drivetrain is still held by " + driveOwner);

    for (int i = 0; i < 100 && Double.isNaN(fallbackEnded[0]); i++) {
      sim.tick();
      tickClock[0] += 0.02;
    }
    assertFalse(Double.isNaN(fallbackEnded[0]), "the recovery never ended");
    assertTrue(fallbackEnded[0] > autoEnded, "the recovery ended before the auto");
    assertEquals(1, fallbackStarts[0], "the recovery was started again");
    assertFalse(fallback.isScheduled(), "the recovery was scheduled on its own");
    assertFalse(chore.isScheduled(), "the run chore was scheduled on its own");
  }

  /** a subsystem whose default command counts its starts. */
  private static final class Lights extends SubsystemBase {
    int defaultStarts;

    Lights() {
      setDefaultCommand(Commands.startRun(() -> defaultStarts++, () -> {}, this));
    }
  }

  /**
   * the tail the scheduler takes up after the auto's last loop holds the recovery's subsystem
   * before the scheduler restores that subsystem's default command.
   */
  @Test
  void theRecoveryTailTakesItsSubsystemBeforeItsDefaultCommand() {
    Lights lights = new Lights();
    try {
      Command blink = Commands.run(() -> {}, lights).withTimeout(0.6).withName("blink");
      Composer route = from(3.51, 4.03);
      route
          .limits(0.15, 0.5, 1.0)
          .to(2.60, 4.03)
              .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.4))
              .runOnFailure(blink);
      Command auto = route.command();
      sim.enableAutonomous();
      // the default command runs until the auto takes the subsystem.
      sim.tick();
      int startsBefore = lights.defaultStarts;
      SimSession.RunResult result = sim.run(auto, 12.0, null);
      assertTrue(result.commandFinished());
      Command owner = CommandScheduler.getInstance().requiring(lights);
      assertTrue(
          owner != null && owner != lights.getDefaultCommand(),
          "the lights went to " + owner + " instead of the recovery tail");
      assertEquals(
          startsBefore, lights.defaultStarts, "the default command started under the tail");
      sim.coast(1.0);
      assertEquals(
          lights.getDefaultCommand(),
          CommandScheduler.getInstance().requiring(lights),
          "the default command did not return after the tail");
    } finally {
      CommandScheduler.getInstance().unregisterSubsystem(lights);
    }
  }

  @Test
  void aRecoveryThatNeverEndsLeavesTheDrivetrainFreeWhenTheStepsFinish() {
    Lights lights = new Lights();
    try {
      Command blink = Commands.run(() -> {}, lights).withName("blink forever");
      Composer route = from(3.51, 4.03);
      route
          .limits(0.15, 0.5, 1.0)
          .to(2.60, 4.03)
              .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.4))
              .runOnFailure(blink);
      Command auto = route.command();
      sim.enableAutonomous();
      SimSession.RunResult result = sim.run(auto, 12.0, null);
      assertTrue(result.commandFinished(), "the auto waited on a recovery that never ends");
      sim.coast(0.5);
      Command driveOwner = CommandScheduler.getInstance().requiring(sim.drive());
      assertTrue(
          driveOwner == null || driveOwner == sim.drive().getDefaultCommand(),
          "the drivetrain is still held by " + driveOwner);
      assertTrue(CommandScheduler.getInstance().requiring(lights) != null);
    } finally {
      CommandScheduler.getInstance().cancelAll();
      CommandScheduler.getInstance().unregisterSubsystem(lights);
    }
  }

  /**
   * two recoveries still running when the steps finish: a driver command on one subsystem ends that
   * recovery alone, and an operator command on the subsystem of a recovery that refuses
   * interruption does not start.
   */
  @Test
  void aDriverCommandEndsOnlyTheRecoveryOnItsSubsystem() {
    Roller roller = new Roller();
    Lights lights = new Lights();
    try {
      boolean[] rollerRecoveryEnded = {false};
      Command clear =
          Commands.run(() -> {}, roller)
              .finallyDo(() -> rollerRecoveryEnded[0] = true)
              .withName("clear roller");
      Command flash =
          Commands.run(() -> {}, lights)
              .withInterruptBehavior(Command.InterruptionBehavior.kCancelIncoming)
              .withName("flash");
      Composer route = from(3.51, 4.03);
      route.limits(0.15, 0.5, 1.0);
      route
          .to(2.60, 4.03)
              .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.4))
              .runOnFailure(clear);
      route
          .to(2.60, 4.83)
              .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.4))
              .runOnFailure(flash);
      Command auto = Setlist.named("two recoveries").drive(route).command();
      sim.enableAutonomous();
      SimSession.RunResult result = sim.run(auto, 12.0, null);
      assertTrue(result.commandFinished(), "the auto waited on its recoveries");

      CommandScheduler scheduler = CommandScheduler.getInstance();
      Command rollerTail = scheduler.requiring(roller);
      Command lightsTail = scheduler.requiring(lights);
      assertTrue(rollerTail != null && lightsTail != null && rollerTail != lightsTail);
      assertEquals(java.util.Set.of(roller), rollerTail.getRequirements());
      assertEquals(java.util.Set.of(lights), lightsTail.getRequirements());
      assertEquals("clear roller", rollerTail.getName());
      assertEquals(
          Command.InterruptionBehavior.kCancelIncoming, lightsTail.getInterruptionBehavior());

      Command driver = Commands.run(() -> {}, roller).withName("driver");
      scheduler.schedule(driver);
      sim.tick();
      assertTrue(rollerRecoveryEnded[0], "the driver command left the roller's recovery running");
      assertTrue(driver.isScheduled());
      assertSame(lightsTail, scheduler.requiring(lights), "the other recovery ended too");

      Command operator = Commands.run(() -> {}, lights).withName("operator");
      scheduler.schedule(operator);
      sim.tick();
      assertFalse(operator.isScheduled(), "the operator command took the lights");
      assertSame(lightsTail, scheduler.requiring(lights));
    } finally {
      CommandScheduler.getInstance().cancelAll();
      CommandScheduler.getInstance().unregisterSubsystem(roller, lights);
    }
  }

  /** a decorated auto is a command around the auto, and runs its recoveries to the end. */
  @Test
  void aDecoratedAutoKeepsItsRecoveriesInsideItUntilTheyFinish() {
    Lights lights = new Lights();
    try {
      Command[] auto = {null};
      boolean[] autoHeldTheRecovery = {false};
      Command blink =
          Commands.run(() -> {}, lights)
              .withTimeout(0.6)
              .finallyDo(() -> autoHeldTheRecovery[0] = auto[0].isScheduled())
              .withName("blink");
      Composer route = from(3.51, 4.03);
      route
          .limits(0.15, 0.5, 1.0)
          .to(2.60, 4.03)
              .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.4))
              .runOnFailure(blink);
      Command setlist = Setlist.named("decorated").drive(route).command();
      assertEquals("decorated", setlist.getName());
      auto[0] = setlist.withName("decorated auto");
      sim.enableAutonomous();
      SimSession.RunResult result = sim.run(auto[0], 12.0, null);
      assertTrue(result.commandFinished());
      assertTrue(autoHeldTheRecovery[0], "the recovery outlived the decorated auto");
      Command owner = CommandScheduler.getInstance().requiring(lights);
      assertTrue(
          owner == null || owner == lights.getDefaultCommand(),
          "the lights are held by " + owner + " after the auto");
    } finally {
      CommandScheduler.getInstance().unregisterSubsystem(lights);
    }
  }

  /** an auto interrupted mid-route closes the runtimes it warmed for routes that never ran. */
  @Test
  void anInterruptedAutoClosesTheRuntimesWarmedForRoutesThatNeverRan() throws Exception {
    Composer first = from(3.51, 4.03);
    first.limits(1.0, 1.5, 3.0).to(2.60, 4.03);
    Composer second =
        Composer.startAt(Pose.at(2.60, 4.03).heading(0)).originAlliance(Alliance.BLUE);
    second.limits(1.0, 1.5, 3.0).to(2.60, 4.83);
    Command auto = Setlist.named("warmed").drive(first).drive(second).command();
    sim.disable();
    java.lang.reflect.Method routes =
        Setlist.class.getDeclaredMethod("rootRoutesForTesting", Command.class);
    routes.setAccessible(true);
    java.lang.reflect.Field warmed = null;
    Object never = null;
    // the runtimes are built on a background thread: the disabled loop warms again until the
    // second route's is ready.
    long deadline = System.nanoTime() + 20_000_000_000L;
    while (never == null && System.nanoTime() < deadline) {
      ((com.tempo.wpi.Warmable) auto).warmup();
      @SuppressWarnings("unchecked")
      java.util.List<Object> commands = (java.util.List<Object>) routes.invoke(null, auto);
      if (warmed == null) {
        warmed = commands.get(1).getClass().getDeclaredField("warmedAuto");
        warmed.setAccessible(true);
      }
      never = warmed.get(commands.get(1));
      if (never == null) {
        Thread.sleep(5);
      }
    }
    assertTrue(never != null, "warmup built no runtime for the second route");

    sim.enableAutonomous();
    CommandScheduler.getInstance().schedule(auto);
    sim.tick();
    sim.tick();
    auto.cancel();
    java.lang.reflect.Field closed = never.getClass().getDeclaredField("closed");
    closed.setAccessible(true);
    assertTrue((boolean) closed.get(never), "the warmed runtime of a route that never ran is open");
  }

  /** a mechanism subsystem for these tests alone. */
  private static final class Roller extends SubsystemBase {}

  /**
   * a route hook and a later step on the same subsystem: the auto requires the subsystem for its
   * whole run and runs the hook itself, so the hook cannot cancel it.
   */
  @Test
  void aRouteHookAndALaterStepOnTheSameSubsystemBothRun() {
    Roller roller = new Roller();
    boolean[] spun = {false};
    boolean[] stowed = {false};
    Composer route = from(3.51, 4.03);
    route
        .limits(1.0, 1.5, 3.0)
        .to(2.60, 4.03)
            .run(0, 1, Commands.run(() -> spun[0] = true, roller).withName("spin"));
    Command auto =
        Setlist.named("spin then stow")
            .drive(route)
            .then(Commands.runOnce(() -> stowed[0] = true, roller).withName("stow"))
            .command();
    assertTrue(auto.getRequirements().contains(roller));

    sim.enableAutonomous();
    SimSession.RunResult result = sim.run(auto, 12.0, null);

    assertTrue(result.commandFinished(), "the auto did not run to completion");
    assertTrue(spun[0], "the run hook never ran");
    assertTrue(stowed[0], "the step after the route never ran");
    CommandScheduler.getInstance().unregisterSubsystem(roller);
  }

  /**
   * a route command built by hand schedules its hooks on their own: one on a subsystem the auto
   * around it holds would cancel the auto, so it is skipped with a line naming the auto.
   */
  @Test
  void aHandBuiltRouteInAnAutoSkipsAHookOnASubsystemTheAutoHolds() {
    Roller roller = new Roller();
    boolean[] spun = {false};
    boolean[] stowed = {false};
    Composer route = from(3.51, 4.03);
    route
        .limits(1.0, 1.5, 3.0)
        .to(2.60, 4.03)
            .run(0, 1, Commands.run(() -> spun[0] = true, roller).withName("spin"));
    TempoCommand handBuilt = handBuilt(route);
    Command auto =
        Setlist.named("hand built in an auto")
            .then(handBuilt)
            .then(Commands.runOnce(() -> stowed[0] = true, roller).withName("stow"))
            .command();

    java.io.PrintStream original = System.err;
    java.io.ByteArrayOutputStream console = new java.io.ByteArrayOutputStream();
    System.setErr(new java.io.PrintStream(console, true));
    SimSession.RunResult result;
    try {
      sim.enableAutonomous();
      result = sim.run(auto, 12.0, null);
    } finally {
      System.setErr(original);
      CommandScheduler.getInstance().unregisterSubsystem(roller);
    }

    assertTrue(result.commandFinished(), "the auto did not run to completion");
    assertFalse(spun[0], "the hook ran");
    assertTrue(stowed[0], "the step after the route never ran");
    assertTrue(
        console
            .toString()
            .contains(
                "[Tempo] hook command 'spin' requires Roller, which 'hand built in an auto'"
                    + " holds; skipped"),
        console.toString());
  }

  private TempoCommand handBuilt(Composer route) {
    return new TempoCommand(
        sim.drive(),
        sim.drive()::getPose,
        sim.drive()::setPose,
        sim.drive()::runVelocity,
        () -> ComposerAccess.newRuntime(route));
  }

  /** a hand-built route's recovery takes the roller from the route's own run hook. */
  @Test
  void aHandBuiltRoutesRecoveryTakesOverFromItsHook() {
    Roller roller = new Roller();
    boolean[] spinInterrupted = {false};
    boolean[] recovered = {false};
    try {
      Composer route = from(3.51, 4.03);
      route
          .limits(0.15, 0.5, 1.0)
          .to(2.60, 4.03)
              .run(
                  0.0,
                  Commands.run(() -> {}, roller)
                      .finallyDo(interrupted -> spinInterrupted[0] = interrupted)
                      .withName("spin"))
              .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.4))
              .runOnFailure(Commands.runOnce(() -> recovered[0] = true, roller).withName("recover"));
      sim.enableAutonomous();
      SimSession.RunResult result = sim.run(handBuilt(route), 12.0, null);
      sim.coast(0.1);
      assertTrue(result.commandFinished());
      assertTrue(recovered[0], "the recovery was skipped");
      assertTrue(spinInterrupted[0], "the hook was not interrupted");
    } finally {
      CommandScheduler.getInstance().cancelAll();
      CommandScheduler.getInstance().unregisterSubsystem(roller);
    }
  }

  /**
   * a hook a hand-built route ran, started again by an operator after that route: a later
   * hand-built route's hook on the same subsystem is skipped rather than interrupting it.
   */
  @Test
  void aHookRunAgainByAnOperatorIsHeldLikeAnyOtherCommand() {
    Roller roller = new Roller();
    boolean[] grabbed = {false};
    try {
      Command spin = Commands.run(() -> {}, roller).withName("spin");
      Composer first = from(3.51, 4.03);
      first.limits(1.0, 1.5, 3.0).to(2.60, 4.03).run(0, 1, spin);
      Composer second = from(2.60, 4.03);
      second
          .limits(1.0, 1.5, 3.0)
          .to(3.40, 4.03)
              .run(0, 1, Commands.run(() -> grabbed[0] = true, roller).withName("grab"));
      sim.enableAutonomous();
      assertTrue(sim.run(handBuilt(first), 12.0, null).commandFinished());
      sim.tick();
      assertFalse(spin.isScheduled(), "the hook outlived its route");
      CommandScheduler.getInstance().schedule(spin);
      sim.tick();

      java.io.PrintStream original = System.err;
      java.io.ByteArrayOutputStream console = new java.io.ByteArrayOutputStream();
      System.setErr(new java.io.PrintStream(console, true));
      SimSession.RunResult result;
      try {
        result = sim.run(handBuilt(second), 12.0, null);
      } finally {
        System.setErr(original);
      }
      assertTrue(result.commandFinished());
      assertFalse(grabbed[0], "the hook took the operator's subsystem");
      assertTrue(spin.isScheduled(), "the operator's command was interrupted");
      assertTrue(
          console
              .toString()
              .contains("[Tempo] hook command 'grab' requires Roller, which 'spin' holds; skipped"),
          console.toString());
    } finally {
      CommandScheduler.getInstance().cancelAll();
      CommandScheduler.getInstance().unregisterSubsystem(roller);
    }
  }

  /**
   * two hooks a hand-built route fires on one loop on the roller, the first refusing interruption:
   * the scheduler refuses the second, so when an operator runs it later it is held like any other
   * command and a later hand-built hook on the roller is skipped.
   */
  @Test
  void aHookTheSchedulerRefusedIsHeldWhenAnOperatorRunsIt() {
    Roller roller = new Roller();
    boolean[] grabbed = {false};
    boolean[] spun = {false};
    try {
      Command hold =
          Commands.run(() -> {}, roller)
              .withInterruptBehavior(Command.InterruptionBehavior.kCancelIncoming)
              .withName("hold");
      Command spin = Commands.run(() -> spun[0] = true, roller).withName("spin");
      Composer first = from(3.51, 4.03);
      first
          .limits(1.0, 1.5, 3.0)
          .to(2.60, 4.03)
              .run(com.tempo.Condition.when(() -> true), hold)
              .run(com.tempo.Condition.when(() -> true), spin);
      Composer second = from(2.60, 4.03);
      second
          .limits(1.0, 1.5, 3.0)
          .to(3.40, 4.03)
              .run(0, 1, Commands.run(() -> grabbed[0] = true, roller).withName("grab"));
      sim.enableAutonomous();
      assertTrue(sim.run(handBuilt(first), 12.0, null).commandFinished());
      sim.tick();
      assertFalse(spun[0], "the scheduler ran the hook it should have refused");
      CommandScheduler.getInstance().schedule(spin);
      sim.tick();
      assertTrue(spin.isScheduled());

      java.io.PrintStream original = System.err;
      java.io.ByteArrayOutputStream console = new java.io.ByteArrayOutputStream();
      System.setErr(new java.io.PrintStream(console, true));
      SimSession.RunResult result;
      try {
        result = sim.run(handBuilt(second), 12.0, null);
      } finally {
        System.setErr(original);
      }
      assertTrue(result.commandFinished());
      assertFalse(grabbed[0], "the hook took the operator's subsystem");
      assertTrue(spin.isScheduled(), "the operator's command was interrupted");
      assertTrue(
          console
              .toString()
              .contains("[Tempo] hook command 'grab' requires Roller, which 'spin' holds; skipped"),
          console.toString());
    } finally {
      CommandScheduler.getInstance().cancelAll();
      CommandScheduler.getInstance().unregisterSubsystem(roller);
    }
  }

  /**
   * a race that ends a hand-built route on the loop its hook fires: the hook starts, ends with the
   * route, and nothing is left holding its subsystem.
   */
  @Test
  void aRaceEndingAHandBuiltRouteOnItsHooksLoopLeavesNothingRunning() {
    Roller roller = new Roller();
    boolean[] fired = {false};
    int[] hookStarts = {0};
    boolean[] hookEnded = {false};
    try {
      Composer route = from(3.51, 4.03);
      route
          .limits(1.0, 1.5, 3.0)
          .to(2.60, 4.03)
              .run(
                  com.tempo.Condition.when(
                      () -> {
                        fired[0] = true;
                        return true;
                      }),
                  Commands.startRun(() -> hookStarts[0]++, () -> {}, roller)
                      .finallyDo(() -> hookEnded[0] = true)
                      .withName("spin"));
      Command race = Commands.race(handBuilt(route), Commands.waitUntil(() -> fired[0]));
      sim.enableAutonomous();
      SimSession.RunResult result = sim.run(race, 5.0, null);
      sim.tick();
      assertTrue(result.commandFinished(), "the race did not end");
      assertEquals(1, hookStarts[0], "the hook did not start once");
      assertTrue(hookEnded[0], "the hook outlived its route");
      assertEquals(null, CommandScheduler.getInstance().requiring(roller));
    } finally {
      CommandScheduler.getInstance().cancelAll();
      CommandScheduler.getInstance().unregisterSubsystem(roller);
    }
  }

  /** a later route whose start is away from where the robot stopped drives there first. */
  @Test
  void aLaterRouteThatStartsElsewhereIsReachedOnTheRobot() {
    Composer first = from(3.51, 4.03);
    first.limits(1.0, 1.5, 3.0).to(2.60, 4.03);
    Composer second =
        Composer.startAt(Pose.at(2.60, 4.83).heading(0)).originAlliance(Alliance.BLUE);
    second.limits(1.0, 1.5, 3.0).to(3.40, 4.83);
    Command auto = Setlist.named("two routes").drive(first).drive(second).command();

    sim.enableAutonomous();
    SimSession.RunResult result = sim.run(auto, 20.0, null);

    assertTrue(result.commandFinished(), "the two-route auto did not finish");
    assertTrue(
        result.endPose().getTranslation().getDistance(new Translation2d(3.40, 4.83)) < 0.25,
        "the second route ended at " + result.endPose());
  }

  private static Composer onward(double x, double y) {
    return Composer.startAt(Pose.at(x, y).heading(0)).originAlliance(Alliance.BLUE);
  }

  /**
   * a when/otherwise auto: after its first route a step senses a note, and the branch checks once
   * as the auto reaches it and drives the side it picks.
   */
  @Test
  void aBranchDrivesTheSideItsCheckPicks() {
    for (boolean hasNote : new boolean[] {true, false}) {
      Roller intake = new Roller();
      boolean[] sensed = {false};
      int[] checks = {0};
      Composer toNote = from(3.51, 4.03);
      toNote.limits(1.0, 1.5, 3.0).to(2.60, 4.03);
      Composer scoreNote = onward(2.60, 4.03);
      scoreNote.limits(1.0, 1.5, 3.0).to(2.60, 4.83);
      Composer tryAnother = onward(2.60, 4.03);
      tryAnother.limits(1.0, 1.5, 3.0).to(3.40, 4.03);
      Command auto =
          Setlist.named("If the note is there")
              .drive(toNote)
              .run(0, 1, Commands.run(() -> {}, intake).withName("intake"))
              .then(Commands.runOnce(() -> sensed[0] = hasNote, intake).withName("sense"))
              .when(
                  () -> {
                    checks[0]++;
                    return sensed[0];
                  },
                  scoreNote)
              .otherwise(tryAnother)
              .command();
      assertEquals(0, checks[0], "the branch checked before the auto reached it");

      sim.enableAutonomous();
      SimSession.RunResult result = sim.run(auto, 20.0, null);

      assertTrue(result.commandFinished(), "the branching auto did not finish");
      assertEquals(1, checks[0], "the branch checks once");
      Translation2d expected =
          hasNote ? new Translation2d(2.60, 4.83) : new Translation2d(3.40, 4.03);
      assertTrue(
          result.endPose().getTranslation().getDistance(expected) < 0.25,
          (hasNote ? "the yes side" : "the no side") + " ended at " + result.endPose());
      CommandScheduler.getInstance().unregisterSubsystem(intake);
      sim.disable();
      CommandScheduler.getInstance().cancelAll();
    }
  }

  /**
   * a whole-run window on the subsystem the last leg's runAfter needs has ended by then and does
   * not start again once that command finishes: the route is done by then.
   */
  @Test
  void aRunDuringDoesNotStartAgainAfterTheLastLegsRunAfter() {
    Roller roller = new Roller();
    int[] spinStarts = {0};
    boolean[] stowed = {false};
    Composer route = from(3.51, 4.03);
    route.limits(1.0, 1.5, 3.0).to(2.60, 4.03).to(2.60, 4.83);
    Command auto =
        Setlist.named("stow at the end")
            .drive(route)
            .run(0, 1, Commands.startRun(() -> spinStarts[0]++, () -> {}, roller).withName("spin"))
            .at(2)
            .runAfter(
                Commands.run(() -> {}, roller)
                    .withTimeout(0.1)
                    .finallyDo(() -> stowed[0] = true)
                    .withName("stow"))
            .command();

    sim.enableAutonomous();
    SimSession.RunResult result = sim.run(auto, 20.0, null);

    assertTrue(result.commandFinished(), "the auto did not finish");
    assertTrue(stowed[0], "the last leg's runAfter never ran");
    assertEquals(1, spinStarts[0], "the window started again after the last leg's runAfter");
    CommandScheduler.getInstance().unregisterSubsystem(roller);
  }

  /** a false check with no otherwise runs nothing, and the auto goes on. */
  @Test
  void aFalseCheckWithoutOtherwiseRunsNothing() {
    boolean[] ran = {false};
    boolean[] after = {false};
    Command auto =
        Setlist.named("nothing on false")
            .when(() -> false, Commands.runOnce(() -> ran[0] = true).withName("never"))
            .then(Commands.runOnce(() -> after[0] = true).withName("after"))
            .command();

    sim.enableAutonomous();
    SimSession.RunResult result = sim.run(auto, 2.0, null);

    assertTrue(result.commandFinished());
    assertFalse(ran[0], "the yes side ran on a false check");
    assertTrue(after[0], "the step after the branch never ran");
  }

  /**
   * the first route the auto starts resets odometry by its own setting, even when a branch before
   * it ran nothing: the robot is placed at its start rather than driven there.
   */
  @Test
  void theFirstRouteTheAutoStartsResetsOdometryThroughABranch() {
    sim.teleport(new Pose2d(3.51, 4.03, edu.wpi.first.math.geometry.Rotation2d.kZero));
    Composer skipped = from(3.51, 4.03);
    skipped.limits(1.0, 1.5, 3.0).to(2.60, 4.03);
    Composer first = from(2.60, 4.83);
    first.limits(1.0, 1.5, 3.0).to(3.40, 4.83);
    Command auto =
        Setlist.named("skip then drive").when(() -> false, skipped).drive(first).command();
    Pose2d[] firstTick = {null};

    sim.enableAutonomous();
    SimSession.RunResult result =
        sim.run(
            auto,
            20.0,
            (i, pose) -> {
              if (i == 0) {
                firstTick[0] = pose;
              }
            });

    assertTrue(result.commandFinished());
    assertTrue(
        firstTick[0].getTranslation().getDistance(new Translation2d(2.60, 4.83)) < 0.1,
        "the route after the branch did not reset odometry to its start: " + firstTick[0]);
    assertTrue(
        result.endPose().getTranslation().getDistance(new Translation2d(3.40, 4.83)) < 0.25,
        "the route ended at " + result.endPose());
  }

  /**
   * Step.drive carries a run's own commands into each kind of group, and the commands run as part
   * of that run.
   */
  @Test
  void aStepDriveRunsItsCommandsInEveryKindOfGroup() {
    Roller roller = new Roller();
    int[] during = {0};
    boolean[] atHalf = {false};
    boolean[] afterArrival = {false};
    boolean[] before = {false};
    Composer out = from(3.51, 4.03);
    out.limits(1.0, 1.5, 3.0).to(2.60, 4.03);
    Composer back = onward(2.60, 4.03);
    back.limits(1.0, 1.5, 3.0).to(3.51, 4.03);
    Command auto =
        Setlist.named("every group")
            .sequence(
                Step.drive(out).run(0, 1, Commands.run(() -> during[0]++, roller).withName("spin")),
                Commands.waitSeconds(0.1))
            .parallel(
                Step.drive(back)
                    .at(1)
                    .run(
                        Condition.progress(0.5),
                        Commands.runOnce(() -> atHalf[0] = true, roller).withName("half")),
                Commands.waitSeconds(0.1))
            .race(
                Step.drive(out)
                    .runAfter(Commands.runOnce(() -> afterArrival[0] = true).withName("arrived")),
                Commands.waitSeconds(15.0))
            .deadline(
                Step.drive(back)
                    .at(1)
                    .runBefore(Commands.runOnce(() -> before[0] = true, roller).withName("prime")),
                Commands.run(() -> {}).withName("idle"))
            .command();
    assertTrue(auto.getRequirements().contains(roller));

    sim.enableAutonomous();
    SimSession.RunResult result = sim.run(auto, 40.0, null);

    assertTrue(result.commandFinished(), "the grouped auto did not finish");
    assertTrue(during[0] > 10, "the sequence member's run window ran " + during[0] + " loops");
    assertTrue(atHalf[0], "the parallel member's leg trigger never fired");
    assertTrue(afterArrival[0], "the race member's runAfter never ran");
    assertTrue(before[0], "the deadline member's leg runBefore never ran");
    assertTrue(
        result.endPose().getTranslation().getDistance(new Translation2d(3.51, 4.03)) < 0.25,
        "the auto ended at " + result.endPose());
    CommandScheduler.getInstance().unregisterSubsystem(roller);
  }
}
