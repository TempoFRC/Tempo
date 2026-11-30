package com.tempo.wpi;

import static org.junit.jupiter.api.Assertions.*;

import com.tempo.internal.commands.Frameworks;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;

/** The v2 adapter keeps WPILib command identity, requirements, and lifecycle with v3 absent. */
class CommandsV2Test {
    @Test void exportsTheSameCommandAndForwardsItsLifecycle() {
        Subsystem drive = new Subsystem() {};
        List<String> events = new ArrayList<>();
        var body = new com.tempo.internal.commands.Lifecycle() {
            { addRequirements(drive); setName("route"); }
            public void initialize() { events.add("start"); }
            public void execute() { events.add("tick"); }
            public void end(boolean interrupted) { events.add("end:" + interrupted); }
            public boolean isFinished() { return events.contains("tick"); }
            public boolean runsWhenDisabled() { return true; }
            public Interruption getInterruptionBehavior() { return Interruption.CANCEL_INCOMING; }
        };
        Command command = body.command();
        assertEquals("com.tempo.internal.cmd2.Adapter", Frameworks.get().getClass().getName());
        assertSame(command, body.command());
        com.tempo.Tempo.commands().bind("neutral-route", body, com.tempo.CommandEffect.none());
        Command registered = com.tempo.Tempo.commands().get("neutral-route");
        assertSame(command, registered);
        assertEquals("route", command.getName());
        assertEquals(Set.of(drive), command.getRequirements());
        assertTrue(command.runsWhenDisabled());
        assertEquals(Command.InterruptionBehavior.CANCEL_INCOMING, command.getInterruptionBehavior());
        command.initialize(); command.execute();
        assertTrue(command.isFinished());
        command.end(false);
        assertEquals(List.of("start", "tick", "end:false"), events);
    }

    @Test void aNamedComposerExportsAV2CommandWithItsName() throws Exception {
        SetlistTest.configureTempoForTesting();
        try (var harness = new SetlistHarness()) {
            var route = com.tempo.Composer.named("Taxi")
                .startAt(new org.wpilib.math.geometry.Pose2d(2, 2,
                    org.wpilib.math.geometry.Rotation2d.fromRadians(0)))
                .to(3, 2);
            Command command = route.command();
            assertEquals("Taxi", command.getName());
            assertSame(route, com.tempo.TempoAutos.get("Taxi"));
            assertTrue(harness.run(command, 20.0));
        } finally {
            com.tempo.Tempo.resetForTesting();
        }
    }

    @Test void aPopulatedOptionIsAV2CommandThatReadsItsRequirementsLate() throws Exception {
        SetlistTest.configureTempoForTesting();
        try (var harness = new SetlistHarness()) {
            var route = com.tempo.Composer.named("Taxi")
                .startAt(new org.wpilib.math.geometry.Pose2d(2, 2,
                    org.wpilib.math.geometry.Rotation2d.fromRadians(0)));
            var chooser = new org.wpilib.tunable.Selectable<Command>();
            chooser.setDefault("Taxi");
            com.tempo.TempoAutos.populate(chooser);
            Command option = chooser.getSelected();
            assertEquals("Taxi", option.getName());
            assertFalse(route.isFrozen());
            route.to(3, 2);
            assertEquals(Set.of(harness.drive), option.getRequirements());
            assertTrue(route.isFrozen());
            assertEquals(Command.InterruptionBehavior.CANCEL_SELF, option.getInterruptionBehavior());
            assertFalse(option.runsWhenDisabled());
        } finally {
            com.tempo.Tempo.resetForTesting();
        }
    }

    @Test void teamCommandsKeepIdentityAndInterruptionBehavior() {
        Command team = new Command() {
            public InterruptionBehavior getInterruptionBehavior() { return InterruptionBehavior.CANCEL_INCOMING; }
        };
        var body = com.tempo.internal.commands.Lifecycle.from(team);
        body.prepareAtFreeze();
        assertSame(team, body.command());
        assertSame(body, com.tempo.internal.commands.Lifecycle.from(team));
        assertTrue(Frameworks.get().blocks(body, body));
    }

    @Test void aCaptureReadsV2CommandsWithinTheBudgetAndOnce() throws Exception {
        SetlistTest.configureTempoForTesting();
        var asks = new java.util.concurrent.atomic.AtomicInteger();
        final class Slow extends Command {
            private void note() {
                asks.incrementAndGet();
                long end = System.nanoTime() + 20_000L;
                while (System.nanoTime() < end) Thread.onSpinWait();
            }
            @Override public Set<Subsystem> getRequirements() {
                note();
                return super.getRequirements();
            }
            @Override public String getName() {
                note();
                return super.getName();
            }
            @Override public boolean runsWhenDisabled() {
                note();
                return false;
            }
            @Override public InterruptionBehavior getInterruptionBehavior() {
                note();
                return InterruptionBehavior.CANCEL_SELF;
            }
        }
        // its 1 ms at 20 us a question, one command past it, and a loop straddling two windows
        int mostInALoop = 2 * (50 + 5);
        try {
            com.tempo.internal.Background.loopWaitsForTesting(false);
            while (!com.tempo.internal.commands.Lifecycle.readNewInputsOnLoop()) Thread.sleep(16);
            Thread.sleep(16);
            var held = new java.util.ArrayList<com.tempo.internal.commands.Lifecycle>();
            for (int i = 0; i < 300; i++) {
                held.add(com.tempo.internal.commands.Lifecycle.from(new Slow()));
            }
            com.tempo.internal.BuildInputs.capture().release();
            int first = asks.getAndSet(0);
            assertTrue(first > 0 && first <= mostInALoop, "one capture asked " + first);
            int total = first;
            boolean done = false;
            for (int loop = 0; loop < 2000 && !done; loop++) {
                Thread.sleep(16);
                done = com.tempo.internal.commands.Lifecycle.readNewInputsOnLoop();
                int asked = asks.getAndSet(0);
                assertTrue(asked <= mostInALoop, "one loop asked " + asked);
                total += asked;
            }
            assertTrue(done, "the reads finished");
            // the requirements as it is wrapped, then the four questions a freeze asks
            assertEquals(300 * 5, total, "each command was read once");
            assertEquals(300, held.size());
        } finally {
            com.tempo.internal.Background.loopWaitsForTesting(null);
            com.tempo.Tempo.resetForTesting();
        }
    }

    @Test void aStartDoesNotWaitOnTheReadBudgetForV2Commands() throws Exception {
        SetlistTest.configureTempoForTesting();
        var others = new java.util.concurrent.atomic.AtomicInteger();
        var own = new java.util.concurrent.atomic.AtomicInteger();
        Set<String> ownThreads = java.util.concurrent.ConcurrentHashMap.newKeySet();
        final class Slow extends Command {
            private final java.util.concurrent.atomic.AtomicInteger asks;
            private final Set<String> threads;
            Slow(java.util.concurrent.atomic.AtomicInteger asks, Set<String> threads) {
                this.asks = asks;
                this.threads = threads;
            }
            private void note() {
                threads.add(Thread.currentThread().getName());
                asks.incrementAndGet();
                long end = System.nanoTime() + 20_000L;
                while (System.nanoTime() < end) Thread.onSpinWait();
            }
            @Override public Set<Subsystem> getRequirements() {
                note();
                return super.getRequirements();
            }
            @Override public String getName() {
                note();
                return super.getName();
            }
            @Override public boolean runsWhenDisabled() {
                note();
                return false;
            }
            @Override public InterruptionBehavior getInterruptionBehavior() {
                note();
                return InterruptionBehavior.CANCEL_SELF;
            }
        }
        var start = new org.wpilib.math.geometry.Pose2d(2, 2,
            org.wpilib.math.geometry.Rotation2d.fromRadians(0));
        try (var harness = new SetlistHarness()) {
            com.tempo.internal.Background.loopWaitsForTesting(false);
            while (!com.tempo.internal.commands.Lifecycle.readNewInputsOnLoop()) Thread.sleep(16);
            var held = new java.util.ArrayList<com.tempo.internal.commands.Lifecycle>();
            for (int i = 0; i < 400; i++) {
                held.add(com.tempo.internal.commands.Lifecycle.from(
                    new Slow(others, java.util.concurrent.ConcurrentHashMap.newKeySet())));
            }
            var route = com.tempo.Composer.startAt(start).to(3, 2);
            for (int i = 0; i < 60; i++) route.run(0.5, new Slow(own, ownThreads));
            RouteCommand command = new RouteCommand(harness.drive, () -> start, reset -> { },
                speeds -> { }, () -> com.tempo.internal.ComposerAccess.newRuntime(route),
                RouteCommand.ResetPolicy.AUTHORED, () -> harness.t, harness.scheduler.neutral());
            try {
                command.initialize(harness.t);
                for (int loop = 0; loop < 5000 && command.startPendingForTesting(); loop++) {
                    Thread.sleep(1);
                    harness.t += SetlistHarness.DT;
                    command.execute();
                }
                assertFalse(command.startPendingForTesting(), "the start never went ahead");
                assertNotNull(command.auto(), "the route started");
                assertTrue(others.get() < 400 * 5, "the start waited: " + others.get());
                assertTrue(own.get() > 0);
                assertEquals(Set.of(Thread.currentThread().getName()), ownThreads);
                assertEquals(400, held.size());
            } finally {
                command.end(true);
            }
        } finally {
            com.tempo.internal.Background.loopWaitsForTesting(null);
            com.tempo.Tempo.resetForTesting();
        }
    }

    @Test void aFreezeOnTheHelperAsksAV2CommandNothing() throws Exception {
        SetlistTest.configureTempoForTesting();
        Set<String> asked = java.util.concurrent.ConcurrentHashMap.newKeySet();
        Set<String> frozeOn = java.util.concurrent.ConcurrentHashMap.newKeySet();
        Subsystem arm = new Subsystem() {};
        final class Team extends Command {
            Team() { addRequirements(arm); }
            private void note() { asked.add(Thread.currentThread().getName()); }
            @Override public Set<Subsystem> getRequirements() {
                note();
                return super.getRequirements();
            }
            @Override public String getName() {
                note();
                return super.getName();
            }
            @Override public boolean runsWhenDisabled() {
                note();
                return false;
            }
            @Override public InterruptionBehavior getInterruptionBehavior() {
                note();
                return InterruptionBehavior.CANCEL_SELF;
            }
        }
        var start = new org.wpilib.math.geometry.Pose2d(2, 2,
            org.wpilib.math.geometry.Rotation2d.fromRadians(0));
        try (var harness = new SetlistHarness()) {
            com.tempo.internal.AutoRegistry.setDisabledForTesting(() -> true);
            com.tempo.internal.AutoRegistry.setHelpersIdleForTesting(() -> true);
            com.tempo.internal.Background.loopWaitsForTesting(false);
            var route = com.tempo.Composer.startAt(start).to(3, 2)
                .runBefore(new Team())
                .runBefore(new com.tempo.internal.commands.Lifecycle() {
                    @Override public Set<Object> getRequirements() {
                        frozeOn.add(Thread.currentThread().getName());
                        return super.getRequirements();
                    }
                });
            Setlist auto = Setlist.named("teamV2").drive(route).then(new Team());
            com.tempo.TempoAutos.prePlan(() -> auto);
            for (int loop = 0; loop < 2000
                    && !(route.isFrozen() && com.tempo.internal.Background.idle()); loop++) {
                com.tempo.internal.AutoRegistry.tick(false);
                Thread.sleep(1);
            }
            assertTrue(route.isFrozen());
            assertTrue(frozeOn.contains("TempoUrgent"), "the freeze ran on the helper: " + frozeOn);
            assertEquals(Set.of(Thread.currentThread().getName()), asked);
        } finally {
            com.tempo.Tempo.resetForTesting();
        }
    }
}
