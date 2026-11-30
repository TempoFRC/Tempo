package com.tempo.wpi;

import com.tempo.config.MecanumConfigs;
import com.tempo.config.LimitsConfigs;
import static com.tempo.testcommands.TestCommands.*;

import com.tempo.internal.CoreSpeeds;

import static com.tempo.TestPoses.wpiPose;

import edu.wpi.first.math.geometry.Rotation2d;

import edu.wpi.first.math.geometry.Pose2d;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.FollowerGains;
import com.tempo.PIDConstants;
import com.tempo.Tempo;
import com.tempo.TempoAuto;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.LiveConfig;
import com.tempo.internal.TestSchedulerPort;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.lang.reflect.Field;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.function.Consumer;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * a route command samples the live config at 5 Hz: a new gain reaches the running route within
 * 200 ms, a new limit waits for the next route built, and a route warmed while disabled is built
 * again from the new limit. Suppliers are never read on every tick.
 */
class LiveTuningTest {
    private static final Pose2d START = wpiPose(2.0, 10.0, 0.0);
    private static final double DT = 0.02;
    @TempDir Path scratch;

    private final double[] clock = {0.0};
    private final double[] kp = {5.0};
    private final double[] speed = {3.0};
    private final int[] reads = {0};
    // a robot that follows the commanded speeds exactly: x, y, heading.
    private final double[] pose = {START.getX(), START.getY(), START.getRotation().getRadians()};
    private CoreSpeeds commanded = CoreSpeeds.ZERO;

    @BeforeEach
    void setUp() throws Exception {
        Path pack = scratch.resolve("pack.toml");
        Files.writeString(pack, """
            [meta]
            name = "LiveTuning"
            year = 2026
            schemaVersion = 1
            tempoVersion = "^1.0"
            [field]
            lengthM = 20.0
            widthM = 20.0
            origin = "alwaysBlue"
            [mirroring.alliance]
            strategy = "centerRotate"
            fieldCenterM = [10.0, 10.0]
            [mirroring.naming]
            allianceSwaps = []
            symmetrySwaps = []
            """);
        Tempo.configureForTesting(new TempoConfig().withMecanum(new MecanumConfigs()).withFootprint(RobotFootprint.circle(0.4)).withLimits(new LimitsConfigs().maxVelocity(() -> speed[0])
                    .maxAcceleration(Units.MetersPerSecondPerSecond.of(3.0))).withTunablePID(() -> {
                    reads[0]++;
                    return new PIDConstants(kp[0]);
                }, () -> new PIDConstants(4.0)), pack);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        WarmSelection.resetForTesting();
    }

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    private static final class IdleScheduler implements TestSchedulerPort {
        @Override public boolean isScheduled(Command command) { return false; }
        @Override public void schedule(Command command) {}
        @Override public void cancel(Command command) {}
        @Override public Command requiring(Subsystem subsystem) { return null; }
        @Override public Command defaultCommand(Subsystem subsystem) { return null; }
        @Override public Object identity() { return this; }
        @Override public void onCommandEnd(Consumer<Command> action) {}
        @Override public void onCommandInitialize(Consumer<Command> action) {}
        @Override public void onLoopStart(Runnable action) {}
    }

    private RouteCommand command(Composer route) {
        return new RouteCommand(new Subsystem() {},
            () -> new Pose2d(pose[0], pose[1],
                new edu.wpi.first.math.geometry.Rotation2d(pose[2])),
            reset -> {
                pose[0] = reset.getX();
                pose[1] = reset.getY();
                pose[2] = reset.getRotation().getRadians();
            },
            speeds -> commanded = CoreSpeeds.of(speeds),
            () -> ComposerAccess.newRuntime(route), RouteCommand.ResetPolicy.FORCE_RESET,
            () -> clock[0], new IdleScheduler().neutral())
            // the run starts in initialize, so every tick counted below drives.
            .waitsForBuildsForTesting(true);
    }

    private static Composer longRoute() {
        return Composer.startAt(START).originAlliance(Alliance.NEUTRAL).to(18.0, 10.0);
    }

    private static FollowerGains appliedGains(TempoAuto auto) throws Exception {
        Field field = TempoAuto.class.getDeclaredField("liveGains");
        field.setAccessible(true);
        return (FollowerGains) field.get(auto);
    }

    private void tick(RouteCommand command) {
        command.execute();
        double cos = Math.cos(pose[2]);
        double sin = Math.sin(pose[2]);
        pose[0] += (commanded.vxMps() * cos - commanded.vyMps() * sin) * DT;
        pose[1] += (commanded.vxMps() * sin + commanded.vyMps() * cos) * DT;
        pose[2] += commanded.omegaRadPs() * DT;
        clock[0] += DT;
    }

    @Test
    void aGainChangeReachesTheRunningRouteWithin200Milliseconds() throws Exception {
        RouteCommand command = command(longRoute());
        command.initialize(clock[0]);
        try {
            for (int i = 0; i < 23; i++) {
                tick(command);
            }
            kp[0] = 9.0;
            double changedAt = clock[0];
            double appliedAt = Double.NaN;
            for (int i = 0; i < 30 && Double.isNaN(appliedAt); i++) {
                double now = clock[0];
                tick(command);
                FollowerGains applied = appliedGains(command.auto());
                if (applied != null && applied.kpXy() == 9.0) {
                    appliedAt = now;
                }
            }
            assertTrue(appliedAt - changedAt <= 0.2 + 1e-9,
                "the new gain took " + (appliedAt - changedAt) + " s");
        } finally {
            command.end(true);
        }
    }

    @Test
    void suppliersAreNotReadOnEveryTick() {
        RouteCommand command = command(longRoute());
        command.initialize(clock[0]);
        try {
            int before = reads[0];
            for (int i = 0; i < 100; i++) {
                tick(command);
            }
            int sampled = reads[0] - before;
            // two seconds of 20 ms ticks: ten samples at 5 Hz.
            assertTrue(sampled <= 11, "100 ticks read the supplier " + sampled + " times");
            assertTrue(sampled >= 9, "100 ticks read the supplier only " + sampled + " times");
        } finally {
            command.end(true);
        }
    }

    @Test
    void aLimitChangeWhileDisabledBuildsTheWarmedRouteAgain() {
        RouteCommand command = command(longRoute());
        command.warmup();
        command.settleWarmupForTesting();
        command.warmup();
        TempoAuto warmed = command.warmedAutoForTesting();
        assertNotNull(warmed);
        assertEquals(3.0, warmed.coordination().builtConfig().constraints().maxVelocityMps());

        speed[0] = 2.0;
        // the new limit holds for two polls before the warmed route is built again.
        clock[0] += 0.25;
        command.warmup();
        assertSame(warmed, command.warmedAutoForTesting(), "first poll of the new limit");
        clock[0] += 0.25;
        command.warmup();
        assertSame(warmed, command.warmedAutoForTesting(), "second poll of the new limit");
        clock[0] += 0.25;
        java.io.PrintStream original = System.err;
        java.io.ByteArrayOutputStream captured = new java.io.ByteArrayOutputStream();
        System.setErr(new java.io.PrintStream(
            captured, true, java.nio.charset.StandardCharsets.UTF_8));
        try {
            command.warmup();
            com.tempo.internal.TempoConsole.flush();
        } finally {
            System.setErr(original);
        }
        assertTrue(captured.toString(java.nio.charset.StandardCharsets.UTF_8)
                .contains("[Tempo] limits changed while disabled; preparing the auto again"),
            captured.toString(java.nio.charset.StandardCharsets.UTF_8));
        command.settleWarmupForTesting();
        command.warmup();
        TempoAuto rebuilt = command.warmedAutoForTesting();
        assertNotNull(rebuilt);
        assertNotSame(warmed, rebuilt);
        assertEquals(2.0, rebuilt.coordination().builtConfig().constraints().maxVelocityMps());
        command.dropWarmup();
    }

    @Test
    void aLimitThatKeepsMovingWhileDisabledKeepsTheWarmedRouteUntilItSettles() {
        RouteCommand command = command(longRoute());
        command.warmup();
        command.settleWarmupForTesting();
        command.warmup();
        TempoAuto warmed = command.warmedAutoForTesting();
        for (int i = 0; i < 10; i++) {
            speed[0] = 2.0 + 0.1 * (i % 3);
            clock[0] += 0.25;
            command.warmup();
            assertSame(warmed, command.warmedAutoForTesting(), "jitter poll " + i);
        }
        speed[0] = 2.5;
        for (int i = 0; i < 3; i++) {
            clock[0] += 0.25;
            command.warmup();
        }
        command.settleWarmupForTesting();
        command.warmup();
        TempoAuto rebuilt = command.warmedAutoForTesting();
        assertNotSame(warmed, rebuilt);
        assertEquals(2.5, rebuilt.coordination().builtConfig().constraints().maxVelocityMps());
        command.dropWarmup();
    }

    @Test
    void aLimitChangedJustBeforeEnableReachesThatRun() {
        RouteCommand command = command(longRoute());
        command.warmup();
        command.settleWarmupForTesting();
        command.warmup();
        TempoAuto warmed = command.warmedAutoForTesting();
        speed[0] = 2.0;
        // one poll sees the new limit; the warm-up's debounce has not run out before enable.
        clock[0] += 0.25;
        command.warmup();
        assertSame(warmed, command.warmedAutoForTesting());
        command.initialize(clock[0]);
        try {
            assertNotSame(warmed, command.auto());
            assertEquals(2.0,
                command.auto().coordination().builtConfig().constraints().maxVelocityMps());
        } finally {
            command.end(true);
        }
    }

    @Test
    void aLimitChangedJustBeforeAStartWithoutTheSchedulerReachesThatRun() {
        Setlist.resetForTesting();
        com.tempo.internal.DirectRuns.disabledSourceForTesting(() -> false);
        Setlist.setClockForTesting(() -> clock[0]);
        Setlist.configure(() -> new Pose2d(pose[0], pose[1],
                new edu.wpi.first.math.geometry.Rotation2d(pose[2])),
            reset -> { },
            speeds -> commanded = CoreSpeeds.of(speeds));
        Setlist auto = Setlist.named("live").drive(longRoute());
        try {
            auto.warmup();
            RouteCommand route = Setlist.rootRoutesForTesting(lifecycle(exported(auto.startRootForTesting()))).get(0);
            route.waitsForBuildsForTesting(true);
            route.settleWarmupForTesting();
            auto.warmup();
            TempoAuto warmed = route.warmedAutoForTesting();
            speed[0] = 2.0;
            // one poll sees the new limit; the warm-up's debounce has not run out before start.
            clock[0] += 0.25;
            auto.warmup();
            assertSame(warmed, route.warmedAutoForTesting());
            auto.start();
            Tempo.update();
            assertNotSame(warmed, route.auto());
            assertEquals(2.0,
                route.auto().coordination().builtConfig().constraints().maxVelocityMps());
        } finally {
            Tempo.stop();
            Setlist.resetForTesting();
        }
    }

    @Test
    void aLimitChangedWhileDisabledReplansThePrePlannedPickWithinTwoPolls() {
        Setlist.resetForTesting();
        com.tempo.internal.DirectRuns.disabledSourceForTesting(() -> false);
        boolean[] disabled = {true};
        com.tempo.internal.AutoRegistry.setDisabledForTesting(() -> disabled[0]);
        com.tempo.internal.AutoRegistry.setHelpersIdleForTesting(() -> true);
        Setlist.setSchedulerPortForTesting(new IdleScheduler().neutral());
        Setlist.setClockForTesting(() -> clock[0]);
        Setlist.configure(() -> new Pose2d(pose[0], pose[1],
                new edu.wpi.first.math.geometry.Rotation2d(pose[2])),
            reset -> { },
            speeds -> commanded = CoreSpeeds.of(speeds));
        Setlist auto = Setlist.named("live").drive(longRoute());
        com.tempo.TempoAutos.prePlan(() -> auto);
        try {
            Tempo.update();
            RouteCommand route = Setlist.rootRoutesForTesting(
                lifecycle(exported(auto.startRootForTesting()))).get(0);
            TempoAuto warmed = route.warmedAutoForTesting();
            assertNotNull(warmed);
            speed[0] = 2.0;
            double changedAt = clock[0];
            TempoAuto rebuilt = warmed;
            while (rebuilt == warmed && clock[0] - changedAt < 2.0) {
                clock[0] += DT;
                Tempo.update();
                TempoAuto now = route.warmedAutoForTesting();
                if (now != null) rebuilt = now;
            }
            // a 200 ms poll sees the new limit, and two more polls find it held.
            double replannedAfterS = clock[0] - changedAt;
            assertTrue(replannedAfterS <= 3 * LiveConfig.PERIOD_S + 2 * DT,
                "replanned " + replannedAfterS + " s after the change");
            assertEquals(2.0, rebuilt.coordination().builtConfig().constraints().maxVelocityMps());
            disabled[0] = false;
            auto.start();
            Tempo.update();
            assertSame(rebuilt, route.auto(), "the start planned again");
        } finally {
            Tempo.stop();
            Setlist.resetForTesting();
        }
    }

    @Test
    void aGainChangeWhileDisabledKeepsTheWarmedRoute() {
        RouteCommand command = command(longRoute());
        command.warmup();
        command.settleWarmupForTesting();
        command.warmup();
        TempoAuto warmed = command.warmedAutoForTesting();
        kp[0] = 7.0;
        clock[0] += 0.25;
        command.warmup();
        assertSame(warmed, command.warmedAutoForTesting());
        command.dropWarmup();
    }

    @Test
    void aLimitChangeWhileEnabledWaitsForTheNextRoute() {
        Composer route = longRoute();
        RouteCommand running = command(route);
        running.initialize(clock[0]);
        TempoAuto auto = running.auto();
        try {
            tick(running);
            speed[0] = 2.0;
            for (int i = 0; i < 20; i++) {
                tick(running);
            }
            assertEquals(2.0, Tempo.config().constraints().maxVelocityMps(),
                "the running route sampled the change");
            assertSame(auto, running.auto());
            assertEquals(3.0, auto.coordination().builtConfig().constraints().maxVelocityMps(),
                "the running route keeps the limits it was planned with");
        } finally {
            running.end(true);
        }
        RouteCommand next = command(route);
        next.initialize(clock[0]);
        try {
            assertEquals(2.0,
                next.auto().coordination().builtConfig().constraints().maxVelocityMps());
        } finally {
            next.end(true);
        }
    }
}
