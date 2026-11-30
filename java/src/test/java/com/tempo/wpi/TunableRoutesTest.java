package com.tempo.wpi;

import static com.tempo.TestPoses.wpiPose;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.FollowerGains;
import com.tempo.Tempo;
import com.tempo.TempoAuto;
import com.tempo.Terrain;
import com.tempo.config.TempoConfig;
import com.tempo.config.TunableSettings;
import com.tempo.config.TunableSettings.Setting;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.ConfigHandle;
import com.tempo.internal.CoreSpeeds;
import com.tempo.internal.TestSchedulerPort;
import edu.wpi.first.math.geometry.Pose2d;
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
 * a tunable value reaches routes as its number would: a gain reaches the running route within a
 * poll, anything else reaches the next route built, and a route warmed while disabled is built
 * again once the new value has held.
 */
class TunableRoutesTest {
    private static final Pose2d START = wpiPose(1.0, 4.0, 0.0);
    private static final double DT = 0.02;
    private static final String PACK_TEXT =
        "[meta]\nname=\"T\"\nyear=2026\nversion=1\n\n"
            + "[field]\nlengthM=16.0\nwidthM=8.0\norigin=\"alwaysBlue\"\nsymmetry=\"none\"\n\n"
            + "[[terrain]]\nid=\"block\"\nshape=\"rectangle\"\nminM=[7.0,2.0]\nmaxM=[9.0,6.0]\n"
            + "alliance=\"neutral\"\n";

    @TempDir Path scratch;
    private Path pack;
    private final double[] clock = {0.0};
    private final double[] pose = {START.getX(), START.getY(), START.getRotation().getRadians()};
    private CoreSpeeds commanded = CoreSpeeds.ZERO;

    @BeforeEach
    void setUp() throws Exception {
        pack = scratch.resolve("pack.toml");
        Files.writeString(pack, PACK_TEXT);
    }

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    private void configure(TempoConfig config) {
        Tempo.resetForTesting();
        Tempo.configureForTesting(config, pack);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        WarmSelection.resetForTesting();
        clock[0] = 0.0;
        pose[0] = START.getX();
        pose[1] = START.getY();
        pose[2] = START.getRotation().getRadians();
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
            .waitsForBuildsForTesting(true);
    }

    private static Composer crossingRoute() {
        return Composer.startAt(START).originAlliance(Alliance.BLUE)
            .to(15.0, 4.0).cross(Terrain.named("block"));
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

    private static String builtBlob(TempoAuto auto) {
        return ConfigHandle.blob(auto.coordination().builtConfig());
    }

    private static String routeJson(TempoAuto auto) throws Exception {
        java.lang.reflect.Method read = TempoAuto.class.getDeclaredMethod("routeJson");
        read.setAccessible(true);
        return (String) read.invoke(auto);
    }

    private static FollowerGains appliedGains(TempoAuto auto) throws Exception {
        Field field = TempoAuto.class.getDeclaredField("liveGains");
        field.setAccessible(true);
        return (FollowerGains) field.get(auto);
    }

    @Test
    void aChangedValueReachesTheNextRouteBuilt() {
        for (Setting setting : TunableSettings.all()) {
            double[] answer = {setting.value()};
            configure(setting.withSupplier(() -> answer[0]));
            Composer route = crossingRoute();
            String asBuilt = ConfigHandle.blob(setting.withNumber(setting.value()));
            String asChanged = ConfigHandle.blob(setting.withNumber(setting.changed()));

            RouteCommand running = command(route);
            running.initialize(clock[0]);
            TempoAuto auto = running.auto();
            try {
                tick(running);
                answer[0] = setting.changed();
                for (int i = 0; i < 15; i++) {
                    tick(running);
                }
                assertEquals(asChanged, ConfigHandle.blob(Tempo.config()), setting.name());
                assertSame(auto, running.auto(), setting.name());
                assertEquals(asBuilt, builtBlob(auto),
                    setting.name() + ": the running route keeps what it was built with");
            } finally {
                running.end(true);
            }

            RouteCommand next = command(route);
            next.initialize(clock[0]);
            try {
                assertEquals(asChanged, builtBlob(next.auto()), setting.name());
            } finally {
                next.end(true);
            }
        }
    }

    @Test
    void aChangedValueBuildsAWarmedRouteAgainOnceItHasHeld() {
        for (Setting setting : TunableSettings.all()) {
            if (setting.gain()) {
                continue;
            }
            double[] answer = {setting.value()};
            configure(setting.withSupplier(() -> answer[0]));
            RouteCommand command = command(crossingRoute());
            command.warmup();
            command.settleWarmupForTesting();
            command.warmup();
            TempoAuto warmed = command.warmedAutoForTesting();
            assertNotNull(warmed, setting.name());

            answer[0] = setting.changed();
            clock[0] += 0.25;
            command.warmup();
            assertSame(warmed, command.warmedAutoForTesting(),
                setting.name() + ": first poll of the new value");
            clock[0] += 0.25;
            command.warmup();
            assertSame(warmed, command.warmedAutoForTesting(),
                setting.name() + ": second poll of the new value");
            clock[0] += 0.25;
            command.warmup();
            command.settleWarmupForTesting();
            command.warmup();
            TempoAuto rebuilt = command.warmedAutoForTesting();
            assertNotNull(rebuilt, setting.name());
            assertNotSame(warmed, rebuilt, setting.name());
            assertEquals(ConfigHandle.blob(setting.withNumber(setting.changed())),
                builtBlob(rebuilt), setting.name());
            command.dropWarmup();
        }
    }

    @Test
    void aValueThatKeepsMovingKeepsTheWarmedRouteUntilItSettles() {
        for (Setting setting : TunableSettings.all()) {
            if (setting.gain()) {
                continue;
            }
            double[] answer = {setting.value()};
            configure(setting.withSupplier(() -> answer[0]));
            RouteCommand command = command(crossingRoute());
            command.warmup();
            command.settleWarmupForTesting();
            command.warmup();
            TempoAuto warmed = command.warmedAutoForTesting();
            double step = (setting.changed() - setting.value()) / 8.0;
            for (int i = 1; i <= 8; i++) {
                answer[0] = setting.value() + step * i;
                clock[0] += 0.25;
                command.warmup();
                assertSame(warmed, command.warmedAutoForTesting(), setting.name() + " poll " + i);
            }
            for (int i = 0; i < 3; i++) {
                clock[0] += 0.25;
                command.warmup();
            }
            command.settleWarmupForTesting();
            command.warmup();
            assertNotSame(warmed, command.warmedAutoForTesting(),
                setting.name() + ": built again once the value held");
            command.dropWarmup();
        }
    }

    @Test
    void aGainChangeReachesTheRunningRouteWithinAPoll() throws Exception {
        double[] kP = {6.0};
        Setting translation = TunableSettings.all().get(0);
        configure(translation.withSupplier(() -> kP[0]));

        RouteCommand running = command(crossingRoute());
        running.initialize(clock[0]);
        try {
            for (int i = 0; i < 23; i++) {
                tick(running);
            }
            kP[0] = 9.0;
            double changedAt = clock[0];
            double appliedAt = Double.NaN;
            for (int i = 0; i < 30 && Double.isNaN(appliedAt); i++) {
                double now = clock[0];
                tick(running);
                FollowerGains applied = appliedGains(running.auto());
                if (applied != null && applied.kpXy() == 9.0) {
                    appliedAt = now;
                }
            }
            assertTrue(appliedAt - changedAt <= 0.2 + 1e-9,
                "the new gain took " + (appliedAt - changedAt) + " s");
        } finally {
            running.end(true);
        }
    }

    @Test
    void aWarmedRouteWithItsOwnReplanningIsBuiltAgainWhenAnInheritedValueMoves()
            throws Exception {
        double[] drift = {0.3};
        Setting robotDrift = TunableSettings.all().stream()
            .filter(s -> s.name().equals("drift")).findFirst().orElseThrow();
        configure(robotDrift.withSupplier(() -> drift[0]));
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE)
            .replanning(new com.tempo.config.ReplanningConfigs().blend(0.1))
            .to(15.0, 4.0).cross(Terrain.named("block"));
        RouteCommand command = command(route);
        command.warmup();
        command.settleWarmupForTesting();
        command.warmup();
        TempoAuto warmed = command.warmedAutoForTesting();
        assertNotNull(warmed);

        drift[0] = 0.4;
        for (int poll = 0; poll < 3; poll++) {
            clock[0] += 0.25;
            command.warmup();
        }
        command.settleWarmupForTesting();
        command.warmup();
        TempoAuto rebuilt = command.warmedAutoForTesting();
        assertNotNull(rebuilt);
        assertNotSame(warmed, rebuilt, "the leg inherits the robot's drift");
        assertEquals(0.4, com.google.gson.JsonParser.parseString(routeJson(rebuilt))
            .getAsJsonObject().getAsJsonArray("segments").get(0).getAsJsonObject()
            .getAsJsonObject("replan").get("trackingErrorThresholdM").getAsDouble());
        command.dropWarmup();
    }

    /**
     * pre-plans {@code route} as the disabled pick, whose freeze the loop hands to the urgent
     * helper, until the helpers are done. Returns the threads that ran the freeze.
     */
    private java.util.Set<String> freezeOnTheHelper(Composer route,
            java.util.Set<String> freezeThreads) throws Exception {
        route.runBefore(new com.tempo.internal.commands.Lifecycle() {
            @Override public java.util.Set<Object> getRequirements() {
                freezeThreads.add(Thread.currentThread().getName());
                return super.getRequirements();
            }
        });
        Setlist auto = Setlist.named("legSuppliers").drive(route);
        com.tempo.TempoAutos.prePlan(() -> auto);
        for (int loop = 0; loop < 2000
                && !(route.isFrozen() && com.tempo.internal.Background.idle()); loop++) {
            clock[0] += DT;
            Tempo.update();
            Thread.sleep(1);
        }
        assertTrue(route.isFrozen(), "the pick froze");
        return freezeThreads;
    }

    private void bindDisabledRobot() {
        Setlist.resetForTesting();
        com.tempo.internal.DirectRuns.disabledSourceForTesting(() -> false);
        com.tempo.internal.AutoRegistry.setDisabledForTesting(() -> true);
        com.tempo.internal.AutoRegistry.setHelpersIdleForTesting(() -> true);
        com.tempo.internal.Background.loopWaitsForTesting(false);
        Setlist.setSchedulerPortForTesting(new IdleScheduler().neutral());
        Setlist.setClockForTesting(() -> clock[0]);
        Setlist.configure(() -> new Pose2d(pose[0], pose[1],
                new edu.wpi.first.math.geometry.Rotation2d(pose[2])),
            reset -> { },
            speeds -> commanded = CoreSpeeds.of(speeds));
    }

    private void releaseDisabledRobot() {
        Tempo.stop();
        Setlist.resetForTesting();
        com.tempo.internal.Background.loopWaitsForTesting(null);
    }

    private static final java.util.Set<String> HELPERS = java.util.Set.of("TempoUrgent");

    @Test
    void aLegSupplierRunsOnTheLoopWhenThePickFreezesOnAHelper() throws Exception {
        configure(TunableSettings.all().get(0).withNumber(6.0));
        bindDisabledRobot();
        java.util.Set<String> suppliers = java.util.concurrent.ConcurrentHashMap.newKeySet();
        java.util.Set<String> freezes = java.util.concurrent.ConcurrentHashMap.newKeySet();
        int[] reads = {0};
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE)
            .replanning(new com.tempo.config.ReplanningConfigs().drift(() -> {
                suppliers.add(Thread.currentThread().getName());
                reads[0]++;
                return 0.33;
            }))
            .to(5.0, 4.0).to(6.0, 4.0);
        try {
            freezeOnTheHelper(route, freezes);
            assertEquals(HELPERS, freezes, "the freeze ran on the urgent helper");
            assertEquals(java.util.Set.of(Thread.currentThread().getName()), suppliers,
                "the supplier ran only on the robot loop");
            assertEquals(1, reads[0], "the legs share one read");
            TempoAuto built = ComposerAccess.newRuntime(route);
            try {
                for (int leg = 0; leg < 2; leg++) {
                    assertEquals(0.33, com.google.gson.JsonParser.parseString(routeJson(built))
                        .getAsJsonObject().getAsJsonArray("segments").get(leg).getAsJsonObject()
                        .getAsJsonObject("replan").get("trackingErrorThresholdM").getAsDouble());
                }
            } finally {
                built.close();
            }
        } finally {
            releaseDisabledRobot();
        }
    }

    @Test
    void aLegSupplierThatFailsOnTheLoopAheadOfAHelperFreezeTakesTheRobotsValue()
            throws Exception {
        Setting drift = TunableSettings.all().stream()
            .filter(s -> s.name().equals("drift")).findFirst().orElseThrow();
        configure(drift.withNumber(0.45));
        bindDisabledRobot();
        java.util.Set<String> suppliers = java.util.concurrent.ConcurrentHashMap.newKeySet();
        java.util.Set<String> freezes = java.util.concurrent.ConcurrentHashMap.newKeySet();
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE)
            .replanning(new com.tempo.config.ReplanningConfigs().drift(() -> {
                suppliers.add(Thread.currentThread().getName());
                throw new IllegalStateException("dashboard offline");
            }))
            .to(5.0, 4.0).to(6.0, 4.0);
        java.io.PrintStream original = System.err;
        java.io.ByteArrayOutputStream captured = new java.io.ByteArrayOutputStream();
        System.setErr(new java.io.PrintStream(captured, true));
        try {
            freezeOnTheHelper(route, freezes);
            System.setErr(original);
            assertEquals(HELPERS, freezes);
            assertEquals(java.util.Set.of(Thread.currentThread().getName()), suppliers);
            assertEquals(1, captured.toString().lines()
                .filter(line -> line.startsWith("[Tempo] live config value ignored:")
                    && line.contains("dashboard offline")).count());
            TempoAuto built = ComposerAccess.newRuntime(route);
            try {
                assertEquals(0.45, com.google.gson.JsonParser.parseString(routeJson(built))
                    .getAsJsonObject().getAsJsonArray("segments").get(0).getAsJsonObject()
                    .getAsJsonObject("replan").get("trackingErrorThresholdM").getAsDouble());
            } finally {
                built.close();
            }
        } finally {
            System.setErr(original);
            releaseDisabledRobot();
        }
    }

    @Test
    void suppliersAreNotReadOnEveryTick() {
        int[] reads = {0};
        Setting speed = TunableSettings.all().stream()
            .filter(s -> s.name().equals("maxVelocity")).findFirst().orElseThrow();
        configure(speed.withSupplier(() -> {
            reads[0]++;
            return speed.value();
        }));
        RouteCommand command = command(crossingRoute());
        command.initialize(clock[0]);
        try {
            int before = reads[0];
            for (int i = 0; i < 100; i++) {
                tick(command);
            }
            int sampled = reads[0] - before;
            assertTrue(sampled >= 9 && sampled <= 11,
                "100 ticks read the supplier " + sampled + " times");
        } finally {
            command.end(true);
        }
    }
}
