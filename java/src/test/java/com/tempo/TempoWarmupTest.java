package com.tempo;

import com.tempo.config.TankConfigs;
import com.tempo.config.TankSideConfigs;
import com.tempo.config.TestConfigs;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.TempoConsole;
import com.tempo.internal.WarmupAccess;
import com.tempo.logging.TempoLogging;
import com.tempo.logging.TempoWarning;
import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Consumer;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * the boot warm-up runs the throwaway route commands through initialize, execute and end
 * without a line on the console, and hands its logging consumers nothing.
 */
class TempoWarmupTest {

    private static final String PACK = """
        [meta]
        name = "WarmupProbe"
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
        """;

    private Path packPath;

    @BeforeEach
    void setUp() throws Exception {
        packPath = Files.createTempFile("tempo-warmup-", ".toml");
        Files.writeString(packPath, PACK);
        Tempo.configureForTesting(
            TestConfigs.exact(ReplanSettings.defaults(), TrajectoryConstraints.defaults(),
                FollowerGains.defaults(), RobotFootprint.circle(0.4)),
            packPath);
    }

    @AfterEach
    void tearDown() throws Exception {
        Tempo.resetForTesting();
        Files.deleteIfExists(packPath);
    }

    @Test
    void aFieldCenterPackIsProbedFromItsOwnOrigin() throws Exception {
        Tempo.resetForTesting();
        Files.writeString(packPath, """
            [meta]
            name = "CenterWarmupProbe"
            year = 2027
            version = 1
            [field]
            lengthM = 20.0
            widthM = 20.0
            origin = "fieldCenter"
            symmetry = "rotational"
            """);
        Tempo.configureForTesting(
            TestConfigs.exact(ReplanSettings.defaults(), TrajectoryConstraints.defaults(),
                FollowerGains.defaults(), RobotFootprint.circle(0.4)),
            packPath);
        Field routeCommands = WarmupAccess.class.getDeclaredField("routeCommands");
        routeCommands.setAccessible(true);
        Class.forName("com.tempo.wpi.RouteWarmup");
        Object real = routeCommands.get(null);
        AtomicReference<double[]> probed = new AtomicReference<>();
        WarmupAccess.install(probed::set);
        try {
            Method warmup = Tempo.class.getDeclaredMethod("runWarmup");
            warmup.setAccessible(true);
            warmup.invoke(null);
        } finally {
            routeCommands.set(null, real);
        }
        // the first probe, a fifth of the way in from the corner at the field's low x and y.
        assertArrayEquals(new double[] {-6.0, -6.0, 1.0, 0.6}, probed.get(), 1e-9);
    }

    private static String console(Runnable body) {
        PrintStream out = System.out;
        PrintStream err = System.err;
        ByteArrayOutputStream captured = new ByteArrayOutputStream();
        PrintStream sink = new PrintStream(captured, true, StandardCharsets.UTF_8);
        System.setOut(sink);
        System.setErr(sink);
        try {
            body.run();
            TempoConsole.flush();
        } finally {
            System.setOut(out);
            System.setErr(err);
        }
        return captured.toString(StandardCharsets.UTF_8);
    }

    @Test
    void theWarmupPrintsNothingAndSkipsNothing() throws Exception {
        Method warmup = Tempo.class.getDeclaredMethod("runWarmup");
        warmup.setAccessible(true);
        long start = System.nanoTime();
        String printed;
        TempoLogging.silence(TempoWarning.Code.PLAN_WAIT, false);
        try {
            printed = console(() -> {
                try {
                    warmup.invoke(null);
                } catch (ReflectiveOperationException failure) {
                    throw new AssertionError(failure);
                }
            });
        } finally {
            TempoLogging.silence(TempoWarning.Code.PLAN_WAIT, true);
        }
        assertFalse(printed.contains("warmup skipped"), printed);
        assertFalse(printed.contains("first tick"), "a throwaway route says nothing: " + printed);
        assertFalse(printed.contains("failed"), printed);
        assertEquals("", printed.replaceAll("(?m)^\\[Tempo\\] arrival\\(through\\).*$", "").trim(),
            "the warm-up printed: " + printed);
        assertTrue(System.nanoTime() - start < 120_000_000_000L);
    }

    @Test
    void theWarmupRunsOnATankDrive() throws Exception {
        var side = new TankSideConfigs().motor(edu.wpi.first.math.system.plant.DCMotor.getKrakenX60Foc(1)).ratio(8.45).motorCount(2).wheelRadius(0.0762).statorCurrentLimit(60.0);
        Tempo.configureForTesting(
            new TempoConfig().withTank(new TankConfigs().left(side).right(side).topSpeed(5.2).trackWidth(0.6)).withMass(edu.wpi.first.units.Units.Kilograms.of(54.0)).withFootprint(RobotFootprint.circle(0.4)),
            packPath);
        Method warmup = Tempo.class.getDeclaredMethod("runWarmup");
        warmup.setAccessible(true);
        String printed = console(() -> {
            try {
                warmup.invoke(null);
            } catch (ReflectiveOperationException failure) {
                throw new AssertionError(failure);
            }
        });
        assertFalse(printed.contains("warmup skipped"), printed);
        assertFalse(printed.contains("failed"), printed);
    }

    @Test
    void theWarmupLogsNothing() throws Exception {
        java.util.List<Object> logged = new java.util.ArrayList<>();
        com.tempo.logging.TempoLogging.pose(logged::add).speeds(logged::add).state(logged::add)
            .commands(logged::add).arrivals(logged::add).apply();
        Method warmup = Tempo.class.getDeclaredMethod("runWarmup");
        warmup.setAccessible(true);
        console(() -> {
            try {
                warmup.invoke(null);
            } catch (ReflectiveOperationException failure) {
                throw new AssertionError(failure);
            }
        });
        assertTrue(logged.isEmpty(), "the warm-up's routes logged " + logged);
    }

    @Test
    void theWarmupNeverAsksTheRobotsAllianceSource() throws Exception {
        int[] asked = {0};
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> {
            asked[0]++;
            return Alliance.RED;
        });
        Method warmup = Tempo.class.getDeclaredMethod("runWarmup");
        warmup.setAccessible(true);
        console(() -> {
            try {
                warmup.invoke(null);
            } catch (ReflectiveOperationException failure) {
                throw new AssertionError(failure);
            }
        });
        assertEquals(0, asked[0], "the warm-up asked the robot's alliance source");
    }

    /**
     * a boot warm-up that finds the robot enabled stops before its first throwaway route, so it
     * never holds a lock or a core an auto needs.
     */
    @Test
    void aBootWarmupStoppedByAnEnableRunsNoRoute() throws Exception {
        Field routeCommands = WarmupAccess.class.getDeclaredField("routeCommands");
        routeCommands.setAccessible(true);
        Class.forName("com.tempo.wpi.RouteWarmup");
        Object real = routeCommands.get(null);
        AtomicBoolean ran = new AtomicBoolean();
        WarmupAccess.install(spot -> ran.set(true));
        try {
            String printed = console(() -> {
                Thread warmup = Tempo.startWarmup(() -> { }, () -> false);
                try {
                    warmup.join(120_000);
                } catch (InterruptedException interrupted) {
                    throw new AssertionError(interrupted);
                }
                assertFalse(warmup.isAlive(), "the stopped warm-up never ended");
            });
            assertFalse(ran.get(), "a stopped warm-up ran the throwaway route commands");
            assertEquals("", printed.trim(), "a stopped warm-up printed: " + printed);
        } finally {
            routeCommands.set(null, real);
        }
    }

    /** only a boot warm-up waits for the robot's first pre-planning loop, and stops waiting at enable. */
    @Test
    void onlyABootWarmupWaitsForTheFirstLoop() throws Exception {
        long start = System.nanoTime();
        WarmupAccess.awaitFirstLoop(() -> false);
        assertTrue(System.nanoTime() - start < 1_000_000_000L,
            "a warm-up robot code started waited for a loop");

        AtomicBoolean ticked = new AtomicBoolean();
        Thread tick = new Thread(() -> {
            try {
                Thread.sleep(200);
            } catch (InterruptedException interrupted) {
                return;
            }
            ticked.set(true);
        });
        tick.start();
        start = System.nanoTime();
        WarmupAccess.whileTrue(() -> true, () -> WarmupAccess.awaitFirstLoop(ticked::get));
        long waited = System.nanoTime() - start;
        assertTrue(ticked.get(), "the boot warm-up went on before the first loop");
        assertTrue(waited < 4_000_000_000L, "the boot warm-up waited past the first loop");
        tick.join();

        AtomicBoolean disabled = new AtomicBoolean(true);
        Thread enable = new Thread(() -> {
            try {
                Thread.sleep(200);
            } catch (InterruptedException interrupted) {
                return;
            }
            disabled.set(false);
        });
        enable.start();
        start = System.nanoTime();
        WarmupAccess.whileTrue(disabled::get, () -> {
            WarmupAccess.awaitFirstLoop(() -> false);
            assertTrue(WarmupAccess.stopping(), "an enabled robot did not stop the warm-up");
        });
        assertTrue(System.nanoTime() - start < 4_000_000_000L, "the enable did not end the wait");
        assertFalse(WarmupAccess.stopping(), "the stop outlived its warm-up");
        enable.join();
    }

    /** a pre-planning loop that has run to its end lets the boot warm-up build its routes. */
    @Test
    void aPrePlanningLoopMarksItsEnd() {
        com.tempo.internal.AutoRegistry.resetForTesting();
        assertFalse(com.tempo.internal.AutoRegistry.loopTicked());
        com.tempo.internal.AutoRegistry.tick(true);
        assertTrue(com.tempo.internal.AutoRegistry.loopTicked());
        com.tempo.internal.AutoRegistry.resetForTesting();
        assertFalse(com.tempo.internal.AutoRegistry.loopTicked());
    }

    /**
     * a configure that replaces the pack while the warm-up runs leaves the warm-up on the pack
     * it started with; that pack closes once the warm-up has ended.
     */
    @Test
    void aConfigureDuringTheWarmupLetsItFinishOnThePackItStartedWith() throws Exception {
        GamePack started = Tempo.pack();
        CountDownLatch inside = new CountDownLatch(1);
        CountDownLatch proceed = new CountDownLatch(1);
        AtomicReference<GamePack> seen = new AtomicReference<>();
        AtomicBoolean openInside = new AtomicBoolean();
        Field routeCommands = WarmupAccess.class.getDeclaredField("routeCommands");
        routeCommands.setAccessible(true);
        // load the real route warm-up so it can be put back afterwards.
        Class.forName("com.tempo.wpi.RouteWarmup");
        Object real = routeCommands.get(null);
        WarmupAccess.install(spot -> {
            seen.set(Tempo.pack());
            inside.countDown();
            try {
                proceed.await(30, TimeUnit.SECONDS);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
            }
            openInside.set(!isClosed(started));
            @SuppressWarnings("unchecked")
            Consumer<double[]> delegate = (Consumer<double[]>) real;
            delegate.accept(spot);
        });
        try {
            Thread warmup = Tempo.startWarmup(() -> { });
            assertTrue(inside.await(120, TimeUnit.SECONDS), "the warm-up never reached its end");
            Path replacement = Files.createTempFile("tempo-warmup-replacement-", ".toml");
            try {
                Files.writeString(replacement, PACK.replace("WarmupProbe", "Replacement"));
                Tempo.configureForTesting(
                    TestConfigs.exact(ReplanSettings.defaults(), TrajectoryConstraints.defaults(),
                        FollowerGains.defaults(), RobotFootprint.circle(0.4)),
                    replacement);
            } finally {
                Files.deleteIfExists(replacement);
            }
            assertFalse(isClosed(started), "configure closed the pack the warm-up is using");
            proceed.countDown();
            warmup.join(120_000);
            assertFalse(warmup.isAlive(), "the warm-up never finished");
            assertSame(started, seen.get(), "the warm-up read the replacing pack");
            assertTrue(openInside.get(), "the pack closed before the warm-up was done with it");
            assertTrue(isClosed(started), "the replaced pack outlived the warm-up");
        } finally {
            proceed.countDown();
            routeCommands.set(null, real);
        }
    }

    private static boolean isClosed(GamePack pack) {
        try {
            Field handle = GamePack.class.getDeclaredField("handle");
            handle.setAccessible(true);
            return handle.get(pack) == null;
        } catch (ReflectiveOperationException error) {
            throw new AssertionError(error);
        }
    }
}
