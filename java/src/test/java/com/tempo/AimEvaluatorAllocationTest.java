package com.tempo;

import com.tempo.config.TestConfigs;
import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.HeadingSpec;
import com.tempo.internal.Point2d;
import java.io.IOException;
import java.lang.management.ManagementFactory;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * an aim still waiting for its field event asks the pack about it on every tick.
 *
 * <p>an aim latches once it arms and is never evaluated again, so the ticks that cost
 * something are the ones before that: a {@code Condition.entered(zone)} aim queries the
 * zone each tick until the robot crosses into it, and a {@code Condition.passed(id)} aim
 * reads the element's bounds each tick until it is past. Both run inside the standalone
 * replanner's 50 Hz tick. Measured with the thread's own allocation counter, as the tick
 * and driving-step pins are.
 */
class AimEvaluatorAllocationTest {

    // the zone and the element both sit in the far corner, so neither aim ever arms and
    // every tick of the measurement takes the query.
    private static final String PACK = """
        [meta]
        name = "AimEvaluatorAllocation"
        year = 2026
        version = 1

        [field]
        lengthM = 20.0
        widthM = 20.0
        origin = "alwaysBlue"
        symmetry = "none"

        [[obstacles]]
        id = "corner"
        shape = "rectangle"
        minM = [18.0, 18.0]
        maxM = [19.0, 19.0]

        [[regions]]
        id = "far"
        shape = "rectangle"
        minM = [18.0, 18.0]
        maxM = [19.0, 19.0]
        """;

    private static final CorePose START = new CorePose(2.0, 10.0, 0.0);
    // a thousand ticks of a leg with two waiting aims held 261,312 bytes, which is the
    // tick pin's own steady state plus a few bytes: the zone query and the element
    // projection answer off storage the evaluator resolved once. A by-value point and a
    // fresh id encoding per query cost about 1.8 KB a tick on top of that.
    private static final long MAX_BYTES_PER_THOUSAND_TICKS = 400_000L;

    private Path packPath;

    @BeforeEach
    void setUp() throws IOException {
        packPath = Files.createTempFile("tempo-aim-alloc-", ".toml");
        Files.writeString(packPath, PACK);
        Tempo.configureForTesting(
            TestConfigs.exact(
                ReplanSettings.defaults().disabled(),
                TrajectoryConstraints.defaults(),
                FollowerGains.defaults(),
                RobotFootprint.circle(0.4)),
            packPath);
    }

    @AfterEach
    void tearDown() throws IOException {
        Tempo.resetForTesting();
        Files.deleteIfExists(packPath);
    }

    private static long allocatedBytes() {
        com.sun.management.ThreadMXBean threads =
            (com.sun.management.ThreadMXBean) ManagementFactory.getThreadMXBean();
        return threads.getThreadAllocatedBytes(Thread.currentThread().getId());
    }

    @Test
    void aThousandTicksOfWaitingFieldEventAimsStayWithinTheSteadyStateBound() {
        List<Aim> aims = List.of(
            Aim.heading(Angles.deg(90)).when(Condition.entered("far")),
            Aim.toward(new Point2d(19.0, 19.0)).when(Condition.passed("corner")));
        try (Replanner replanner = Replanner.build(
                Tempo.pack(), Tempo.config(), Alliance.NEUTRAL,
                HeadingSpec.hold(0.0), START, new Point2d(16.0, 10.0), 0.0,
                Tempo.pack().defaultAvoidMask(), List.of(), List.of(),
                List.of(), null, Control.standard(), CurveStyle.SMOOTH,
                List.of(), aims, null)) {
            assertTrue(replanner.hasReactiveRotation());
            for (int i = 0; i < 3_000; i++) {
                replanner.tick(START, 0.0);
            }

            long before = allocatedBytes();
            for (int i = 0; i < 1_000; i++) {
                replanner.tick(START, 0.0);
            }
            long allocated = allocatedBytes() - before;

            System.out.println("[AimEvaluatorAllocationTest] 1000 waiting-aim ticks allocated "
                + allocated + " bytes");
            assertTrue(allocated <= MAX_BYTES_PER_THOUSAND_TICKS,
                "a thousand waiting-aim ticks allocated " + allocated + " bytes");
        }
    }
}
