package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;


import edu.wpi.first.math.geometry.Pose2d;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TempoAuto;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.io.IOException;
import java.lang.reflect.Field;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.OptionalDouble;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * the read-back surface of a running route.
 *
 * <p>{@code RouteCommand.auto()} exposes the {@link TempoAuto} runtime for inspection:
 * {@code phase()}, {@code progress()}, {@code expectedPose()}, {@code wedged()}, and
 * {@code plannedPath()}. Timing accessors retain microseconds; whole-millisecond
 * truncation would collapse 0.2 ms and 0.9 ms plans to zero and obscure 45 µs spans.
 *
 * <p>these HAL-free tests check accessor visibility from {@code Composer.command()},
 * pre-initialization results, and timing units. The WPILib simulation gate covers
 * initialized commands and complete runs.
 */
class TempoCommandObservabilityTest {

    private static final String PACK = """
        [meta]
        name = "Observability"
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
    void setUp() throws IOException {
        packPath = Files.createTempFile("tempo-observability-", ".toml");
        Files.writeString(packPath, PACK);
        Tempo.configureForTesting(
            TestConfigs.exact(
                ReplanSettings.defaults(),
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

    private static RouteCommand command() {
        return new RouteCommand(
            new Subsystem() {},
            Pose2d::new,
            ignored -> {},
            ignored -> {},
            () -> {
                throw new AssertionError("this test must not construct a runtime itself");
            });
    }

    @Test
    void beforeItRunsTheCommandSaysSoRatherThanHandingBackJunk() {
        RouteCommand command = command();

        assertNull(command.auto(), "there is no runtime before initialize()");
        assertEquals(OptionalDouble.empty(), command.firstTickMicros());
        assertEquals(OptionalDouble.empty(), command.initMicros());
    }

    /**
     * the accessor is the supported way in: the field stays private, and what comes back is
     * the very runtime the command drives, with the documented observability API on it.
     */
    @Test
    void theAccessorHandsBackTheRuntimeTheCommandIsDriving() throws Exception {
        RouteCommand command = command();
        Composer route = Composer.startAt(wpiPose(2.0, 10.0, 0.0))
            .originAlliance(Alliance.NEUTRAL)
            .to(8.0, 10.0);

        try (TempoAuto runtime = com.tempo.internal.ComposerAccess.newRuntime(route)) {
            Field field = RouteCommand.class.getDeclaredField("auto");
            assertTrue(java.lang.reflect.Modifier.isPrivate(field.getModifiers()),
                "the field stays private; auto() is the supported way in");
            field.setAccessible(true);
            field.set(command, runtime);

            assertSame(runtime, command.auto());
            // the documented page's methods are reachable through the accessor.
            assertNotNull(command.auto().phase());
            assertNotNull(command.auto().progress(0.0));
            assertNotNull(command.auto().plannedPath());
        }
    }

    @Test
    void theTimingAccessorsReportMicrosecondsNotWholeMilliseconds() throws Exception {
        RouteCommand command = command();
        // stand in for a run: 812 µs and 340 µs both round to 0 in whole milliseconds,
        // so the accessors have to carry the microsecond values themselves.
        set(command, "firstTickUs", 812.0);
        set(command, "initUs", 340.0);

        assertEquals(812.0, command.firstTickMicros().orElseThrow());
        assertEquals(340.0, command.initMicros().orElseThrow());
    }

    private static void set(Object target, String name, Object value) throws Exception {
        Field field = target.getClass().getDeclaredField(name);
        field.setAccessible(true);
        field.set(target, value);
    }
    @Test
    void completionReadsTheClockAfterTheTickOutput() {
        double[] now = {0.0};
        var reads = new java.util.ArrayList<Double>();
        var route = Composer.startAt(wpiPose(2, 10, 0)).originAlliance(Alliance.NEUTRAL).to(8, 10);
        var command = new RouteCommand(new Subsystem() {}, () -> wpiPose(2, 10, 0),
            ignored -> {}, ignored -> now[0] = 0.03,
            () -> com.tempo.internal.ComposerAccess.newRuntime(route), RouteCommand.ResetPolicy.FORCE_RESET,
            () -> { reads.add(now[0]); return now[0]; }, com.tempo.internal.SchedulerPort.NONE);
        try {
            command.initialize(0.0);
            now[0] = 0.02;
            reads.clear();
            command.execute();
            assertEquals(java.util.List.of(0.02, 0.03), reads);
        } finally {
            command.end(true);
        }
    }

}
