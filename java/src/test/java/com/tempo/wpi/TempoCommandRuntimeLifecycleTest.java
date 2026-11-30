package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

import com.tempo.internal.CoreSpeeds;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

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
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * every run of a {@link RouteCommand} releases the core runtime it drove.
 *
 * <p>a scheduled run builds one native {@code AutoRuntime} (its replanner cache, its
 * trajectories, a strong count on the game pack), and {@code NativeAutoRuntime.close()} is
 * the only path that frees it. {@code end()} is the one place that knows the run is over,
 * so it closes the runtime after cancelling it; {@code TempoAuto.close()} snapshots what a
 * post-match report reads first, so {@link RouteCommand#auto()} still answers.
 *
 * <p>this module has no HAL, so the command is driven through the clock overload of
 * {@code initialize()} (which builds the core runtime for the start-pose read) and the
 * runtime's own {@code tick}; {@code execute()} needs NT and stays with the WPILib-sim gate.
 * whether the handle is held is read off {@code TempoAuto}'s private runtime field, the
 * one reference through which {@code tempo_auto_free} is ever reached.
 */
class TempoCommandRuntimeLifecycleTest {

    private static final String PACK = """
        [meta]
        name = "RuntimeLifecycle"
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

    private static final Pose2d START = wpiPose(2.0, 10.0, 0.0);

    private Path packPath;

    @BeforeEach
    void setUp() throws IOException {
        packPath = Files.createTempFile("tempo-runtime-lifecycle-", ".toml");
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

    /** a command whose start-pose publish is a no-op, since NT has no native here. */
    private static final class HeadlessCommand extends RouteCommand {
        HeadlessCommand(java.util.function.Supplier<TempoAuto> autoFactory) {
            super(new Subsystem() {}, Pose2d::new, ignored -> {},
                ignored -> {}, autoFactory, ResetPolicy.FORCE_RESET);
        }
    }

    private static boolean holdsCoreHandle(TempoAuto auto) throws Exception {
        Field field = TempoAuto.class.getDeclaredField("nativeRt");
        field.setAccessible(true);
        return field.get(auto) != null;
    }

    @Test
    void closingBeforeFirstUsePreventsNativeRuntimeCreation() throws Exception {
        Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL).to(8.0, 10.0);
        TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route);
        try {
            assertTrue(!holdsCoreHandle(auto));
            auto.close();
            assertEquals(new ChassisSpeeds(), auto.tick(START, 0.0));
            assertTrue(!holdsCoreHandle(auto));
            auto.close();
            assertEquals(new ChassisSpeeds(), auto.tick(START, 0.02));
        } finally {
            auto.close();
        }
    }

    @Test
    void threeRunsReleaseThreeRuntimes() throws Exception {
        Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL).to(8.0, 10.0);
        List<TempoAuto> built = new ArrayList<>();
        HeadlessCommand command = new HeadlessCommand(() -> {
            TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route);
            built.add(auto);
            return auto;
        });

        for (int run = 0; run < 3; run++) {
            command.initialize(0.0);
            TempoAuto auto = command.auto();
            assertSame(built.get(run), auto, "each run drives a fresh runtime");
            assertTrue(holdsCoreHandle(auto), "initialize builds the run's core runtime");
            // Drive it: the leak is the runtime of a run that actually ran.
            double t = 0.0;
            for (int i = 0; i < 10; i++, t += 0.02) {
                auto.tick(START, t);
            }
            assertEquals(TempoAuto.Phase.DRIVING, auto.phase());

            command.end(false);

            assertTrue(!holdsCoreHandle(auto), "the core handle is released when the run ends");
            assertSame(auto, command.auto(), "the finished runtime stays readable");
            assertEquals(TempoAuto.Phase.CANCELLED, auto.phase(),
                "the snapshot answers for the run after its handle is gone");
            assertTrue(auto.isComplete(t));
        }
        assertEquals(3, built.size());
        for (TempoAuto auto : built) {
            assertTrue(!holdsCoreHandle(auto), "no run's runtime outlives its end()");
        }
    }

    /** a released runtime stays released: the reads that build one lazily answer from the snapshot. */
    @Test
    void aReleasedRuntimeDoesNotRebuildItsHandleOnLaterReads() throws Exception {
        Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL).to(8.0, 10.0);
        HeadlessCommand command = new HeadlessCommand(
            () -> com.tempo.internal.ComposerAccess.newRuntime(route));

        command.initialize(0.0);
        TempoAuto auto = command.auto();
        CorePose startWhileLive = auto.coordination().runtimeStartPose();
        auto.tick(START, 0.0);
        command.end(false);

        assertNotNull(startWhileLive);
        assertEquals(startWhileLive, auto.coordination().runtimeStartPose());
        assertEquals(new ChassisSpeeds(), auto.tick(START, 0.02));
        assertTrue(!holdsCoreHandle(auto), "a post-run read must not build a second core runtime");
        assertNull(auto.expectedPose(0.02));
    }
}
