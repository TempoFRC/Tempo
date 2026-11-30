package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * the core sequencer runs every route: there is no flag to engage it and no host
 * path behind it. A route the serializer cannot express raises rather than
 * running.
 */
class CoreSequencerEngagementTest {

    @BeforeEach
    void setUp() {
        Tempo.resetForTesting();
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(), TrajectoryConstraints.defaults(),
            FollowerGains.defaults(), RobotFootprint.circle(0.46)),
            Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"));
    }

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    @Test
    void everyRouteRunsOnTheCoreSequencer() throws Exception {
        Composer route = Composer.startAt(wpiPose(1.5, 6.5, 0))
            .originAlliance(Alliance.BLUE).to(2.5, 4.0);
        TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route);
        auto.tick(new CorePose(1.5, 6.5, 0), 0.0);
        java.lang.reflect.Field f = TempoAuto.class.getDeclaredField("nativeRt");
        f.setAccessible(true);
        assertNotNull(f.get(auto), "the core runtime must be built on the first tick");
        auto.close();
    }

    @Test
    void anUnknownCrossingIdIsRejectedWhileAuthoring() {
        Composer keep = Composer.startAt(wpiPose(1.5, 6.5, 0))
            .originAlliance(Alliance.BLUE);
        assertThrows(TempoException.class,
            () -> keep.to(2.5, 4.0).cross(Terrain.named("no-such-terrain")),
            "an unknown crossing id must be rejected while authoring");
    }

    /**
     * the serializer's crossing check is the backstop for a {@code SegmentSpec} built
     * without a Composer, which never passed the authoring-time check. An id nothing
     * can resolve names a route that cannot run, so the backstop raises a
     * {@code TempoException} naming the id.
     */
    @Test
    void aHandBuiltSpecWithAnUnknownCrossingIdThrowsRatherThanRunningQuietly() {
        Composer plain = Composer.startAt(wpiPose(1.5, 6.5, 0))
            .originAlliance(Alliance.BLUE);
        plain.to(2.5, 4.0);
        Composer.SegmentSpec good = plain.build().segmentsView().get(0);
        Composer.SegmentSpec unknownCrossing = new Composer.SegmentSpec(
            good.target(), good.constraints(), good.rotation(), good.timeoutS(),
            good.runBefore(), good.runDuring(), good.runAfter(), good.timedTriggers(),
            good.failCaseTimeoutS(), good.failCaseFallback(),
            good.translationToleranceM(), good.rotationToleranceRad(),
            good.junctionFromPrevious(), good.keepIn(), good.followMode(),
            good.followerGains(), good.until(), good.curveStyle(), good.aims(),
            good.extension(), good.replanSettings(),
            java.util.List.of(new Composer.Crossing("no-such-terrain", 0.0)), good.arriveWith(),
            good.arriveWithFraction(), good.bias());
        TempoAuto auto = new TempoAuto(
            new CorePose(1.5, 6.5, 0), Alliance.BLUE, null, false,
            java.util.List.of(unknownCrossing), 0L, java.util.List.of());
        TempoException thrown = assertThrows(TempoException.class,
            () -> auto.tick(new CorePose(1.5, 6.5, 0), 0.0));
        org.junit.jupiter.api.Assertions.assertTrue(
            thrown.getMessage().contains("no-such-terrain"),
            "the refusal must name the id: " + thrown.getMessage());
        auto.close();
    }
}
