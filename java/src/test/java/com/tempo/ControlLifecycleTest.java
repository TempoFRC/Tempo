package com.tempo;

import com.tempo.config.TestConfigs;
import com.tempo.internal.CoreSpeeds;

import edu.wpi.first.math.kinematics.ChassisSpeeds;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.*;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.ComposerAccess;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

class ControlLifecycleTest {
    @TempDir Path directory;
    private static final CorePose START = new CorePose(2, 5, 0);
    private final List<RecordingFollower> created = new ArrayList<>();

    private static class RecordingFollower implements PathFollower {
        int initialized;
        int resets;
        final List<Boolean> ended = new ArrayList<>();
        final List<ControlContext> ticks = new ArrayList<>();
        public void initialize(ControlContext ctx) { initialized++; }
        public void reset(ControlContext ctx) { resets++; }
        public void end(boolean interrupted) { ended.add(interrupted); }
        public ChassisSpeeds compute(ControlContext ctx) { ticks.add(ctx); return ctx.suggested(); }
    }

    @BeforeEach
    void configure() throws Exception {
        Path pack = directory.resolve("open.toml");
        Files.writeString(pack, """
            [meta]
            name = "Controller lifecycle"
            year = 2026
            version = 1
            [field]
            lengthM = 20.0
            widthM = 20.0
            origin = "alwaysBlue"
            symmetry = "rotational"
            fieldCenterM = [10.0, 10.0]
            """);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(), RobotFootprint.circle(0.2)), pack);
    }

    @AfterEach
    void cleanup() { Tempo.resetForTesting(); }

    private Control control() {
        return Control.custom(() -> {
            RecordingFollower follower = new RecordingFollower();
            created.add(follower);
            return follower;
        }).thenFilter(command -> command).thenFilter(command -> command);
    }

    private TempoAuto auto(Control control) {
        return ComposerAccess.newRuntime(Composer.startAt(START)
            .originAlliance(Alliance.NEUTRAL).control(control).to(6, 5).to(8, 5));
    }

    @Test
    void factoriesAreLazyAndIsolatedAcrossLegsAndRuns() {
        Control control = control();
        try (TempoAuto first = auto(control); TempoAuto second = auto(control)) {
            first.warm();
            second.warm();
            assertTrue(created.isEmpty());
            first.tick(START, 10);
            first.tick(START, 10.02);
            second.tick(START, 20);
            assertEquals(2, created.size());
            assertEquals(1, created.get(0).initialized);
            assertEquals(0, created.get(0).ticks.get(0).dtS());
            assertEquals(0.02, created.get(0).ticks.get(1).dtS(), 1e-9);
            first.notifySegmentArrivedByTolerance(10.02);
            assertEquals(List.of(false), created.get(0).ended);
            first.tick(new CorePose(6, 5, 0), 10.04);
            assertEquals(3, created.size());
            first.cancel();
            first.cancel();
            assertEquals(List.of(true), created.get(2).ended);
            assertTrue(created.get(1).ended.isEmpty());
        }
        assertEquals(List.of(true), created.get(1).ended);
        assertEquals(List.of(false), created.get(0).ended);
    }

    @Test
    void replacedPlansAndClockRebasesResetTheExistingController() {
        try (TempoAuto auto = auto(control())) {
            auto.tick(START, 0);
            auto.tick(new CorePose(2, 7, 0), 0.02);
            assertTrue(auto.replans() > 0);
            RecordingFollower follower = created.get(0);
            assertEquals(1, created.size());
            assertEquals(1, follower.resets);
            assertEquals(0, follower.ticks.get(1).dtS());
            auto.tick(new CorePose(2, 7, 0), 10);
            assertEquals(2, follower.resets);
            assertEquals(0, follower.ticks.get(2).dtS());
        }
    }

    @Test
    void nativeHoldsSuppressCallbacksAndResumptionResetsBeforeCompute() {
        ControlSession session = new ControlSession();
        Control control = control();
        double[] reference = {3, 4, 1.2, 1, 2, 0.4, 0};
        CoreSpeeds suggested = new CoreSpeeds(2, 3, 4);
        assertEquals(CoreSpeeds.ZERO, session.compute(control, 0, START, 0, 0,
            suggested, reference, 0));
        assertTrue(created.isEmpty());
        session.compute(control, 0, START, .02, .02, suggested, reference, 1);
        assertEquals(CoreSpeeds.ZERO, session.compute(control, 0, START, .04, .04,
            suggested, reference, 0));
        assertEquals(1, created.get(0).ticks.size());
        assertEquals(new CoreSpeeds(0, 0, 4), session.compute(control, 0, START, .06, .06,
            suggested, reference, 2));
        assertEquals(1, created.get(0).resets);
        assertEquals(0.4, created.get(0).ticks.get(1).setpointOmegaRadPs());
        session.end(true);
        session.end(true);
        assertEquals(List.of(true), created.get(0).ended);
    }

    @Test
    void aCoreStopWithNoReferenceIsSentAsSuggested() {
        ControlSession session = new ControlSession();
        Control control = control();
        double[] reference = {3, 4, 1.2, 1, 2, 0.4, 0};
        CoreSpeeds suggested = new CoreSpeeds(2, 3, 4);
        session.compute(control, 0, START, 0, 0, suggested, reference, 1);
        assertEquals(suggested, session.compute(control, 0, START, .02, .02,
            suggested, reference, 3));
        assertEquals(1, created.get(0).ticks.size());
        session.compute(control, 0, START, .04, .04, suggested, reference, 1);
        assertEquals(1, created.get(0).resets);
        session.end(true);
    }

    @Test
    void exceptionsAndNonfiniteCommandsCancelAndEndExactlyOnce() {
        for (String failure : List.of("initialize", "compute", "nan", "end")) {
            List<Boolean> ended = new ArrayList<>();
            PathFollower follower = new PathFollower() {
                public void initialize(ControlContext ctx) {
                    if (failure.equals("initialize")) throw new IllegalStateException("initialize failure");
                }
                public ChassisSpeeds compute(ControlContext ctx) {
                    if (failure.equals("compute")) throw new IllegalStateException("compute failure");
                    return new ChassisSpeeds(Double.NaN, 0, 0);
                }
                public void end(boolean interrupted) {
                    ended.add(interrupted);
                    if (failure.equals("end")) throw new IllegalStateException("end failure");
                }
            };
            try (TempoAuto auto = auto(Control.custom(follower))) {
                assertEquals(CoreSpeeds.ZERO, auto.tick(START, 0));
                assertNotNull(auto.tickFault());
                // an end() that throws as the failure ends the controller does not
                // replace the failure as the reason.
                assertTrue(auto.tickFault().startsWith("custom controller failed"), auto.tickFault());
                assertEquals(TempoAuto.Phase.CANCELLED, auto.phase());
                assertEquals(CoreSpeeds.ZERO, auto.tick(START, .02));
            }
            assertEquals(List.of(true), ended);
        }
    }

    @Test
    void reactiveHeadingReachesCustomController() {
        List<ControlContext> contexts = new ArrayList<>();
        try (TempoAuto auto = ComposerAccess.newRuntime(Composer.startAt(START)
                .originAlliance(Alliance.NEUTRAL).to(6, 5)
                .aimTarget(() -> new edu.wpi.first.math.geometry.Rotation2d(1.2))
                .control(Control.custom(ctx -> {
                    contexts.add(ctx);
                    return ctx.suggested();
                })))) {
            // the aim turns the setpoint from the planned heading onto its own within the
            // robot's angular acceleration limit, never past it
            for (int i = 0; i < 100; i++) {
                auto.tick(START, i * 0.02);
            }
            double previous = 0.0;
            for (ControlContext context : contexts) {
                double heading = context.setpointPose().getRotation().getRadians();
                assertTrue(heading >= previous - 1e-12 && heading <= 1.2 + 1e-9, "" + heading);
                previous = heading;
            }
            assertEquals(1.2, previous, 1e-9);
            assertEquals(0, contexts.get(contexts.size() - 1).setpointOmegaRadPs(), 1e-9);
        }
    }

    @Test
    void cancellationDuringInitializationOrComputeCannotReturnStaleOutput() {
        for (boolean inInitialize : List.of(false, true)) {
            TempoAuto[] owner = new TempoAuto[1];
            List<Boolean> ended = new ArrayList<>();
            PathFollower follower = new PathFollower() {
                public void initialize(ControlContext ctx) { if (inInitialize) owner[0].cancel(); }
                public ChassisSpeeds compute(ControlContext ctx) {
                    owner[0].cancel();
                    return new ChassisSpeeds(5, 0, 0);
                }
                public void end(boolean interrupted) { ended.add(interrupted); }
            };
            try (TempoAuto auto = auto(Control.custom(follower))) {
                owner[0] = auto;
                assertEquals(CoreSpeeds.ZERO, auto.tick(START, 0));
                assertEquals(TempoAuto.Phase.CANCELLED, auto.phase());
            }
            assertEquals(List.of(true), ended);
        }
    }

    @ParameterizedTest
    @CsvSource({"false, false", "false, true", "true, false", "true, true"})
    void cancellationDuringFactoryAcquisitionCannotStartController(
            boolean filtered, boolean cleanupThrows) {
        TempoAuto[] owner = new TempoAuto[1];
        RecordingFollower follower = new RecordingFollower() {
            public ChassisSpeeds compute(ControlContext ctx) {
                super.compute(ctx);
                return new ChassisSpeeds(5, 0, 0);
            }
            public void end(boolean interrupted) {
                super.end(interrupted);
                if (cleanupThrows) throw new IllegalStateException("cleanup failed");
            }
        };
        Control control = Control.custom(() -> {
            owner[0].cancel();
            return follower;
        });
        if (filtered) control = control.thenFilter(command -> command);
        try (TempoAuto auto = auto(control)) {
            owner[0] = auto;
            assertEquals(CoreSpeeds.ZERO, auto.tick(START, 0));
            assertEquals(TempoAuto.Phase.CANCELLED, auto.phase());
            assertEquals(0, follower.initialized);
            assertTrue(follower.ticks.isEmpty());
            assertEquals(List.of(true), follower.ended);
            assertEquals(cleanupThrows, auto.tickFault() != null);
            assertEquals(CoreSpeeds.ZERO, auto.tick(START, .02));
        }
        assertEquals(List.of(true), follower.ended);
    }

    @Test
    void sessionCanRestartAfterFactoryCancellation() {
        ControlSession session = new ControlSession();
        Control control = Control.custom(() -> {
            if (created.isEmpty()) session.end(true);
            RecordingFollower follower = new RecordingFollower();
            created.add(follower);
            return follower;
        });
        double[] reference = {3, 4, 1.2, 1, 2, 0.4, 0};
        CoreSpeeds suggested = new CoreSpeeds(2, 3, 4);
        try {
            assertEquals(CoreSpeeds.ZERO, session.compute(control, 0, START, 0, 0,
                suggested, reference, 1));
            assertEquals(-1, session.activeLeg());
            assertEquals(0, created.get(0).initialized);
            assertTrue(created.get(0).ticks.isEmpty());
            assertEquals(List.of(true), created.get(0).ended);
            assertEquals(suggested, session.compute(control, 1, START, .02, .02,
                suggested, reference, 1));
            assertEquals(1, session.activeLeg());
            assertEquals(2, created.size());
            assertEquals(1, created.get(1).initialized);
            assertEquals(1, created.get(1).ticks.size());
            assertEquals(0, created.get(1).ticks.get(0).dtS());
        } finally {
            session.end(false);
        }
        assertEquals(List.of(true), created.get(0).ended);
        assertEquals(List.of(false), created.get(1).ended);
    }

    @Test
    void rejectedFactoriesAndCleanupExceptionsCannotLeaveTheRunDriving() {
        try (TempoAuto auto = auto(Control.custom(() -> (PathFollower) null))) {
            assertEquals(CoreSpeeds.ZERO, auto.tick(START, 0));
            assertNotNull(auto.tickFault());
            assertTrue(auto.isComplete(0));
        }
        RecordingFollower follower = new RecordingFollower() {
            public void end(boolean interrupted) {
                super.end(interrupted);
                throw new IllegalStateException("cleanup failed");
            }
        };
        try (TempoAuto auto = auto(Control.custom(follower))) {
            auto.tick(START, 0);
            auto.notifySegmentArrivedByTolerance(.02);
            assertEquals(CoreSpeeds.ZERO, auto.tick(START, .04));
            assertTrue(auto.isComplete(.04));
            assertNotNull(auto.tickFault());
        }
        assertEquals(List.of(false), follower.ended);
    }

    /**
     * a leg ended outside a tick, by a failure notification or a cancel, ends its custom
     * controller there. An end() that throws cancels the run and latches "custom
     * controller cleanup failed"; nothing reaches the caller. Python's
     * test_control_lifecycle.py and C++'s ControlTest run the same case.
     */
    @ParameterizedTest
    @CsvSource({"failure, true", "cancel, true"})
    void aControllerEndThatThrowsOutsideATickCancelsTheRunQuietly(
            String trigger, boolean interrupted) {
        RecordingFollower follower = new RecordingFollower() {
            public void end(boolean interrupted) {
                super.end(interrupted);
                throw new IllegalStateException("cleanup failed");
            }
        };
        try (TempoAuto auto = ComposerAccess.newRuntime(Composer.startAt(START)
                .originAlliance(Alliance.NEUTRAL).control(Control.custom(follower)).to(6, 5))) {
            auto.tick(START, 0);
            assertEquals(1, follower.initialized);
            switch (trigger) {
                case "failure" -> auto.notifySegmentFailed(.02);
                default -> auto.cancel();
            }
            assertEquals(List.of(interrupted), follower.ended);
            String reason = auto.tickFault();
            assertNotNull(reason);
            assertTrue(reason.startsWith("custom controller cleanup failed"), reason);
            assertTrue(reason.indexOf("cleanup failed", "custom controller cleanup failed".length())
                > 0, reason);
            assertTrue(auto.isComplete(.02));
            assertEquals(CoreSpeeds.ZERO, auto.tick(START, .04));
        }
        assertEquals(List.of(interrupted), follower.ended);
    }

    /**
     * the last leg has arrived, so the run ends done with the reason latched and nothing
     * thrown, wherever its controller's end() ran. C++'s ControlTest and Python's
     * test_control_lifecycle.py run the same case.
     */
    @ParameterizedTest
    @CsvSource({"false", "true"})
    void aControllerEndThatThrowsAfterTheLastLegArrivedKeepsTheRun(boolean onCoreTick) {
        RecordingFollower follower = new RecordingFollower() {
            public void end(boolean interrupted) {
                super.end(interrupted);
                throw new IllegalStateException("cleanup failed");
            }
        };
        CorePose there = new CorePose(6, 5, 0);
        try (TempoAuto auto = ComposerAccess.newRuntime(Composer.startAt(START)
                .originAlliance(Alliance.NEUTRAL).control(Control.custom(follower)).to(6, 5))) {
            auto.tick(START, 0);
            if (onCoreTick) {
                ComposerTestAccess.arriveInCore(auto, .02);
                auto.tick(there, .04);
            } else {
                auto.notifySegmentArrivedByTolerance(.02);
            }
            assertEquals(List.of(false), follower.ended);
            assertNotNull(auto.tickFault());
            assertTrue(auto.tickFault().startsWith("custom controller cleanup failed"),
                auto.tickFault());
            assertFalse(auto.coordination().stoppedShortByFault());
            auto.tick(there, .06);
            assertEquals(TempoAuto.Phase.DONE, auto.phase());
        }
    }

    /**
     * a controller's leg that stops short of its target ends missed and failed, so its
     * end() throwing stops the run. C++'s ControlTest runs the same case.
     */
    @Test
    void aControllerEndThatThrowsOnALastLegThatStoppedShortStopsTheRun() {
        CorePose[] reference = {START};
        RecordingFollower follower = new RecordingFollower() {
            @Override public ChassisSpeeds compute(ControlContext ctx) {
                reference[0] = CorePose.of(ctx.setpointPose());
                return ctx.suggested();
            }
            @Override public void end(boolean interrupted) {
                super.end(interrupted);
                throw new IllegalStateException("cleanup failed");
            }
        };
        try (TempoAuto auto = ComposerAccess.newRuntime(Composer.startAt(START)
                .originAlliance(Alliance.NEUTRAL).control(Control.custom(follower)).to(6, 5))) {
            for (int loop = 0; loop < 3000 && auto.tickFault() == null; loop++) {
                auto.tick(new CorePose(reference[0].xM(), reference[0].yM() + 0.15,
                    reference[0].headingRad()), loop * .02);
            }
            assertNotNull(auto.tickFault());
            assertEquals(1, auto.missedSegments());
            assertTrue(auto.coordination().stoppedShortByFault());
            assertEquals(TempoAuto.Phase.CANCELLED, auto.phase());
        }
    }

    /**
     * closing ends the driving leg's custom controller. An end() that throws there
     * reaches nobody: the run is cancelled, the phase reads CANCELLED and the reason stays
     * readable after the close. A close that ends no controller that throws leaves the
     * phase the run had, finished or not. Python's test_control_lifecycle.py runs the same
     * cases; C++ closes a run only by destroying it, and its ControlTest checks what that
     * leaves observable.
     */
    @ParameterizedTest
    @CsvSource({
        "driving, true, CANCELLED",
        "driving, false, DRIVING",
        "finished, false, DONE",
        "finished, true, DONE"})
    void closeEndsTheDrivingLegsControllerQuietly(
            String state, boolean endThrows, TempoAuto.Phase closed) {
        RecordingFollower follower = new RecordingFollower() {
            public void end(boolean interrupted) {
                super.end(interrupted);
                if (endThrows) throw new IllegalStateException("cleanup failed");
            }
        };
        boolean finished = state.equals("finished");
        TempoAuto auto = ComposerAccess.newRuntime(Composer.startAt(START)
            .originAlliance(Alliance.NEUTRAL).control(Control.custom(follower)).to(6, 5));
        auto.tick(START, 0);
        assertEquals(1, follower.initialized);
        if (finished) {
            auto.notifySegmentArrivedByTolerance(.02);
            auto.tick(new CorePose(6, 5, 0), .04);
            assertEquals(List.of(false), follower.ended);
        } else {
            assertEquals(TempoAuto.Phase.DRIVING, auto.phase());
        }
        assertDoesNotThrow(auto::close);

        String reason = auto.tickFault();
        if (endThrows) {
            assertNotNull(reason);
            assertTrue(reason.startsWith("custom controller cleanup failed"), reason);
        } else {
            assertNull(reason);
        }
        assertEquals(closed, auto.phase());
        assertEquals(closed != TempoAuto.Phase.DRIVING, auto.isComplete(.06));
        assertEquals(List.of(!finished), follower.ended);
    }

    /**
     * the core refusing a tick ends the controller; an end() that throws there leaves the
     * refusal as the run's reason, as Python's
     * test_native_failure_ends_active_controller_before_raising and C++'s
     * NativeFailureEndsActiveControllerImmediately check.
     */
    @ParameterizedTest
    @CsvSource({"false", "true"})
    void nativeFailureEndsTheActiveControllerImmediately(boolean endThrows) {
        RecordingFollower follower = new RecordingFollower() {
            public void end(boolean interrupted) {
                super.end(interrupted);
                if (endThrows) throw new IllegalStateException("cleanup failed");
            }
        };
        try (TempoAuto auto = auto(Control.custom(follower))) {
            auto.tick(START, 0);
            auto.faultNextTickForTest();
            assertEquals(CoreSpeeds.ZERO, auto.tick(START, .02));
            assertNotNull(auto.tickFault());
            assertFalse(auto.tickFault().startsWith("custom controller"), auto.tickFault());
            assertEquals(List.of(true), follower.ended);
            assertTrue(auto.isComplete(.02));
            assertEquals(CoreSpeeds.ZERO, auto.tick(START, .04));
        }
        assertEquals(List.of(true), follower.ended);
    }

    /**
     * an endWhen that throws in a direct tick ends the active controller, interrupted,
     * before the exception reaches the caller, as C++'s and Python's runtimes end theirs.
     * What the end hook recorded is read inside the catch, so an end on a later tick or at
     * close does not satisfy it.
     */
    @Test
    void aThrowingEndWhenEndsTheActiveControllerBeforeItReachesTheCaller() {
        RecordingFollower follower = new RecordingFollower();
        RuntimeException broken = new IllegalStateException("beam break read failed");
        boolean[] throwNext = {false};
        Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL)
            .control(Control.custom(follower)).to(6, 5)
            .endWhen(() -> {
                if (throwNext[0]) {
                    throwNext[0] = false;
                    throw broken;
                }
                return false;
            });
        try (TempoAuto auto = ComposerAccess.newRuntime(route)) {
            auto.tick(START, 0);
            auto.tick(START, .02);
            assertFalse(follower.ticks.isEmpty(), "the controller must be driving before endWhen throws");
            assertTrue(follower.ended.isEmpty());

            throwNext[0] = true;
            List<Boolean> endedAtThrow = null;
            try {
                auto.tick(START, .04);
            } catch (IllegalStateException thrown) {
                assertSame(broken, thrown);
                endedAtThrow = List.copyOf(follower.ended);
            }
            assertEquals(List.of(true), endedAtThrow);
            assertNull(auto.tickFault());
            int computedAtThrow = follower.ticks.size();
            assertEquals(CoreSpeeds.ZERO, auto.tick(START, .06));
            assertEquals(computedAtThrow, follower.ticks.size());
        }
        assertEquals(List.of(true), follower.ended);
    }
}
