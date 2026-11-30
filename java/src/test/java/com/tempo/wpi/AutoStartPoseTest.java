package com.tempo.wpi;

import static com.tempo.TestPoses.wpiPose;
import static edu.wpi.first.units.Units.Seconds;
import static org.junit.jupiter.api.Assertions.*;

import com.tempo.Alliance;
import com.tempo.Auto;
import com.tempo.Composer;
import com.tempo.FollowerGains;
import com.tempo.GamePack;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TempoCalibration;
import com.tempo.TempoAuto;
import com.tempo.PoseSupplier;
import com.tempo.internal.LiveAlliance;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TestConfigs;
import edu.wpi.first.math.geometry.Pose2d;
import java.util.Optional;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class AutoStartPoseTest {
    private static final String PACK = """
        [meta]
        name = "AutoStartPose"
        year = 2026
        version = 1
        [field]
        lengthM = 20.0
        widthM = 20.0
        origin = "alwaysBlue"
        symmetry = "rotational"
        fieldCenterM = [10.0, 10.0]
        """;
    private SetlistHarness harness;
    private boolean red;

    @BeforeEach void setUp() {
        harness = new SetlistHarness();
        configure(PACK);
    }

    private void configure(String toml) {
        Tempo.configure(harness::pose, pose -> {
            harness.resets.add(pose);
            harness.place(pose);
        }, () -> null, harness::command,
            TestConfigs.exact(ReplanSettings.defaults(), TrajectoryConstraints.defaults(),
                FollowerGains.defaults(), RobotFootprint.circle(0.2))
                .withGamePack(GamePack.fromToml(toml)), () -> red);
    }

    @AfterEach void tearDown() {
        Tempo.stop();
        harness.close();
        Tempo.resetForTesting();
    }

    private static Composer route() {
        return Composer.startAt(wpiPose(1, 2, 0.25)).resetOdometry(true).to(wpiPose(3, 2, 0.75));
    }

    private static void pose(Optional<Pose2d> actual, double x, double y, double heading) {
        assertTrue(actual.isPresent());
        assertEquals(x, actual.get().getX(), 1e-12);
        assertEquals(y, actual.get().getY(), 1e-12);
        assertEquals(heading, actual.get().getRotation().getRadians(), 1e-12);
    }

    private void startsRed(Auto auto) {
        auto.start();
        for (int i = 0; i < 10 && harness.resets.isEmpty(); ++i) {
            Tempo.update();
            harness.advance();
        }
        assertEquals(1, harness.resets.size());
        pose(Optional.of(harness.resets.get(0)), 19, 18, 0.25 - Math.PI);
    }

    @Test void composerReadsFreshAllianceWithoutFreezingOrLatching() {
        Composer route = route();
        Auto auto = route;
        pose(auto.getStartPose(), 1, 2, 0.25);
        assertFalse(route.isFrozen());
        red = true;
        pose(auto.getStartPose(), 19, 18, 0.25 - Math.PI);
        assertFalse(route.isFrozen());
        route.to(4, 2);
        startsRed(auto);
    }

    @Test void setlistSkipsWaitAndCommandAndDoesNotLatch() {
        Composer route = route();
        Setlist list = new Setlist().wait(Seconds.of(0)).then(() -> {}).drive(route);
        pose(list.getStartPose(), 1, 2, 0.25);
        assertFalse(list.isFrozenForTesting());
        assertFalse(route.isFrozen());
        red = true;
        pose(list.getStartPose(), 19, 18, 0.25 - Math.PI);
        list.wait(Seconds.of(0));
        startsRed(list);
    }

    @Test void nestedAndEmptyAndLiveStarts() {
        pose(new Setlist().then(new Setlist().wait(Seconds.of(0.1)).drive(route()))
            .getStartPose(), 1, 2, 0.25);
        assertTrue(Composer.named("Live").to(3, 2).getStartPose().isEmpty());
        assertTrue(new Setlist().drive(Tempo.to(3, 2)).drive(route()).getStartPose().isEmpty());
        assertTrue(new Setlist().wait(Seconds.of(0.1)).getStartPose().isEmpty());
        assertTrue(new Setlist().getStartPose().isEmpty());
        assertTrue(TempoCalibration.topSpeed().getStartPose().isEmpty());
    }

    @Test void branchesRequireEveryPathAndIdenticalFirstStarts() {
        java.util.function.BooleanSupplier check = () -> { fail("predicate was evaluated"); return false; };
        assertTrue(new Setlist().when(check, route())
            .otherwise(Composer.startAt(wpiPose(2, 2, 0.25)).to(3, 2)).getStartPose().isEmpty());
        pose(new Setlist().when(check, route()).otherwise(route()).getStartPose(), 1, 2, 0.25);
        assertTrue(new Setlist().when(check, route()).getStartPose().isEmpty());
        pose(new Setlist().when(check, route()).drive(route()).getStartPose(), 1, 2, 0.25);
        assertTrue(new Setlist().when(check, route()).otherwise(Tempo.to(3, 2))
            .getStartPose().isEmpty());
    }

    @Test void groupsUseTheExistingFirstRouteRules() {
        pose(new Setlist().parallel(route(), new Setlist().wait(Seconds.of(0.1)))
            .getStartPose(), 1, 2, 0.25);
        assertTrue(new Setlist().race(route(), new Setlist().wait(Seconds.of(0.1)))
            .getStartPose().isEmpty());
        pose(new Setlist().deadline(route(), new Setlist().wait(Seconds.of(0.1)))
            .getStartPose(), 1, 2, 0.25);
        assertTrue(new Setlist().deadline(new Setlist().wait(Seconds.of(0.1)), route())
            .getStartPose().isEmpty());
    }

    @Test void branchStartsAreComparedInTheRuntimeFrame() {
        Composer redRoute = Composer.startAt(wpiPose(19, 18, 0.25 - Math.PI))
            .originAlliance(Alliance.RED).to(wpiPose(17, 18, 0.75 - Math.PI));
        Setlist list = new Setlist().when(() -> true, route()).otherwise(redRoute);
        pose(list.getStartPose(), 1, 2, 0.25);
        red = true;
        pose(list.getStartPose(), 19, 18, 0.25 - Math.PI);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.NEUTRAL);
        pose(list.getStartPose(), 1, 2, 0.25);
        pose(list.getEndPose(), 3, 2, 0.75);
        pose(new Setlist().drive(route()).drive(redRoute).getEndPose(), 3, 2, 0.75);
    }

    @Test void originAndPackSymmetryMatchTheRuntimeFrame() {
        red = true;
        pose(route().originAlliance(Alliance.RED).getStartPose(), 1, 2, 0.25);
        pose(route().originAlliance(Alliance.NEUTRAL).getStartPose(), 1, 2, 0.25);
        configure(PACK.replace("rotational", "mirror"));
        pose(route().getStartPose(), 19, 2, Math.PI - 0.25);
    }

    @Test void everyKindRequiresConfigurationEvenWithoutAStart() {
        Auto[] autos = {route(), Tempo.to(3, 2), new Setlist(),
            new Setlist().drive(route()), new Setlist().wait(Seconds.of(0.1)),
            new Setlist().then(new Setlist().wait(Seconds.of(0.1)))};
        Auto calibration = TempoCalibration.topSpeed();
        Tempo.resetForTesting();
        for (Auto auto : autos) {
            var error = assertThrows(IllegalStateException.class, auto::getStartPose);
            assertEquals("[Tempo] no config is applied yet; call Tempo.configure(...) first",
                error.getMessage());
            assertThrows(IllegalStateException.class, auto::getEndPose);
        }
        assertTrue(calibration.getStartPose().isEmpty());
        assertTrue(calibration.getEndPose().isEmpty());
    }

    @Test void fixedEndsAreFreshAndCachedInBothFrames() {
        for (Auto auto : new Auto[] {route(), new Setlist().drive(route())}) {
            Optional<Pose2d> blueStart = auto.getStartPose();
            Optional<Pose2d> blueEnd = auto.getEndPose();
            assertSame(blueStart, auto.getStartPose());
            assertSame(blueEnd, auto.getEndPose());
            pose(blueEnd, 3, 2, 0.75);
            red = true;
            pose(auto.getEndPose(), 17, 18, 0.75 - Math.PI);
            assertNotSame(blueStart, auto.getStartPose());
            assertNotSame(blueEnd, auto.getEndPose());
            assertSame(auto.getEndPose(), auto.getEndPose());
            red = false;
            pose(auto.getStartPose(), 1, 2, 0.25);
            pose(auto.getEndPose(), 3, 2, 0.75);
        }
    }

    @Test void endsRequireFixedTargetsAndHeadings() {
        Composer supplied = Composer.startAt(wpiPose(1, 2, 0.25)).to((PoseSupplier) () -> {
            fail("target supplier was evaluated");
            return wpiPose(3, 2, 0.75);
        });
        assertTrue(supplied.getEndPose().isEmpty());
        assertTrue(route().aimTarget((com.tempo.HeadingSupplier) () -> {
            fail("aim supplier was evaluated");
            return null;
        }).getEndPose().isEmpty());
        assertTrue(Composer.startAt(wpiPose(1, 2, 0.25)).to(3, 2).getEndPose().isEmpty());
        pose(Composer.startAt(wpiPose(1, 2, 0.25)).resetOdometry(true).to(3, 2)
            .getEndPose(), 3, 2, 0.25);
        pose(route().to(4, 2).getEndPose(), 4, 2, 0.75);
        pose(Tempo.to(3, 2).rotationTarget(0.5, 0.75).getEndPose(), 3, 2, 0.75);
        pose(route().rotationLock(0).to(4, 2).getEndPose(), 4, 2, 0.25);
        assertTrue(Tempo.to(3, 2).getEndPose().isEmpty());
        assertTrue(route().arriveWith(com.tempo.internal.commands.Lifecycles.runOnce(() -> {})).getEndPose().isEmpty());
        pose(Tempo.to(wpiPose(3, 2, 0.75)).getEndPose(), 3, 2, 0.75);
    }

    @Test void runtimeHeadingsCarryUntilAStaticTargetOverridesThem() {
        Composer path = Composer.startAt(wpiPose(1, 2, 0.25)).resetOdometry(true)
            .to(2, 2).facingTravel().to(3, 2);
        assertTrue(path.getEndPose().isEmpty());
        path.to(wpiPose(3, 2, 0.75));
        pose(path.getEndPose(), 3, 2, 0.75);
    }

    @Test void mecanumFreeEndsDependOnPlanning() {
        Composer path = Composer.startAt(wpiPose(1, 2, 0.25)).resetOdometry(true).to(3, 2);
        pose(path.getEndPose(), 3, 2, 0.25);
        Tempo.configure(new com.tempo.config.TempoConfig()
            .withMecanum(new com.tempo.config.MecanumConfigs())
            .withFootprint(RobotFootprint.circle(0.2))
            .withLimits(com.tempo.config.LimitsConfigs.of(TrajectoryConstraints.defaults()))
            .withGamePack(GamePack.fromToml(PACK)));
        assertTrue(path.getEndPose().isEmpty());
    }

    @Test void freeEndsRespectWhetherTheirRouteCanReset() {
        Composer path = Composer.startAt(wpiPose(1, 2, 0.25)).resetOdometry(true).to(3, 2);
        pose(new Setlist().drive(path).getEndPose(), 3, 2, 0.25);
        assertTrue(new Setlist().drive(route()).drive(path).getEndPose().isEmpty());
        pose(new Setlist().when(() -> true, path).otherwise(
            Composer.startAt(wpiPose(1, 2, 0.25)).resetOdometry(true).to(3, 2))
            .getEndPose(), 3, 2, 0.25);
    }

    @Test void setlistEndsIgnoreTrailingStepsAndRecurse() {
        pose(new Setlist().drive(route()).wait(Seconds.of(0.1)).then(() -> {})
            .getEndPose(), 3, 2, 0.75);
        pose(new Setlist().then(new Setlist().drive(route())).getEndPose(), 3, 2, 0.75);
        assertTrue(new Setlist().wait(Seconds.of(0.1)).getEndPose().isEmpty());
        assertTrue(new Setlist().getEndPose().isEmpty());
        pose(new Setlist().drive(Tempo.to(wpiPose(3, 2, 0.75))).getEndPose(), 3, 2, 0.75);
    }

    @Test void branchEndsAndInterruptedGroupsMustAgree() {
        java.util.function.BooleanSupplier check = () -> { fail("predicate was evaluated"); return false; };
        assertTrue(new Setlist().when(check, route()).otherwise(route().to(wpiPose(4, 2, 0.75)))
            .getEndPose().isEmpty());
        pose(new Setlist().when(check, route()).otherwise(route()).getEndPose(), 3, 2, 0.75);
        assertTrue(new Setlist().when(check, route()).getEndPose().isEmpty());
        pose(new Setlist().drive(route()).when(check, route()).getEndPose(), 3, 2, 0.75);
        assertTrue(new Setlist().race(route(), new Setlist().wait(Seconds.of(0.1)))
            .getEndPose().isEmpty());
        assertTrue(new Setlist().deadline(new Setlist().wait(Seconds.of(0.1)), route())
            .getEndPose().isEmpty());
        pose(new Setlist().deadline(route(), new Setlist().wait(Seconds.of(0.1)))
            .getEndPose(), 3, 2, 0.75);
        pose(new Setlist().race(route(), new Setlist().wait(Seconds.of(0.1))).drive(route())
            .getEndPose(), 3, 2, 0.75);
    }

    @Test void nestedEditsAndPackChangesInvalidateAnswers() {
        Composer path = route();
        Setlist inner = new Setlist().drive(path);
        Setlist outer = new Setlist().then(inner);
        Optional<Pose2d> before = outer.getEndPose();
        path.to(wpiPose(4, 2, 0.75));
        pose(outer.getEndPose(), 4, 2, 0.75);
        assertNotSame(before, outer.getEndPose());
        inner.drive(Tempo.to(wpiPose(3, 2, 0.75)));
        pose(outer.getEndPose(), 3, 2, 0.75);
        path.originAlliance(Alliance.RED);
        pose(outer.getStartPose(), 19, 18, 0.25 - Math.PI);
        red = true;
        pose(outer.getEndPose(), 17, 18, 0.75 - Math.PI);
        configure(PACK.replace("rotational", "mirror"));
        pose(outer.getEndPose(), 17, 2, Math.PI - 0.75);
    }

    @Test void missingAllianceUsesBlueUntilRedIsReported() {
        LiveAlliance.sourceForTesting(null);
        LiveAlliance.install(null);
        assertEquals(Alliance.BLUE, Alliance.fromDriverStation());
        Auto auto = new Setlist().drive(route());
        pose(auto.getStartPose(), 1, 2, 0.25);
        pose(auto.getEndPose(), 3, 2, 0.75);
        LiveAlliance.install(() -> true);
        pose(auto.getStartPose(), 19, 18, 0.25 - Math.PI);
        pose(auto.getEndPose(), 17, 18, 0.75 - Math.PI);
    }

    @Test void gettersPreserveTheRuntimeAndPlanAdoptedAfterWarmup() {
        for (boolean standalone : new boolean[] {true, false}) {
            Composer path = route();
            Setlist list = standalone ? (Setlist) com.tempo.internal.ComposerAccess.directAuto(path)
                : new Setlist().drive(path);
            Auto auto = standalone ? path : list;
            auto.warmup();
            var root = list.startRootForTesting();
            RouteCommand command = Setlist.rootRoutesForTesting(root).get(0);
            command.settleWarmupForTesting();
            TempoAuto warmed = command.warmedAutoForTesting();
            assertNotNull(warmed);
            var plan = warmed.plannedPath();
            assertTrue(plan.length > 1);
            Optional<Pose2d> start = auto.getStartPose();
            Optional<Pose2d> end = auto.getEndPose();
            pose(start, 1, 2, 0.25);
            pose(end, 3, 2, 0.75);
            for (int i = 0; i < 5; ++i) {
                assertSame(start, auto.getStartPose());
                assertSame(end, auto.getEndPose());
                auto.warmup();
                command.settleWarmupForTesting();
                assertSame(start, auto.getStartPose());
                assertSame(end, auto.getEndPose());
                assertSame(root, list.startRootForTesting());
                assertSame(command, Setlist.rootRoutesForTesting(root).get(0));
                assertSame(warmed, command.warmedAutoForTesting());
                assertArrayEquals(plan, warmed.plannedPath());
            }
            auto.start();
            Tempo.update();
            assertSame(warmed, command.auto());
            Tempo.stop();
        }
    }

    @Test void fixedAndTranslationOnlyEndpointsMatchCorePlansInBothFrames() {
        Composer fixed = route();
        assertPlannedEndpoints(fixed);
        red = true;
        assertPlannedEndpoints(fixed);
        red = false;
        Composer translation = Composer.startAt(wpiPose(1, 2, 0.25))
            .resetOdometry(true).to(3, 2);
        assertPlannedEndpoints(translation);
        red = true;
        assertPlannedEndpoints(translation);
    }

    private void assertPlannedEndpoints(Composer path) {
        Pose2d end = path.getEndPose().orElseThrow();
        Setlist list = (Setlist) com.tempo.internal.ComposerAccess.directAuto(path);
        path.warmup();
        RouteCommand command = Setlist.rootRoutesForTesting(list.startRootForTesting()).get(0);
        command.settleWarmupForTesting();
        TempoAuto warmed = command.warmedAutoForTesting();
        assertNotNull(warmed);
        var start = warmed.coordination().runtimeStartPose();
        pose(path.getStartPose(), start.xM(), start.yM(), start.headingRad());
        Pose2d[] planned = warmed.plannedPath();
        assertTrue(planned.length > 1);
        Pose2d last = planned[planned.length - 1];
        assertEquals(end.getX(), last.getX(), 1e-9);
        assertEquals(end.getY(), last.getY(), 1e-9);
        path.start();
        for (int i = 0; i < 10 && warmed.phase() != TempoAuto.Phase.DRIVING; ++i) {
            Tempo.update();
            harness.advance();
        }
        assertSame(warmed, command.auto());
        assertEquals(TempoAuto.Phase.DRIVING, warmed.phase());
        // plannedPath headings are path tangents; expectedPose reads the core's rotation profile.
        // a time past the plan's duration samples its final reference without ticking the run.
        Pose2d finalReference = warmed.expectedPose(harness.t + 60.0);
        assertNotNull(finalReference);
        assertEquals(end.getX(), finalReference.getX(), 1e-9);
        assertEquals(end.getY(), finalReference.getY(), 1e-9);
        assertEquals(end.getRotation().getRadians(), finalReference.getRotation().getRadians(), 1e-9);
        Tempo.stop();
    }

    private static volatile Object observedPose;

    private static long allocated(com.sun.management.ThreadMXBean threads, Auto auto, int loops) {
        long id = Thread.currentThread().getId();
        long before = threads.getThreadAllocatedBytes(id);
        for (int i = 0; i < loops; ++i) {
            observedPose = auto.getStartPose();
            observedPose = auto.getEndPose();
        }
        return threads.getThreadAllocatedBytes(id) - before;
    }

    @Test void cachedGettersAllocateNothing() {
        var bean = java.lang.management.ManagementFactory.getThreadMXBean();
        org.junit.jupiter.api.Assumptions.assumeTrue(bean instanceof com.sun.management.ThreadMXBean);
        var threads = (com.sun.management.ThreadMXBean) bean;
        org.junit.jupiter.api.Assumptions.assumeTrue(threads.isThreadAllocatedMemorySupported());
        threads.setThreadAllocatedMemoryEnabled(true);
        for (Auto auto : new Auto[] {route(), new Setlist().drive(route())}) {
            allocated(threads, auto, 100_000);
            long shorter = Long.MAX_VALUE;
            long longer = Long.MAX_VALUE;
            for (int i = 0; i < 3; ++i) {
                shorter = Math.min(shorter, allocated(threads, auto, 10_000));
                longer = Math.min(longer, allocated(threads, auto, 20_000));
            }
            assertEquals(shorter, longer, "allocation grew with the number of getter calls");
        }
    }

}
