package com.tempo.wpi;

import com.tempo.config.LimitsConfigs;
import com.tempo.config.TankConfigs;
import com.tempo.config.TankSideConfigs;
import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

import static edu.wpi.first.units.Units.Seconds;
import static org.junit.jupiter.api.Assertions.*;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.Field;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.Speed;
import com.tempo.Tempo;
import com.tempo.TempoAuto;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.Point2d;
import edu.wpi.first.wpilibj2.command.Command;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Supplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * connecting drives decided on the robot: a route after the auto's first compares the live
 * pose with its start as it begins, whatever ran before it, and drives there first when the
 * robot misses it. Only the auto's first route localizes.
 */
class SetlistRouteTest {
    private static final String PACK = """
        [meta]
        name = "SetlistRoute"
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

    @TempDir Path tempDirectory;
    private SetlistHarness harness;

    @BeforeEach
    void setUp() throws IOException {
        configurePack(PACK);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        harness = new SetlistHarness();
        // these tests make several Setlists under one name; none is meant as a chooser entry.
        com.tempo.TempoAutos.autoRegister(false);
    }

    private void configurePack(String source) throws IOException {
        Path pack = tempDirectory.resolve("pack.toml");
        Files.writeString(pack, source);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), pack);
    }

    /** reconfigure the active Tempo as a tank robot on this file's pack. */
    private void configureAsTank() throws IOException {
        TankSideConfigs side = new TankSideConfigs().motor(edu.wpi.first.math.system.plant.DCMotor.getKrakenX60Foc(1)).ratio(8.45).motorCount(2).wheelRadius(0.0762).statorCurrentLimit(60.0);
        Path pack = tempDirectory.resolve("tank-pack.toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(new TempoConfig().withTank(new TankConfigs().left(side).right(side).topSpeed(5.5).trackWidth(0.6)).withMass(edu.wpi.first.units.Units.Kilograms.of(55)).withFootprint(RobotFootprint.circle(0.2)).withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults())), pack);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
    }

    @AfterEach
    void tearDown() {
        harness.close();
        Tempo.resetForTesting();
    }

    @Test
    void theFrozenTreeHoldsNoConnectingDrives() {
        Composer first = route(wpiPose(0, 0, 0), wpiPose(1, 0, Math.PI));
        Composer far = route(wpiPose(3, 0, 0), wpiPose(4, 0, 0));
        Setlist joined = Setlist.named("far").drive(first).drive(far);
        assertEquals("sequence(route, route)", joined.shapeForTesting());
        assertEquals(List.of(RouteCommand.ResetPolicy.AUTHORED,
            RouteCommand.ResetPolicy.FORCE_NO_RESET), joined.composerResetPoliciesForTesting());
    }

    @Test
    void aJoinThatMeetsRunsTheRouteDirectly() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(4, 2, 0)).resetOdometry(true);
        Composer second = route(wpiPose(4, 2, 0), wpiPose(6, 2, 0));
        Setlist joined = Setlist.named("meets").drive(first).drive(second);
        Setlist.CompiledRoutes compiled = joined.compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        assertTrue(harness.runStep(compiled, 0, 20.0));
        // the robot stands inside the join tolerance of the second route's start.
        harness.place(wpiPose(4.006, 2.004, Math.toRadians(0.9)));
        assertTrue(harness.runStep(compiled, 1, 20.0));
        assertFalse(Setlist.connectedForTesting(lifecycle(compiled.routes().get(1))));
        assertEquals(1, harness.resets.size(), "only the first route localizes");
        assertReached(new Point2d(6, 2));
    }

    @Test
    void routesThatEndInsideTheirArrivalToleranceChainWithoutConnectingDrives() {
        Composer a = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true)
            .to(wpiPose(5, 3, 0.5));
        Composer b = Composer.startAt(wpiPose(5, 3, 0.5)).to(wpiPose(8, 2, 0));
        Composer c = Composer.startAt(wpiPose(8, 2, 0)).to(wpiPose(8, 6, 1.0));
        Setlist chain = Setlist.named("chain").drive(a).drive(b).drive(c);
        Setlist.CompiledRoutes compiled = chain.compiledRoutesForTesting();
        compiled.run().markStart(harness.t);

        // each route stops inside the default 5 cm / 3 degree tolerance of the next one's
        // start, more than a centimeter and a degree off it, as a robot that settles short does
        Pose2d[] settled = {wpiPose(5.03, 2.98, 0.5 + Math.toRadians(2)),
            wpiPose(7.97, 2.03, Math.toRadians(-2))};
        assertTrue(harness.runStep(compiled, 0, 20.0));
        for (int step = 1; step < 3; step++) {
            harness.place(settled[step - 1]);
            assertTrue(harness.runStep(compiled, step, 20.0));
            assertFalse(Setlist.connectedForTesting(lifecycle(compiled.routes().get(step))),
                "route " + step + " connected from " + settled[step - 1]);
        }
        assertReached(new Point2d(8, 6));
    }

    @Test
    void theEndedRoutesOwnArrivalToleranceDecidesTheJoin() {
        edu.wpi.first.units.measure.Distance wide = edu.wpi.first.units.Units.Meters.of(0.2);
        edu.wpi.first.units.measure.Angle wideHeading = edu.wpi.first.units.Units.Degrees.of(10);
        Composer loose = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true);
        loose.to(wpiPose(4, 2, 0)).arriveWithin(wide, wideHeading);
        Composer second = route(wpiPose(4, 2, 0), wpiPose(6, 2, 0));
        Setlist joined = Setlist.named("loose").drive(loose)
            .then(new SetlistTest.CountingCommand(harness.drive)).drive(second);
        Setlist.CompiledRoutes compiled = joined.compiledRoutesForTesting();
        compiled.run().markStart(harness.t);

        // 15 cm and 8 degrees off is inside the 20 cm / 10 degree tolerance the route ended
        // with, so the next route runs from there.
        assertTrue(harness.runStep(compiled, 0, 20.0));
        assertEquals(0.2, compiled.run().joinTranslationToleranceM(), 1e-12);
        harness.place(wpiPose(4.15, 2, Math.toRadians(8)));
        assertTrue(harness.runStep(compiled, 2, 20.0));
        assertFalse(Setlist.connectedForTesting(lifecycle(compiled.steps().get(2))));

        // after a drive command no route precedes the join, so the default tolerance applies.
        assertTrue(harness.runStep(compiled, 1, 1.0));
        assertTrue(Double.isNaN(compiled.run().joinTranslationToleranceM()));
        harness.place(wpiPose(4.15, 2, 0));
        assertTrue(harness.runStep(compiled, 2, 20.0));
        assertTrue(Setlist.connectedForTesting(lifecycle(compiled.steps().get(2))));
    }

    @Test
    void aTranslationMissDrivesToTheStartBeforeTheRouteRuns() {
        Pose2d entry = wpiPose(6, 5, Math.PI / 2);
        Composer first = route(wpiPose(2, 2, 0), wpiPose(4, 2, 0)).resetOdometry(true);
        Composer second = route(entry, wpiPose(6, 8, Math.PI / 2));
        Setlist gap = Setlist.named("translation gap").drive(first).drive(second);

        Setlist.CompiledRoutes compiled = harness.runSteps(gap, 20.0);
        assertTrue(Setlist.connectedForTesting(lifecycle(compiled.routes().get(1))));
        assertArrivesAtStartBeforeFirstTarget(1, entry, new Point2d(6, 8), true);
    }

    @Test
    void aHeadingOnlyMissTurnsInPlace() {
        Pose2d entry = wpiPose(4, 2, Math.PI / 2);
        Composer first = route(wpiPose(2, 2, 0), wpiPose(4, 2, 0)).resetOdometry(true);
        Composer second = route(entry, wpiPose(4, 5, Math.PI / 2));
        Setlist turn = Setlist.named("heading gap").drive(first).drive(second);

        Setlist.CompiledRoutes compiled = harness.runSteps(turn, 20.0);
        assertTrue(Setlist.connectedForTesting(lifecycle(compiled.routes().get(1))));
        double drift = harness.ticks.stream().filter(SetlistHarness.Tick::connecting)
            .mapToDouble(tick -> distance(tick.pose(), new Point2d(4, 2))).max().orElseThrow();
        assertTrue(drift < 0.1, "the connecting drive translated " + drift + " m while turning");
        assertArrivesAtStartBeforeFirstTarget(1, entry, new Point2d(4, 5), true);
    }

    /** the largest gap between the robot's heading and the heading its route commands. */
    private double routeHeadingGap(int step) {
        return harness.ticks.stream()
            .filter(tick -> tick.step() == step && !tick.connecting() && tick.reference() != null)
            .mapToDouble(tick -> Math.abs(Math.IEEEremainder(
                tick.reference().getRotation().getRadians() - tick.pose().getRotation().getRadians(), 2 * Math.PI)))
            .max().orElseThrow();
    }

    @Test
    void aRouteThatEndsWithNoHeadingRequiredStillJoinsTheNextStartHeading() {
        Composer free = Composer.startAt(wpiPose(2, 2, 0))
            .to(new edu.wpi.first.math.geometry.Translation2d(4, 2));
        free.resetOdometry(true);
        Composer second = route(wpiPose(4, 2, Math.PI / 2), wpiPose(6, 2, Math.PI / 2));
        Setlist joined = Setlist.named("free end").drive(free).drive(second);
        Setlist.CompiledRoutes compiled = joined.compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        assertTrue(harness.runStep(compiled, 0, 20.0));
        assertTrue(compiled.run().compareHeading());
        harness.ticks.clear();
        assertTrue(harness.runStep(compiled, 1, 20.0));
        assertTrue(Setlist.connectedForTesting(lifecycle(compiled.routes().get(1))),
            "the robot faces 0 and the next route starts facing +y");
        double gap = routeHeadingGap(1);
        assertTrue(gap < 0.1, "the route commanded a heading " + gap + " rad from the robot's");
    }

    @Test
    void aRouteThatStartsWithNoHeadingRequiredDrivesFromTheRobotsHeading() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(4, 2, 0)).resetOdometry(true);
        Composer free = Composer.startAt(wpiPose(4, 2, Math.PI / 2))
            .to(new edu.wpi.first.math.geometry.Translation2d(6, 2));
        Setlist joined = Setlist.named("free start").drive(first).drive(free);
        Setlist.CompiledRoutes compiled = joined.compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        assertTrue(harness.runStep(compiled, 0, 20.0));
        harness.place(wpiPose(4, 2, 0.7));
        harness.ticks.clear();
        assertTrue(harness.runStep(compiled, 1, 20.0));
        assertFalse(Setlist.connectedForTesting(lifecycle(compiled.routes().get(1))),
            "a route that starts with no heading required is joined by position");
        double gap = routeHeadingGap(1);
        assertTrue(gap < 1e-6, "the route commanded a heading " + gap + " rad from the robot's");
    }

    @Test
    void theDriveToAStartThatNamesNoHeadingArrivesOnItsAuthoredHeading() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(4, 2, 0)).resetOdometry(true);
        Composer free = Composer.startAt(wpiPose(4, 4, Math.PI / 2))
            .to(new edu.wpi.first.math.geometry.Translation2d(6, 4));
        Setlist joined = Setlist.named("free start far").drive(first).drive(free);
        Setlist.CompiledRoutes compiled = joined.compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        assertTrue(harness.runStep(compiled, 0, 20.0));
        harness.place(wpiPose(4, 2, 0.7));
        harness.ticks.clear();
        assertTrue(harness.runStep(compiled, 1, 20.0));
        assertTrue(Setlist.connectedForTesting(lifecycle(compiled.routes().get(1))));
        // a holonomic connecting drive ends on the route's authored start pose, heading included
        double arrived = harness.ticks.stream().filter(SetlistHarness.Tick::connecting)
            .reduce((a, b) -> b).orElseThrow().pose().getRotation().getRadians();
        assertEquals(Math.PI / 2, arrived, Math.toRadians(3), "the connecting drive arrived facing");
        double gap = routeHeadingGap(1);
        assertTrue(gap < 1e-6, "the route commanded a heading " + gap + " rad from the robot's");
    }

    @Test
    void theHeadingIsNotComparedAfterARouteThatEndsOnADynamicHeading() {
        Composer aimed = Composer.startAt(wpiPose(2, 2, 0))
            .to(new edu.wpi.first.math.geometry.Translation2d(4, 2))
            .aimTarget(new edu.wpi.first.math.geometry.Translation2d(10, 10));
        aimed.resetOdometry(true);
        Composer second = route(wpiPose(4, 2, 0), wpiPose(6, 2, 0));
        Setlist joined = Setlist.named("aimed").drive(aimed).drive(second);
        Setlist.CompiledRoutes compiled = joined.compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        assertTrue(harness.runStep(compiled, 0, 20.0));
        assertFalse(compiled.run().compareHeading());
        harness.place(wpiPose(4, 2, 0.7));
        assertTrue(harness.runStep(compiled, 1, 20.0));
        assertFalse(Setlist.connectedForTesting(lifecycle(compiled.routes().get(1))),
            "a dynamic exit heading is compared by translation only");
    }

    /**
     * the core starts a holding leg after a leg a reactive aim alone steers at the heading the
     * aim left, so the route's exit heading is the match's and the next route is joined by
     * translation only.
     */
    @Test
    void theHeadingIsNotComparedAfterHoldingLegsThatFollowAReactiveAim() {
        Composer aimed = Composer.startAt(wpiPose(2, 2, 0))
            .to(new edu.wpi.first.math.geometry.Translation2d(4, 2))
            .aimTarget(new edu.wpi.first.math.geometry.Translation2d(10, 10))
            .to(new edu.wpi.first.math.geometry.Translation2d(4, 3));
        aimed.resetOdometry(true);
        Composer second = route(wpiPose(4, 3, 0), wpiPose(6, 3, 0));
        Setlist joined = Setlist.named("aimed then held").drive(aimed).drive(second);
        Setlist.CompiledRoutes compiled = joined.compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        assertTrue(harness.runStep(compiled, 0, 20.0));
        assertFalse(compiled.run().compareHeading());
        harness.place(wpiPose(4, 3, 0.7));
        assertTrue(harness.runStep(compiled, 1, 20.0));
        assertFalse(Setlist.connectedForTesting(lifecycle(compiled.routes().get(1))),
            "the held legs keep the aim's heading, so only translation is compared");
    }

    @Test
    void aDriveCommandBetweenRoutesIsJudgedByWhereItLeftTheRobot() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(4, 2, 0)).resetOdometry(true);
        Composer second = route(wpiPose(4, 2, 0), wpiPose(6, 2, 0));
        SetlistTest.CountingCommand nudge = new SetlistTest.CountingCommand(harness.drive);
        Setlist opaque = Setlist.named("drive between").drive(first).then(nudge).drive(second);
        Setlist.CompiledRoutes compiled = opaque.compiledRoutesForTesting();
        assertEquals(3, compiled.steps().size());
        compiled.run().markStart(harness.t);
        assertTrue(harness.runStep(compiled, 0, 20.0));

        // a drive command that leaves the robot on the start needs no connecting drive.
        assertTrue(harness.runStep(compiled, 1, 1.0));
        assertEquals(1, nudge.initializes);
        harness.place(wpiPose(4, 2, 0));
        assertTrue(harness.runStep(compiled, 2, 20.0));
        assertFalse(Setlist.connectedForTesting(lifecycle(compiled.steps().get(2))));

        // one that leaves it a meter away does.
        harness.ticks.clear();
        assertTrue(harness.runStep(compiled, 1, 1.0));
        harness.place(wpiPose(4, 3, 0));
        assertTrue(harness.runStep(compiled, 2, 20.0));
        assertTrue(Setlist.connectedForTesting(lifecycle(compiled.steps().get(2))));
        assertArrivesAtStartBeforeFirstTarget(2, wpiPose(4, 2, 0), new Point2d(6, 2), true);
    }

    @Test
    void aDriveCommandMakesTheHeadingCountAgain() {
        Composer aimed = Composer.startAt(wpiPose(2, 2, 0))
            .to(new edu.wpi.first.math.geometry.Translation2d(4, 2))
            .aimTarget(new edu.wpi.first.math.geometry.Translation2d(10, 10));
        aimed.resetOdometry(true);
        Composer second = route(wpiPose(4, 2, 0), wpiPose(6, 2, 0));
        Setlist joined = Setlist.named("aimed then drive")
            .drive(aimed).then(new SetlistTest.CountingCommand(harness.drive)).drive(second);
        Setlist.CompiledRoutes compiled = joined.compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        assertTrue(harness.runStep(compiled, 0, 20.0));
        assertFalse(compiled.run().compareHeading());
        assertTrue(harness.runStep(compiled, 1, 1.0));
        assertTrue(compiled.run().compareHeading());
        harness.place(wpiPose(4, 2, 0.7));
        assertTrue(harness.runStep(compiled, 2, 20.0));
        assertTrue(Setlist.connectedForTesting(lifecycle(compiled.steps().get(2))));
    }

    @Test
    void aRouteThatEndedEarlyIsFollowedByADriveToTheNextStart() {
        Composer early = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true);
        early.to(new edu.wpi.first.math.geometry.Translation2d(8, 2)).endWhen(
            () -> harness.pose().getX() > 4.0);
        Composer second = route(wpiPose(8, 2, 0), wpiPose(8, 5, 0));
        Setlist joined = Setlist.named("ended early").drive(early).drive(second);

        Setlist.CompiledRoutes compiled = harness.runSteps(joined, 20.0);
        assertTrue(harness.lastPose(0).getX() < 7.0, "the first route ended short of its target");
        assertTrue(Setlist.connectedForTesting(lifecycle(compiled.routes().get(1))));
        assertArrivesAtStartBeforeFirstTarget(1, wpiPose(8, 2, 0), new Point2d(8, 5), true);
    }

    @Test
    void aRouteInterruptedPartWayIsFollowedByADriveToTheNextStart() {
        // what a race or a deadline does to a route: end it wherever it is.
        Composer first = route(wpiPose(2, 2, 0), wpiPose(8, 2, 0)).resetOdometry(true);
        Composer second = route(wpiPose(8, 2, 0), wpiPose(8, 5, 0));
        Setlist raced = Setlist.named("raced").drive(first).drive(second);
        Setlist.CompiledRoutes compiled = raced.compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        assertFalse(harness.runStep(compiled, 0, 1.0),
            "a second of an eight-meter route does not finish it");
        assertTrue(harness.pose().getX() < 7.0);
        assertTrue(harness.runStep(compiled, 1, 20.0));
        assertTrue(Setlist.connectedForTesting(lifecycle(compiled.routes().get(1))));
        assertArrivesAtStartBeforeFirstTarget(1, wpiPose(8, 2, 0), new Point2d(8, 5), true);
    }

    @Test
    void anInterruptedConnectingDriveEndsWithoutStartingItsRoute() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(4, 2, 0)).resetOdometry(true);
        Composer second = route(wpiPose(12, 2, 0), wpiPose(14, 2, 0));
        Setlist gap = Setlist.named("interrupted connector").drive(first).drive(second);
        Setlist.CompiledRoutes compiled = gap.compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        assertTrue(harness.runStep(compiled, 0, 20.0));
        Command step = exported(compiled.routes().get(1));
        assertFalse(harness.run(step, 1, 0.5, compiled.run()::execute));
        assertTrue(Setlist.connectedForTesting(lifecycle(step)));
        assertNull(Setlist.routeForTesting(lifecycle(step)).auto(), "the route never started");
        assertTrue(compiled.run().compareHeading(), "a connecting drive ends on a fixed heading");
    }

    @Test
    void nestedSetlistsDecideTheirJoinsOnTheRobot() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(4, 2, 0)).resetOdometry(true);
        Composer second = route(wpiPose(6, 2, 0), wpiPose(8, 2, 0));
        Composer third = route(wpiPose(8, 2, 0), wpiPose(8, 4, 0));
        Setlist nested = Setlist.named("nested").drive(second).drive(third);
        Setlist outer = Setlist.named("outer").drive(first).then(nested);
        assertEquals("sequence(route, sequence(route, route))", outer.shapeForTesting());

        Setlist.CompiledRoutes compiled = harness.runSteps(outer, 20.0);
        assertEquals(3, compiled.routes().size());
        assertTrue(Setlist.connectedForTesting(lifecycle(compiled.routes().get(1))),
            "the nested Setlist's first route is not the auto's first");
        assertArrivesAtStartBeforeFirstTarget(1, wpiPose(6, 2, 0), new Point2d(8, 2), true);
        assertEquals(1, harness.resets.size());

        // run on its own, the nested Setlist's first route is the auto's first.
        assertEquals(List.of(RouteCommand.ResetPolicy.AUTHORED,
                RouteCommand.ResetPolicy.FORCE_NO_RESET),
            nested.composerResetPoliciesForTesting());
    }

    @Test
    void aTankTranslationGapConnectsWithoutStrafing() throws IOException {
        configureAsTank();
        harness.close();
        harness = new SetlistHarness();
        Pose2d entry = wpiPose(6, 5, Math.PI / 2);
        Composer first = route(wpiPose(2, 2, 0), wpiPose(4, 2, 0)).resetOdometry(true);
        Composer second = route(entry, wpiPose(6, 8, Math.PI / 2));
        Setlist gap = Setlist.named("tank translation gap").drive(first).drive(second);

        Setlist.CompiledRoutes compiled = harness.runSteps(gap, 20.0);
        assertTrue(Setlist.connectedForTesting(lifecycle(compiled.routes().get(1))));
        for (SetlistHarness.Tick tick : harness.ticks) {
            assertEquals(0.0, tick.speeds().vyMetersPerSecond, 1e-12,
                "a tank never strafes; step " + tick.step() + " at " + tick.pose());
        }
        // a tank's heading follows its path, so the handoff is checked on translation.
        assertArrivesAtStartBeforeFirstTarget(1, entry, new Point2d(6, 8), false);
    }

    @Test
    void aConnectingDriveWithNoPlannableRouteIsSkippedAndFailsTheRun() throws Exception {
        // the later route's own avoid region covers its start, so the drive there
        // cannot plan and is skipped; the run fails without driving its route.
        Composer first = route(wpiPose(2, 2, 0), wpiPose(4, 2, 0)).resetOdometry(true);
        Composer second = route(wpiPose(8, 2, 0), wpiPose(10, 2, 0))
            .avoid(com.tempo.Region.rectangle(7.5, 1.5, 8.5, 2.5));
        Setlist gap = Setlist.named("unplannable gap").drive(first).drive(second);
        Setlist.CompiledRoutes compiled = gap.compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        assertTrue(harness.runStep(compiled, 0, 20.0));
        Command step = exported(compiled.steps().get(1));
        String console = captureErr(() -> assertTrue(harness.run(step, 1, 20.0, null, false)));
        RouteCommand connector = Setlist.lastConnectorForTesting(lifecycle(step));
        assertNotNull(connector, "the connecting drive never ran");
        assertArrayEquals(new int[] {0}, connector.auto().skippedSegmentIndices(),
            "the connecting drive's one leg was not skipped");
        assertTrue(console.contains("[Tempo] the drive to the next route's start (target 8.0, 2.0)"
            + " has no plannable route; skipped"), console);
        assertNull(Setlist.routeForTesting(lifecycle(step)).auto(), "the route drove after the skip");
    }

    @Test
    void aRouteStepsItsFirstCommandFromTheMeasuredSpeedsTheDrivetrainReports() {
        harness.reportSpeeds(() -> new ChassisSpeeds(1.5, 0.0, 0.0));
        Composer moving = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true)
            .limits(2.0, 6.0, 8.0).to(wpiPose(8, 2, 0));
        Setlist.CompiledRoutes compiled = Setlist.named("measured").drive(moving)
            .compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        assertTrue(harness.runStep(compiled, 0, 20.0));
        ChassisSpeeds first = harness.writes.stream().filter(write -> write.by().equals("route"))
            .findFirst().orElseThrow().speeds();
        // the first command steps from 1.5 m/s within the leg's 8 m/s^2, one loop's worth
        assertEquals(1.5, first.vxMetersPerSecond, 0.16, "first command " + first);
        assertEquals(0.0, first.vyMetersPerSecond, 0.16, "first command " + first);
    }

    @Test
    void aConnectingDriveRunsAtTheRobotsOwnLimits() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(4, 2, 0)).resetOdometry(true);
        Composer limited = Composer.startAt(wpiPose(8, 2, 0)).limits(1.5, 2.0, 3.0)
            .to(wpiPose(10, 2, 0));
        Composer half = Composer.startAt(wpiPose(12, 2, 0)).speed(Speed.HALF)
            .to(wpiPose(14, 2, 0));
        Setlist gaps = Setlist.named("limited gaps").drive(first).drive(limited).drive(half);
        Setlist.CompiledRoutes compiled = gaps.compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        assertTrue(harness.runStep(compiled, 0, 20.0));
        TrajectoryConstraints full = Speed.FULL.constraints();
        for (int step = 1; step <= 2; step++) {
            Command route = exported(compiled.steps().get(step));
            assertTrue(harness.run(route, step, 30.0, null, false));
            RouteCommand connector = Setlist.lastConnectorForTesting(lifecycle(route));
            assertNotNull(connector, "the connecting drive never ran");
            // the next route's first leg keeps its own limits; the drive to its start is not
            // slowed to them
            TrajectoryConstraints limits = com.tempo.ComposerTestAccess
                .segments(connector.auto()).get(0).constraints();
            assertEquals(full.maxVelocityMps(), limits.maxVelocityMps(), 0.0);
            assertEquals(full.maxAccelerationMps2(), limits.maxAccelerationMps2(), 0.0);
            assertEquals(full.maxCentripetalMps2(), limits.maxCentripetalMps2(), 0.0);
        }
    }

    @Test
    void aConnectingDriveTurnsOnAPlannedProfileFromTheRobotsHeading() {
        double limit = Tempo.config().maxAngularAccelerationRadps2();
        assertFalse(Double.isFinite(limit) && limit > 0.0, "the test robot has no angular limit");
        Pose2d entry = wpiPose(4, 2, Math.PI / 2);
        Composer first = route(wpiPose(2, 2, 0), wpiPose(4, 2, 0)).resetOdometry(true);
        Composer second = route(entry, wpiPose(4, 5, Math.PI / 2));
        Setlist turn = Setlist.named("planned turn").drive(first).drive(second);

        harness.runSteps(turn, 20.0);
        List<Pose2d> references = harness.ticks.stream()
            .filter(tick -> tick.connecting() && tick.reference() != null)
            .map(SetlistHarness.Tick::reference).toList();
        assertTrue(references.size() > 2, "the connecting drive tracked no reference");
        // the reference begins at the robot's heading and sweeps through intermediate
        // headings to the start heading: a planned turn, not a step that feedback alone
        // would have to close.
        assertEquals(0.0, references.get(0).getRotation().getRadians(), Math.toRadians(2));
        double previous = references.get(0).getRotation().getRadians();
        boolean intermediate = false;
        for (Pose2d reference : references) {
            assertTrue(reference.getRotation().getRadians() >= previous - 1e-9,
                "reference heading reversed at " + reference.getRotation().getRadians());
            intermediate |= reference.getRotation().getRadians() > Math.toRadians(5)
                && reference.getRotation().getRadians() < Math.toRadians(85);
            previous = reference.getRotation().getRadians();
        }
        assertTrue(intermediate, "reference heading stepped straight to the start heading");
        assertEquals(Math.PI / 2, previous, Math.toRadians(3));
        assertArrivesAtStartBeforeFirstTarget(1, entry, new Point2d(4, 5), true);
    }

    @Test
    void aConnectingDrivePlansAroundTheNextRoutesAvoidRegion() {
        Pose2d entry = wpiPose(8, 2, 0);
        Composer first = route(wpiPose(2, 2, 0), wpiPose(4, 2, 0)).resetOdometry(true);
        Composer second = route(entry, wpiPose(10, 2, 0))
            .avoid(com.tempo.Region.rectangle(5.5, 1.0, 6.5, 3.0));
        Setlist gap = Setlist.named("avoid gap").drive(first).drive(second);

        Setlist.CompiledRoutes compiled = harness.runSteps(gap, 20.0);
        assertTrue(Setlist.connectedForTesting(lifecycle(compiled.routes().get(1))));
        for (SetlistHarness.Tick tick : harness.ticks) {
            Pose2d at = tick.pose();
            assertFalse(tick.connecting() && at.getX() > 5.5 && at.getX() < 6.5
                && at.getY() > 1.0 && at.getY() < 3.0,
                "the connecting drive entered the avoid region at " + at);
        }
        assertArrivesAtStartBeforeFirstTarget(1, entry, new Point2d(10, 2), true);
    }

    @Test
    void aTankNeverStrafesAndLeavesAHeadingOnlyGapToItsRoute() throws IOException {
        configureAsTank();
        harness.close();
        harness = new SetlistHarness();
        Composer first = route(wpiPose(2, 2, 0), wpiPose(4, 2, 0)).resetOdometry(true);
        Composer second = route(wpiPose(4, 2, Math.PI / 2), wpiPose(4, 5, Math.PI / 2));
        Setlist turn = Setlist.named("tank heading gap").drive(first).drive(second);

        Setlist.CompiledRoutes compiled = harness.runSteps(turn, 20.0);
        // a tank's connecting drive ends on arriving in position, so it cannot turn the robot
        // in place; the heading is not compared and the route turns onto its own path.
        assertFalse(Setlist.connectedForTesting(lifecycle(compiled.routes().get(1))));
        assertReached(new Point2d(4, 5));
        for (SetlistHarness.Tick tick : harness.ticks) {
            assertEquals(0.0, tick.speeds().vyMetersPerSecond, 1e-12,
                "a tank never strafes; step " + tick.step() + " at " + tick.pose());
        }
    }

    @Test
    void aMirrorSymmetryPackMirrorsTheLivePoseIntoTheRoutesFrame() throws IOException {
        configurePack("""
            [meta]
            name = "Mirror routes"
            year = 2026
            version = 1
            [field]
            lengthM = 20.0
            widthM = 20.0
            origin = "alwaysBlue"
            symmetry = "mirror"
            fieldCenterM = [8.0, 6.0]
            """);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        harness.close();
        harness = new SetlistHarness();
        // red-authored (13, 4, pi - 0.4) mirrors across x = 8 to (3, 4, 0.4) for a blue robot.
        Pose2d authoredEntry = wpiPose(13, 4, Math.PI - 0.4);
        Composer first = route(wpiPose(1, 2, 0), wpiPose(3, 2, 0.4)).resetOdometry(true);
        Composer second = route(authoredEntry, wpiPose(12, 5, Math.PI - 0.4))
            .originAlliance(Alliance.RED);
        Setlist mixed = Setlist.named("mirror gap").drive(first).drive(second);

        Setlist.CompiledRoutes compiled = harness.runSteps(mixed, 20.0);
        assertTrue(Setlist.connectedForTesting(lifecycle(compiled.routes().get(1))));
        Pose2d start = Field.mirror(authoredEntry);
        assertEquals(3.0, start.getX(), 1e-9);
        assertEquals(0.4, start.getRotation().getRadians(), 1e-9);
        assertArrivesAtStartBeforeFirstTarget(1, start, new Point2d(4, 5), true);
    }

    @Test
    void aMixedAllianceHeadingMismatchTurnsBeforeTheRoute() {
        // red-authored (15, 18, pi - 0.3) mirrors to (5, 2, -0.3) for a blue robot: the
        // blue route ends right there, facing 0.
        Pose2d authoredEntry = wpiPose(15, 18, Math.PI - 0.3);
        Composer first = route(wpiPose(3, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
        Composer second = route(authoredEntry, wpiPose(15, 15, Math.PI - 0.3))
            .originAlliance(Alliance.RED);
        Setlist mixed = Setlist.named("mixed heading").drive(first).drive(second);

        Setlist.CompiledRoutes compiled = harness.runSteps(mixed, 20.0);
        assertTrue(Setlist.connectedForTesting(lifecycle(compiled.routes().get(1))));
        Pose2d start = Field.mirror(authoredEntry);
        double drift = harness.ticks.stream().filter(SetlistHarness.Tick::connecting)
            .mapToDouble(tick -> distance(tick.pose(), new Point2d(start.getX(), start.getY())))
            .max().orElseThrow();
        assertTrue(drift < 0.1, "the connecting drive translated " + drift + " m while turning");
        assertArrivesAtStartBeforeFirstTarget(1, start, new Point2d(5, 5), true);
    }

    @Test
    void aConnectingDriveEndedEarlyClosesTheRouteRuntimeBuiltForIt() throws Exception {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(4, 2, 0)).resetOdometry(true);
        Composer second = route(wpiPose(12, 2, 0), wpiPose(14, 2, 0));
        Setlist gap = Setlist.named("connector ended").drive(first).drive(second);
        Setlist.CompiledRoutes compiled = gap.compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        assertTrue(harness.runStep(compiled, 0, 20.0));
        Command step = exported(compiled.steps().get(1));
        TempoAuto[] built = new TempoAuto[1];
        assertFalse(harness.run(step, 1, 0.5, () -> {
            if (built[0] == null) built[0] = warmedRuntime(Setlist.routeForTesting(lifecycle(step)));
        }, false));
        assertNotNull(built[0], "no route runtime was built ahead of the route");
        assertTrue(closed(built[0]), "the runtime built for the route was left open");
        assertNull(warmedRuntime(Setlist.routeForTesting(lifecycle(step))));
    }

    /**
     * a root that runs inside a larger command is not scheduled itself, and a warmup then
     * leaves its run alone: the route driving now builds no second runtime behind it.
     */
    @Test
    void aWarmupWhileTheRootRunsLeavesItsRunAlone() {
        Composer only = route(wpiPose(2, 2, 0), wpiPose(8, 2, 0)).resetOdometry(true);
        Command root = Setlist.named("warm while running").drive(only).command();
        boolean[] built = {false};
        assertFalse(harness.run(root, 0, 0.5, () -> {
            RouteCommand running = Setlist.rootRoutesForTesting(lifecycle(root)).get(0);
            ((Warmable) root).warmup();
            built[0] |= warmedRuntime(running) != null;
        }, false));
        assertFalse(built[0], "a warmup built a runtime for the route of the run in progress");
    }

    /**
     * a root's warmup compiles the next run once and builds its route's runtime and first plan
     * once; the run that follows runs that tree and drives that runtime.
     */
    @Test
    void aRootWarmsOnceAndItsNextRunAdoptsWhatItBuilt() {
        Composer only = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
        Command root = Setlist.named("warm once").drive(only).command();
        ((Warmable) root).warmup();
        RouteCommand route = Setlist.rootRoutesForTesting(lifecycle(root)).get(0);
        TempoAuto built = warmedRuntime(route);
        assertNotNull(built, "the warmup built no runtime");
        assertTrue(built.plannedPath().length > 1, "the warmup took no first plan");
        for (int i = 0; i < 4; i++) ((Warmable) root).warmup();
        assertSame(route, Setlist.rootRoutesForTesting(lifecycle(root)).get(0), "a warmup compiled again");
        assertSame(built, warmedRuntime(route), "a warmup rebuilt a runtime it had");

        harness.place(wpiPose(0.5, 0.5, 0));
        RouteCommand[] ran = {null};
        TempoAuto[] drove = {null};
        assertTrue(harness.run(root, 0, 20.0, () -> {
            if (ran[0] == null) {
                ran[0] = Setlist.rootRoutesForTesting(lifecycle(root)).get(0);
                drove[0] = ran[0].auto();
            }
        }));
        assertSame(route, ran[0], "the run compiled a tree of its own");
        assertSame(built, drove[0], "the run built a runtime of its own");
        assertEquals(1, harness.resets.size());
        assertEquals(2.0, harness.resets.get(0).getX(), 1e-12);

        RouteCommand[] next = {null};
        assertTrue(harness.run(root, 0, 20.0, () -> {
            if (next[0] == null) next[0] = Setlist.rootRoutesForTesting(lifecycle(root)).get(0);
        }));
        assertNotSame(route, next[0], "a run that was not warmed ran the tree of the one before");
    }

    /**
     * an alliance source robot code installs after composing its autos decides their frame: a
     * route reads the source as it warms up and as its run starts, never the one installed when
     * the route was composed.
     */
    @Test
    void anAllianceSourceInstalledAfterComposingDecidesTheFrame() {
        Composer path = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
        Command root = Setlist.named("late source").drive(path).command();
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.RED);
        ((Warmable) root).warmup();
        TempoAuto warmed = warmedRuntime(Setlist.rootRoutesForTesting(lifecycle(root)).get(0));
        assertNotNull(warmed, "the warmup built no runtime");
        assertEquals(Alliance.RED, warmed.runtimeAlliance());
        assertTrue(warmed.isFlipped(), "a blue route on the red alliance runs mirrored");

        TempoAuto direct = ComposerAccess.newRuntime(path);
        direct.coordination().runtimeStartPose();
        assertTrue(direct.isFlipped(), "a runtime built from the frozen route reads the source too");
        direct.close();

        // the source answers blue by the time the auto starts: the run drives unmirrored.
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        harness.place(wpiPose(2, 2, 0));
        TempoAuto[] drove = {null};
        assertTrue(harness.run(root, 0, 20.0, () -> {
            if (drove[0] == null) drove[0] = Setlist.rootRoutesForTesting(lifecycle(root)).get(0).auto();
        }));
        assertEquals(Alliance.BLUE, drove[0].runtimeAlliance());
        assertFalse(drove[0].isFlipped());
        assertReached(new Point2d(5, 2));
    }

    /** a route command built by hand warms once, and its run drives that runtime. */
    @Test
    void aRouteCommandWarmsOnceAndItsRunAdoptsTheRuntime() {
        Composer path = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
        RouteCommand command = handBuilt(path);
        command.warmup();
        TempoAuto built = warmedRuntime(command);
        assertNotNull(built, "the warmup built no runtime");
        assertTrue(built.plannedPath().length > 1, "the warmup took no first plan");
        for (int i = 0; i < 4; i++) command.warmup();
        assertSame(built, warmedRuntime(command), "a warmup rebuilt a runtime it had");

        harness.place(wpiPose(0.5, 0.5, 0));
        TempoAuto[] drove = {null};
        assertTrue(harness.run(command, 0, 20.0, () -> {
            if (drove[0] == null) drove[0] = command.auto();
        }));
        assertSame(built, drove[0], "the run built a runtime of its own");
        assertNull(warmedRuntime(command));
    }

    /**
     * a robot runtime negotiates its route's junctions on a worker, so the warmup that builds it
     * may warm nothing yet: a warmup after the negotiation lands takes the first plan, and a
     * warmed runtime keeps it.
     */
    @Test
    void aLaterWarmupTakesTheFirstPlanOnceTheJunctionsLand() throws Exception {
        Composer path = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true)
            .to(wpiPose(5, 2, 0)).limits(2.0, 2.0, 3.0).to(wpiPose(8, 4, 0));
        RouteCommand command = new RouteCommand(harness.drive,
            () -> harness.pose(),
            reset -> harness.place(reset), harness::command,
            () -> {
                TempoAuto auto = ComposerAccess.newRuntime(path);
                ComposerAccess.robotPlanning(auto, 0.0);
                return auto;
            },
            RouteCommand.ResetPolicy.AUTHORED, () -> harness.t, harness.scheduler.neutral());
        long deadline = System.nanoTime() + 30_000_000_000L;
        TempoAuto built = null;
        while (System.nanoTime() < deadline) {
            command.warmup();
            built = warmedRuntime(command);
            if (built != null && built.plannedPath().length > 1) {
                break;
            }
            Thread.sleep(1);
        }
        assertNotNull(built, "the warmup built no runtime");
        assertTrue(built.plannedPath().length > 1, "no warmup took the first plan");
        for (int i = 0; i < 4; i++) command.warmup();
        assertSame(built, warmedRuntime(command), "a warmup rebuilt a runtime it had");
        assertTrue(built.plannedPath().length > 1, "a warmup dropped the first plan");
    }

    /**
     * a route command that runs inside a larger command is not scheduled itself, and a warmup
     * then leaves its run alone. Once the run has ended, a warmup builds the next.
     */
    @Test
    void aRouteCommandRunningInsideALargerCommandIgnoresAWarmup() {
        RouteCommand command = handBuilt(
            route(wpiPose(2, 2, 0), wpiPose(8, 2, 0)).resetOdometry(true));
        harness.place(wpiPose(0.5, 0.5, 0));
        boolean[] built = {false};
        assertFalse(harness.run(command, 0, 0.5, () -> {
            command.warmup();
            built[0] |= warmedRuntime(command) != null;
        }, false));
        assertFalse(built[0], "a warmup built a runtime behind the route driving now");
        command.warmup();
        assertNotNull(warmedRuntime(command), "a warmup after the run ended built nothing");
    }

    /** a nested Setlist's route is the auto's: a warmup plans it ahead and the run adopts it. */
    @Test
    void aWarmupReachesTheRouteOfANestedSetlist() {
        Composer only = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
        Setlist inner = Setlist.named("inner").drive(only);
        Command root = Setlist.named("outer").then(inner).command();
        ((Warmable) root).warmup();
        RouteCommand route = Setlist.rootRoutesForTesting(lifecycle(root)).get(0);
        TempoAuto built = warmedRuntime(route);
        assertNotNull(built, "the warmup built no runtime for the nested route");
        assertTrue(built.plannedPath().length > 1, "the nested route took no first plan");

        harness.place(wpiPose(0.5, 0.5, 0));
        TempoAuto[] drove = {null};
        assertTrue(harness.run(root, 0, 20.0, () -> {
            if (drove[0] == null) drove[0] = Setlist.rootRoutesForTesting(lifecycle(root)).get(0).auto();
        }));
        assertSame(built, drove[0], "the nested route built a runtime of its own");
    }

    private RouteCommand handBuilt(Composer path) {
        return new RouteCommand(harness.drive,
            () -> harness.pose(),
            reset -> harness.place(reset), harness::command,
            () -> ComposerAccess.newRuntime(path),
            RouteCommand.ResetPolicy.AUTHORED, () -> harness.t, harness.scheduler.neutral());
    }

    /** the runtime the command holds ready, once the build its warmup started has finished. */
    private static TempoAuto warmedRuntime(RouteCommand command) {
        command.settleWarmupForTesting();
        return (TempoAuto) read(RouteCommand.class, "warmedAuto", command);
    }

    private static boolean closed(TempoAuto auto) {
        return (boolean) read(TempoAuto.class, "closed", auto);
    }

    private static Object read(Class<?> type, String name, Object target) {
        try {
            var field = type.getDeclaredField(name);
            field.setAccessible(true);
            return field.get(target);
        } catch (ReflectiveOperationException error) {
            throw new AssertionError(error);
        }
    }

    @Test
    void aConnectingDriveThatCannotBeBuiltIsReportedAndFailsTheRun() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(4, 2, 0)).resetOdometry(true);
        Composer second = route(wpiPose(6, 2, 0), wpiPose(8, 2, 0));
        Setlist gap = Setlist.named("off the field").drive(first).drive(second);
        Setlist.CompiledRoutes compiled = gap.compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        assertTrue(harness.runStep(compiled, 0, 20.0));
        // odometry that reads the robot far off the field cannot start a route.
        harness.place(wpiPose(-5, 2, 0));
        String console = captureErr(() -> {
            Command step = exported(compiled.routes().get(1));
            step.initialize();
            assertFalse(Setlist.connectedForTesting(lifecycle(step)));
            assertNull(Setlist.routeForTesting(lifecycle(step)).auto(), "the route drove");
            assertTrue(step.isFinished(), "the run ended as its drive to the start failed");
            step.end(false);
        });
        assertTrue(console.contains("[Tempo] the drive to the next route's start could not be built"),
            console);
        assertTrue(console.contains("; the run fails"), console);
    }

    @Test
    void aConnectingDriveFromAHeadingThatIsNotANumberIsReportedInTheQuerysWords() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(4, 2, 0)).resetOdometry(true);
        Composer second = route(wpiPose(6, 2, 0), wpiPose(8, 2, 0));
        Setlist.CompiledRoutes compiled = Setlist.named("no heading").drive(first)
            .then(new SetlistTest.CountingCommand()).drive(second).compiledTopStepsForTesting();
        compiled.run().markStart(harness.t);
        assertTrue(harness.runStep(compiled, 0, 20.0));
        assertTrue(harness.runStep(compiled, 1, 20.0));
        // the route before ended moving into a drive to this start, as the core chose
        // (flowed_out's fifth value 0), so the drive runs wherever the robot reads: here on
        // the field, away from the start, with a heading that is not a number
        compiled.run().routeEnded(true, 0.05, 0.05235987755982989,
            new double[] {2.0, 0.0, 0.0, 0.25, 0.0});
        harness.place(wpiPose(5, 3, Double.NaN));
        String console = captureErr(() -> {
            Command step = exported(compiled.steps().get(2));
            step.initialize();
            assertNull(Setlist.lastConnectorForTesting(lifecycle(step)), "no drive was built");
            step.end(false);
        });
        assertTrue(console.contains("[Tempo] the drive to the next route's start could not be"
            + " built (connector poses must contain three finite numbers); the run fails"),
            console);
    }

    @Test
    void aRedRouteAfterABlueOneConnectsInItsOwnFrame() {
        // red-authored (15, 16, pi) mirrors to (5, 4, 0) for a blue robot, 2 m past
        // the blue route's exit.
        Pose2d authoredEntry = wpiPose(15, 16, Math.PI);
        Composer first = route(wpiPose(1, 2, 0), wpiPose(3, 2, 0)).resetOdometry(true);
        Composer second = route(authoredEntry, wpiPose(13, 16, Math.PI))
            .originAlliance(Alliance.RED);
        Setlist mixed = Setlist.named("mixed gap").drive(first).drive(second);

        Setlist.CompiledRoutes compiled = harness.runSteps(mixed, 20.0);
        assertTrue(Setlist.connectedForTesting(lifecycle(compiled.routes().get(1))));
        assertArrivesAtStartBeforeFirstTarget(1, Field.mirror(authoredEntry), new Point2d(7, 4), true);
    }

    @Test
    void mixedAlliancesThatMeetRunWithoutConnectingDrives() {
        Pose2d entry = wpiPose(3, 2, 0.4);
        Composer first = route(wpiPose(1, 1, 0), entry).resetOdometry(true);
        Composer second = route(Field.mirror(entry), Field.mirror(wpiPose(4, 3, -0.2)))
            .originAlliance(Alliance.RED);
        Setlist mixed = Setlist.named("mixed").drive(first).drive(second);
        Setlist.CompiledRoutes compiled = mixed.compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        assertTrue(harness.runStep(compiled, 0, 20.0));
        harness.place(entry);
        assertTrue(harness.runStep(compiled, 1, 20.0));
        assertFalse(Setlist.connectedForTesting(lifecycle(compiled.routes().get(1))));
        try (var runtime = ComposerAccess.newRuntime(second)) {
            assertEquals(Field.mirror(entry), runtime.startPose());
            assertEquals(Alliance.RED, runtime.alliance());
        }
    }

    /**
     * a mixed blue and red Setlist whose alliance source answers neutral resolves its first
     * route's origin, and a build presets that alliance: the runtime a warmup builds stays
     * consistent, a later warmup keeps it, and a start adopts it rather than building again.
     */
    @Test
    void aMixedSetlistOnANeutralSourceKeepsAndAdoptsWhatItWarms() {
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.NEUTRAL);
        Composer first = route(wpiPose(1, 2, 0), wpiPose(3, 2, 0)).resetOdometry(true);
        Composer second = route(wpiPose(17, 18, Math.PI), wpiPose(16, 18, Math.PI))
            .originAlliance(Alliance.RED);
        List<RouteCommand> commands = Setlist.named("mixed neutral").drive(first).drive(second)
            .compiledComposersForTesting();
        for (RouteCommand command : commands) {
            // on a robot, which never waits for a build.
            command.waitsForBuildsForTesting(false);
            command.warmup();
            TempoAuto warmed = warmedRuntime(command);
            assertNotNull(warmed, "the warmup built no runtime");
            assertEquals(Alliance.BLUE, warmed.runtimeAlliance());
            assertTrue(warmed.warmConsistent(), "a build resolved an alliance its runtime rejects");
            for (int i = 0; i < 3; i++) command.warmup();
            assertSame(warmed, warmedRuntime(command), "a warmup rebuilt a consistent runtime");
        }
        RouteCommand start = commands.get(0);
        TempoAuto warmed = warmedRuntime(start);
        harness.place(wpiPose(1, 2, 0));
        start.initialize(harness.t);
        assertFalse(start.startPendingForTesting(), "the start built its runtime again");
        assertSame(warmed, start.auto(), "the start did not adopt the warmed runtime");
        start.end(true);
        commands.get(1).discardUpcoming();
    }

    @Test
    void mixedRuntimeFactoriesUseFirstOriginOnlyWhenLiveAllianceIsUnknown() throws Exception {
        AtomicReference<Alliance> source = new AtomicReference<>(Alliance.NEUTRAL);
        com.tempo.internal.LiveAlliance.sourceForTesting(source::get);
        for (Alliance origin : List.of(Alliance.BLUE, Alliance.RED)) {
            Alliance opposite = origin == Alliance.BLUE ? Alliance.RED : Alliance.BLUE;
            Composer first = route(wpiPose(1, 2, 0), wpiPose(3, 2, 0))
                .originAlliance(origin).resetOdometry(true);
            Composer second = route(wpiPose(17, 18, Math.PI), wpiPose(16, 18, Math.PI))
                .originAlliance(opposite).resetOdometry(true);
            List<RouteCommand> commands = Setlist.named("mixed").drive(first).drive(second)
                .compiledComposersForTesting();

            for (Alliance live : new Alliance[]{Alliance.NEUTRAL, null, Alliance.BLUE, Alliance.RED}) {
                source.set(live);
                Alliance effective = live == null || live == Alliance.NEUTRAL ? origin : live;
                for (int i = 0; i < commands.size(); i++) {
                    try (TempoAuto runtime = runtimeFactory(commands.get(i)).get()) {
                        runtime.warm();
                        Pose2d[] planned = runtime.plannedPath();
                        assertTrue(planned.length > 1);
                        CorePose start = runtime.coordination().runtimeStartPose();
                        Pose2d expected = wpiPose(i == 0 ? 1 : 3, 2, 0);
                        if (effective != origin) expected = Field.mirror(expected);
                        assertEquals(expected.getX(), planned[0].getX(), 1e-9);
                        assertEquals(expected.getY(), planned[0].getY(), 1e-9);
                        assertEquals(Math.cos(expected.getRotation().getRadians()),
                            Math.cos(start.headingRad()), 1e-9);
                        assertTrue(runtime.warmConsistent());
                    }
                }
            }
            source.set(Alliance.NEUTRAL);
            try (TempoAuto standalone = ComposerAccess.newRuntime(second)) {
                standalone.warm();
                assertEquals(17, standalone.plannedPath()[0].getX(), 1e-9);
                assertEquals(Alliance.NEUTRAL, standalone.runtimeAlliance());
            }
        }
    }

    @SuppressWarnings("unchecked")
    private static Supplier<TempoAuto> runtimeFactory(RouteCommand command) throws Exception {
        var field = RouteCommand.class.getDeclaredField("autoFactory");
        field.setAccessible(true);
        return (Supplier<TempoAuto>) field.get(command);
    }

    @Test
    void mirroringAndNonMirroringRoutesAreIncompatibleFrames() {
        // neutral routes stay fixed while colored routes mirror; which of them meet
        // would differ between runtime alliances.
        Composer sharedFirst = route(wpiPose(3, 0, 0), wpiPose(4, 0, 0));
        Composer sharedSecond = route(wpiPose(4, 0, 0), wpiPose(5, 0, 0));
        assertDoesNotThrow(() -> Setlist.named("same-frame")
            .drive(sharedFirst).drive(sharedSecond).freezeForTesting());

        Composer driverStation = route(wpiPose(6, 0, 0), wpiPose(7, 0, 0));
        Composer noFlip = route(wpiPose(7, 0, 0), wpiPose(8, 0, 0))
            .originAlliance(com.tempo.Alliance.NEUTRAL);
        IllegalArgumentException error = assertThrows(IllegalArgumentException.class,
            () -> Setlist.named("driver-station-vs-none")
                .drive(driverStation).drive(noFlip).freezeForTesting());
        // tests/fixtures/api/setlistMessages.json, freeze.mixedFrames
        assertEquals("[Tempo] the route from (6.00, 0.00) flips with the alliance, and the route"
            + " from (7.00, 0.00) has a neutral origin alliance and never flips; give every route"
            + " of one auto a blue or red origin alliance, or make every one neutral",
            error.getMessage());
    }

    @Test
    void incompatibleFramesAreRejectedAcrossCommandsAndNestedSetlists() {
        Composer first = route(wpiPose(3, 0, 0), wpiPose(4, 0, 0));
        Composer noFlip = route(wpiPose(9, 0, 0), wpiPose(10, 0, 0))
            .originAlliance(com.tempo.Alliance.NEUTRAL);
        assertThrows(IllegalArgumentException.class,
            () -> Setlist.named("opaque then no-flip").drive(first)
                .then(new SetlistTest.CountingCommand(harness.drive)).drive(noFlip)
                .freezeForTesting());
        Composer nestedFirst = route(wpiPose(3, 0, 0), wpiPose(4, 0, 0));
        Composer nestedNoFlip = route(wpiPose(9, 0, 0), wpiPose(10, 0, 0))
            .originAlliance(com.tempo.Alliance.NEUTRAL);
        Setlist inner = Setlist.named("inner").drive(nestedNoFlip);
        assertThrows(IllegalArgumentException.class,
            () -> Setlist.named("nested no-flip").drive(nestedFirst).then(inner)
                .freezeForTesting());
    }

    @Test
    void lateIncompatibleFrameLeavesAllPreparedDefinitionsAuthorable() {
        Composer first = route(wpiPose(0, 0, 0), wpiPose(1, 0, 0));
        Composer second = route(wpiPose(1, 0, 0), wpiPose(2, 0, 0));
        Composer mismatch = route(wpiPose(9, 0, 0), wpiPose(10, 0, 0))
            .originAlliance(com.tempo.Alliance.NEUTRAL);
        Setlist nested = Setlist.named("late-route-nested").drive(first).drive(second);
        Setlist parent = Setlist.named("late-route-mismatch")
            .then(nested).drive(mismatch);

        assertThrows(IllegalArgumentException.class, parent::freezeForTesting);
        assertFalse(first.isFrozen());
        assertFalse(second.isFrozen());
        assertFalse(mismatch.isFrozen());
        assertFalse(nested.isFrozenForTesting());
        assertFalse(parent.isFrozenForTesting());

        assertDoesNotThrow(() -> first.to(new edu.wpi.first.math.geometry.Translation2d(2, 0)));
        assertDoesNotThrow(() -> second.to(new edu.wpi.first.math.geometry.Translation2d(3, 0)));
        assertDoesNotThrow(() -> mismatch.to(new edu.wpi.first.math.geometry.Translation2d(11, 0)));
        assertDoesNotThrow(() -> nested.wait(Seconds.of(0.0)));
        assertDoesNotThrow(() -> parent.wait(Seconds.of(0.0)));
    }

    @Test
    void leadingCommandsAndNestedDefinitionsStillResetOnlyTheFirstComposer() {
        Composer first = route(wpiPose(0, 0, 0), wpiPose(1, 0, 0));
        Composer second = route(wpiPose(1, 0, 0), wpiPose(2, 0, 0));
        Setlist nested = Setlist.named("nested").drive(second);
        Setlist outer = Setlist.named("outer").then(new SetlistTest.CountingCommand())
            .drive(first).then(nested);
        // the first composer honours the authored reset flag: FORCE_RESET here would
        // stomp resetOdometry(false) and overwrite a vision-fused pose. Composers
        // after it do not reset.
        assertEquals(List.of(RouteCommand.ResetPolicy.AUTHORED,
            RouteCommand.ResetPolicy.FORCE_NO_RESET), outer.composerResetPoliciesForTesting());
    }

    @Test
    void theFirstRouteNeverConnectsEvenAfterADriveCommand() {
        Composer first = route(wpiPose(5, 5, 0), wpiPose(6, 5, 0));
        Setlist opaqueFirst = Setlist.named("opaque first")
            .then(new SetlistTest.CountingCommand(harness.drive)).drive(first);
        assertEquals("sequence(command, route)", opaqueFirst.shapeForTesting());
        assertEquals(List.of(RouteCommand.ResetPolicy.AUTHORED),
            opaqueFirst.composerResetPoliciesForTesting());
        Setlist.CompiledRoutes compiled = harness.runSteps(opaqueFirst, 20.0);
        assertFalse(Setlist.connectedForTesting(lifecycle(compiled.routes().get(0))));
        assertEquals(RouteCommand.ResetPolicy.AUTHORED,
            Setlist.routeForTesting(lifecycle(compiled.routes().get(0))).resetPolicy());
    }

    @Test
    void noComposerNeverResetsPose() {
        Setlist nativeOnly = Setlist.named("native-only").then(new SetlistTest.CountingCommand());
        assertTrue(nativeOnly.composerResetPoliciesForTesting().isEmpty());
        assertTrue(harness.resets.isEmpty());
    }

    private static Composer route(Pose2d start, Pose2d end) {
        return Composer.startAt(start).to(end);
    }

    private static double speedOf(ChassisSpeeds speeds) {
        return Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    }

    private void assertReached(Point2d target) {
        assertTrue(distance(harness.pose(), target)
            <= Tempo.config().defaultTranslationToleranceM() + 1e-9,
            "the robot ended at " + harness.pose());
    }

    /**
     * the connecting drive before {@code step}'s route leaves the robot on the route's start
     * within the arrival tolerance, and the route reaches its first target only after that.
     */
    private void assertArrivesAtStartBeforeFirstTarget(int step, Pose2d start,
            Point2d firstTarget, boolean checkHeading) {
        double translationTolM = Tempo.config().defaultTranslationToleranceM();
        double rotationTolRad = Tempo.config().defaultRotationToleranceRad();
        List<SetlistHarness.Tick> ticks = harness.ticks;
        int routeStart = harness.routeStart(step);
        assertTrue(routeStart > 0, "route step " + step + " never ran");
        int connectorStart = -1;
        for (int i = 0; i < ticks.size(); i++) {
            if (ticks.get(i).step() == step) { connectorStart = i; break; }
        }
        Pose2d handoff = ticks.get(routeStart).pose();
        // a drive that flows into its route hands over moving, within the moving handover
        // distance of the start, as a leg flowing into the next one does
        double within = speedOf(ticks.get(routeStart).speeds()) > 1e-9
            ? Math.max(translationTolM, Tempo.config().replanSettings().trackingErrorThresholdM())
            : translationTolM;
        assertTrue(distance(handoff, new Point2d(start.getX(), start.getY())) <= within + 1e-9,
            "route started " + distance(handoff, new Point2d(start.getX(), start.getY()))
                + " m from its authored start");
        assertTrue(!checkHeading
            || Math.abs(Math.atan2(Math.sin(handoff.getRotation().getRadians() - start.getRotation().getRadians()),
                Math.cos(handoff.getRotation().getRadians() - start.getRotation().getRadians()))) <= rotationTolRad + 1e-9,
            "route started at heading " + handoff.getRotation().getRadians());
        for (int i = connectorStart; i < routeStart; i++) {
            assertTrue(distance(ticks.get(i).pose(), firstTarget) > translationTolM,
                "robot reached the first target before the connecting drive finished");
        }
        assertTrue(ticks.subList(routeStart, ticks.size()).stream()
            .anyMatch(tick -> distance(tick.pose(), firstTarget) <= translationTolM)
                || distance(harness.pose(), firstTarget) <= translationTolM,
            "route never reached its first target");
    }

    private static double distance(Pose2d pose, Point2d point) {
        return Math.hypot(pose.getX() - point.xM(), pose.getY() - point.yM());
    }

    private static String captureErr(Runnable body) {
        PrintStream original = System.err;
        ByteArrayOutputStream buffer = new ByteArrayOutputStream();
        System.setErr(new PrintStream(buffer, true, StandardCharsets.UTF_8));
        try {
            body.run();
            // console lines print from the console thread, after the body returns
            com.tempo.internal.TempoConsole.flush();
        } finally {
            System.setErr(original);
        }
        return buffer.toString(StandardCharsets.UTF_8);
    }
}
