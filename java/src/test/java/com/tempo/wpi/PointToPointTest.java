package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import edu.wpi.first.math.geometry.Rotation2d;

import edu.wpi.first.math.geometry.Pose2d;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.ComposerTestAccess;
import com.tempo.FollowerGains;
import com.tempo.PoseSupplier;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TempoAuto;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * point-to-point: {@code Tempo.to(...)} starts a Composer with no start pose, which starts
 * wherever the robot is, in a Setlist and from a teleop binding. Fixed targets are authored blue
 * and mirror once on red; a target a supplier answers is read once as the run starts, in the
 * field frame, and never mirrors. A supplier with no target, or one that throws, fails the drive
 * without throwing on the loop. The cases, the fields and the messages are
 * tests/fixtures/api/pointToPoint.json, which the Python and C++ suites read too.
 */
class PointToPointTest {
    private static final Path FIXTURE = Path.of("../tests/fixtures/api/pointToPoint.json");
    private static final double TOLERANCE_M = 0.06;

    @TempDir Path tempDirectory;
    private JsonObject fixture;
    private SetlistHarness harness;
    private Alliance alliance = Alliance.BLUE;

    @BeforeEach
    void setUp() throws IOException {
        fixture = JsonParser.parseString(Files.readString(FIXTURE)).getAsJsonObject();
        usePack("rotational");
        harness = new SetlistHarness();
    }

    /** configure Tempo on the fixture's pack {@code name}. */
    private void usePack(String name) throws IOException {
        StringBuilder text = new StringBuilder();
        for (JsonElement line : fixture.getAsJsonObject("packs").getAsJsonArray(name)) {
            text.append(line.getAsString()).append('\n');
        }
        Path pack = tempDirectory.resolve(name + ".toml");
        Files.writeString(pack, text.toString());
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), pack);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> alliance);
    }

    @AfterEach
    void tearDown() {
        harness.close();
        Tempo.resetForTesting();
    }

    private static Pose2d pose(JsonArray values) {
        return wpiPose(values.get(0).getAsDouble(), values.get(1).getAsDouble(), values.size() > 2 ? values.get(2).getAsDouble() : 0.0);
    }

    private String message(String key) {
        return fixture.getAsJsonObject("messages").getAsJsonObject(key).get("message").getAsString();
    }

    @Test
    void everyStartCaseDrivesFromTheLivePoseToItsTarget() throws IOException {
        for (JsonElement element : fixture.getAsJsonArray("starts")) {
            JsonObject start = element.getAsJsonObject();
            String name = start.get("name").getAsString();
            usePack(start.get("pack").getAsString());
            alliance = Alliance.valueOf(start.get("alliance").getAsString());
            Pose2d live = pose(start.getAsJsonArray("livePose"));
            harness.place(live);
            harness.resets.clear();
            Composer path;
            int[] readCount = null;
            if (start.has("fixedTarget")) {
                Pose2d authored = pose(start.getAsJsonArray("fixedTarget"));
                path = Tempo.to(authored.getX(), authored.getY());
            } else {
                Pose2d supplied = pose(start.getAsJsonArray("suppliedTarget"));
                int[] reads = {0};
                path = Tempo.to((PoseSupplier) () -> {
                    reads[0]++;
                    return new Pose2d(supplied.getX(), supplied.getY(),
                        edu.wpi.first.math.geometry.Rotation2d.fromRadians(supplied.getRotation().getRadians()));
                });
                readCount = reads;
            }
            Pose2d expected = pose(start.getAsJsonArray("expected"));
            Pose2d[] firstPlanned = new Pose2d[1];
            Command command = path.command();
            assertTrue(harness.run(command, 0, 20.0, () -> {
                TempoAuto runtime = ComposerTestAccess.liveRuntime(path);
                if (firstPlanned[0] == null && runtime != null
                        && runtime.phase() == TempoAuto.Phase.DRIVING) {
                    firstPlanned[0] = runtime.plannedPath()[0];
                }
            }), name + " finishes");
            assertEquals("livePose", start.get("start").getAsString(), name);
            assertNotNull(firstPlanned[0], name + " drives");
            assertEquals(live.getX(), firstPlanned[0].getX(), 1e-6, name + " plans from the live x");
            assertEquals(live.getY(), firstPlanned[0].getY(), 1e-6, name + " plans from the live y");
            assertEquals(List.of(), harness.resets, name + " resets no odometry");
            Pose2d end = harness.pose();
            assertEquals(expected.getX(), end.getX(), TOLERANCE_M, name + " ends at x");
            assertEquals(expected.getY(), end.getY(), TOLERANCE_M, name + " ends at y");
            if (readCount != null) {
                assertEquals(start.get("reads").getAsInt(), readCount[0], name + " reads once");
                double error = end.getRotation().getRadians() - start.get("expectedHeading").getAsDouble();
                assertEquals(0.0, Math.atan2(Math.sin(error), Math.cos(error)), 0.05,
                    name + " heading");
            }
        }
    }

    @Test
    void aHoldingLegHoldsTheHeadingTheRobotStartsWith() {
        harness.place(wpiPose(3.0, 3.0, 1.2));
        Composer path = Tempo.to(6.0, 3.0);
        assertTrue(harness.run(path.command(), 20.0));
        assertEquals(1.2, harness.pose().getRotation().getRadians(), 0.05);
    }

    @Test
    void aPoseTargetArrivesAtItsHeading() {
        harness.place(wpiPose(3.0, 3.0, 0.0));
        PoseSupplier target = () -> new Pose2d(
            6.0, 4.0, edu.wpi.first.math.geometry.Rotation2d.fromRadians(1.0));
        assertTrue(harness.run(Tempo.to(target).command(), 20.0));
        assertEquals(6.0, harness.pose().getX(), TOLERANCE_M);
        assertEquals(4.0, harness.pose().getY(), TOLERANCE_M);
        assertEquals(1.0, harness.pose().getRotation().getRadians(), 0.05);
    }

    @Test
    void resettingOdometryWithNoStartFailsTheFreeze() {
        Composer path = Tempo.to(6.0, 3.0).resetOdometry(true);
        IllegalStateException thrown = assertThrows(IllegalStateException.class,
            () -> Setlist.named("reset").drive(path).freezeForTesting());
        assertEquals(message("resetWithoutStart"), thrown.getMessage());
        assertEquals("state",
            fixture.getAsJsonObject("messages").getAsJsonObject("resetWithoutStart")
                .get("error").getAsString());
    }

    @Test
    void aSuppliedTargetNeedsASupplier() {
        NullPointerException thrown = assertThrows(NullPointerException.class,
            () -> Tempo.to((PoseSupplier) null));
        assertEquals(message("supplierMissing"), thrown.getMessage());
        assertThrows(NullPointerException.class,
            () -> Tempo.to((Supplier<Translation2d>) null));
    }

    /** a command that counts its starts, standing in for a leg's runOnFailure recovery. */
    private static final class Recovery extends Command {
        int starts;
        @Override public void initialize() { starts++; }
        @Override public boolean isFinished() { return true; }
    }

    @Test
    void aSupplierWithNoTargetOrThatThrowsFailsTheDriveWithoutThrowing() {
        for (JsonElement element : fixture.getAsJsonArray("failures")) {
            JsonObject failure = element.getAsJsonObject();
            String name = failure.get("name").getAsString();
            harness.place(wpiPose(3.0, 3.0, 0.0));
            harness.ticks.clear();
            boolean throwsInstead = failure.get("answer").getAsString().equals("throws");
            PoseSupplier supplier = () -> {
                if (throwsInstead) throw new IllegalStateException("no tag in view");
                return null;
            };
            Recovery recovery = new Recovery();
            Command command = Tempo.to(supplier).runOnFailure(recovery).command();
            assertTrue(harness.run(command, 1.0), name + " finishes without throwing");
            assertEquals(failure.get("recovers").getAsBoolean() ? 1 : 0, recovery.starts,
                name + " runs runOnFailure");
            assertEquals(failure.get("drives").getAsBoolean(),
                harness.ticks.stream().anyMatch(tick -> tick.speeds().vxMetersPerSecond != 0.0
                    || tick.speeds().vyMetersPerSecond != 0.0), name + " drives");
            assertEquals(3.0, harness.pose().getX(), 1e-9, name + " stays put");
        }
    }

    @Test
    void aSupplierFailureSaysWhyInTheFixturesWords() {
        double[] out = new double[3];
        String waypoint = String.valueOf(1);
        assertEquals(message("supplierEmpty").replace("{waypoint}", waypoint),
            com.tempo.internal.TargetSupplier.pose(() -> null).read(out, 1));
        String threw = com.tempo.internal.TargetSupplier.point(() -> {
            throw new IllegalStateException("no tag in view");
        }).read(out, 1);
        String[] around = message("supplierThrew").replace("{waypoint}", waypoint).split("\\{error\\}");
        assertTrue(threw.startsWith(around[0]) && threw.endsWith(around[1]), threw);
        assertTrue(threw.contains("no tag in view"), threw);
    }

    /**
     * a warmed route whose robot stands within the arrival tolerance of the warmed start is
     * taken; one whose robot moved is not, and its start holds while the urgent helper builds a
     * runtime from the robot's pose. The urgent helper is held busy across that start, so the
     * build cannot land before the start checks for it, and the hold is seen whatever the host's
     * timing.
     */
    @Test
    void aWarmedRouteIsTakenWithinTheArrivalToleranceAndBuiltOffTheLoopOtherwise()
            throws InterruptedException {
        double[] pose = {3.0, 3.0, 0.0};
        java.util.function.Supplier<Pose2d> getter =
            () -> new Pose2d(pose[0], pose[1],
                edu.wpi.first.math.geometry.Rotation2d.fromRadians(pose[2]));
        Composer path = Tempo.to(6.0, 3.0, edu.wpi.first.math.geometry.Rotation2d.kZero)
            .to(6.0, 7.0);
        for (double moved : new double[] {0.001, 0.5}) {
            pose[0] = 3.0;
            RouteCommand command = new RouteCommand(new edu.wpi.first.wpilibj2.command.Subsystem() { },
                getter, ignored -> { }, ignored -> { },
                () -> com.tempo.internal.ComposerAccess.newRuntime(path),
                RouteCommand.ResetPolicy.AUTHORED, () -> harness.t, harness.scheduler.neutral())
                .startsAtLivePose(true).waitsForBuildsForTesting(false);
            command.warmup();
            command.settleWarmupForTesting();
            TempoAuto warmed = command.warmedAutoForTesting();
            assertNotNull(warmed, "the warm-up built a runtime");
            pose[0] += moved;
            if (moved < 0.01) {
                command.initialize(0.0);
                assertFalse(command.startPendingForTesting(), "a warmed start within tolerance runs");
                assertTrue(command.auto() == warmed, "the warmed runtime is taken");
                command.end(true);
                continue;
            }
            java.util.concurrent.CountDownLatch busy = new java.util.concurrent.CountDownLatch(1);
            java.util.concurrent.CountDownLatch release =
                new java.util.concurrent.CountDownLatch(1);
            com.tempo.internal.Background.submitUrgent(() -> {
                busy.countDown();
                try {
                    release.await(10, java.util.concurrent.TimeUnit.SECONDS);
                } catch (InterruptedException interrupted) {
                    Thread.currentThread().interrupt();
                }
                return null;
            });
            assertTrue(busy.await(10, java.util.concurrent.TimeUnit.SECONDS));
            RouteBuild build;
            try {
                command.initialize(0.0);
                assertTrue(command.startPendingForTesting(),
                    "a robot that moved holds while its runtime builds off the loop");
                assertTrue(command.auto() == null, "a start that moved took the warmed runtime");
                build = command.buildForTesting();
                assertNotNull(build, "a start that moved asked for no build");
                assertFalse(build.landed(), "the build landed behind a busy urgent helper");
            } finally {
                release.countDown();
            }
            long deadline = System.nanoTime() + 10_000_000_000L;
            while (command.startPendingForTesting() && System.nanoTime() < deadline) {
                command.execute();
            }
            assertFalse(command.startPendingForTesting(), "the run never started");
            assertTrue(command.auto() != warmed, "the moved robot's run drove the warmed runtime");
            assertEquals("TempoUrgent", build.ranOnForTesting().getName(),
                "the start's runtime was not built on the urgent helper");
            command.end(true);
        }
    }

    @Test
    void aSuppliedPointNamesNoHeading() {
        harness.place(wpiPose(3.0, 3.0, 0.7));
        Composer path = Tempo.to(() -> new Translation2d(6.0, 4.0));
        assertTrue(harness.run(path.command(), 20.0));
        assertEquals(6.0, harness.pose().getX(), TOLERANCE_M);
        assertEquals(4.0, harness.pose().getY(), TOLERANCE_M);
    }

    @Test
    void aSupplierIsReadAgainAsEachRunStarts() {
        harness.place(wpiPose(3.0, 3.0, 0.0));
        double[] target = {7.0, 3.0};
        int[] reads = {0};
        Command command = Tempo.to(() -> {
            reads[0]++;
            return new Translation2d(target[0], target[1]);
        }).command();
        assertTrue(harness.run(command, 20.0));
        assertEquals(7.0, harness.pose().getX(), TOLERANCE_M);
        target[1] = 6.0;
        assertTrue(harness.run(command, 20.0));
        assertEquals(6.0, harness.pose().getY(), TOLERANCE_M);
        assertEquals(2, reads[0], "once a run");
    }

    @Test
    void aTeleopBindingRunsWhileHeldAndStartsAgainFromWhereTheRobotIs() {
        // whileTrue: the command starts as the button is pressed and is cancelled as it is
        // released; a press again starts a fresh run from the robot's pose then
        harness.place(wpiPose(3.0, 3.0, 0.0));
        Composer path = Tempo.to(9.0, 3.0);
        Command assist = path.command();
        double releaseAt = harness.t + 0.8;
        assertTrue(harness.race(assist, () -> harness.t >= releaseAt, 5.0));
        Pose2d released = harness.pose();
        assertTrue(released.getX() > 3.2, "the robot moved while the button was held");
        assertTrue(released.getX() < 8.5, "the release ended the drive short of the target");
        assertEquals(0.0, harness.speeds().vxMetersPerSecond, 1e-9, "the release stops the robot");
        for (int i = 0; i < 25; i++) {
            harness.advance();
        }
        Pose2d pressedAgain = harness.pose();
        Pose2d[] firstPlanned = new Pose2d[1];
        assertTrue(harness.run(assist, 0, 20.0, () -> {
            TempoAuto runtime = ComposerTestAccess.liveRuntime(path);
            if (firstPlanned[0] == null && runtime != null
                    && runtime.phase() == TempoAuto.Phase.DRIVING) {
                firstPlanned[0] = runtime.plannedPath()[0];
            }
        }));
        assertNotNull(firstPlanned[0]);
        assertEquals(pressedAgain.getX(), firstPlanned[0].getX(), 1e-6);
        assertEquals(9.0, harness.pose().getX(), TOLERANCE_M);
        assertEquals(3.0, harness.pose().getY(), TOLERANCE_M);
    }

    @Test
    void aSetlistNeverDrivesToAStartlessRoute() {
        for (JsonElement element : fixture.getAsJsonArray("joins")) {
            JsonObject join = element.getAsJsonObject();
            String name = join.get("name").getAsString();
            double gap = join.get("gapM").getAsDouble();
            harness.ticks.clear();
            Composer first = Composer.startAt(wpiPose(2.0, 2.0, 0.0)).resetOdometry(true)
                .to(5.0, 2.0);
            Composer then = Tempo.to(5.0 + gap, 6.0);
            Setlist auto = Setlist.named("join " + gap).drive(first).drive(then);
            harness.runSteps(auto, 20.0);
            boolean connected = harness.ticks.stream().anyMatch(SetlistHarness.Tick::connecting);
            assertEquals(join.get("connects").getAsBoolean(), connected, name);
            assertEquals(5.0 + gap, harness.pose().getX(), TOLERANCE_M, name);
            assertEquals(6.0, harness.pose().getY(), TOLERANCE_M, name);
        }
    }

    @Test
    void aStartlessRouteIsNamedByWhereTheRobotIsInSetlistMessages() {
        Composer path = Tempo.to(5.0, 2.0);
        IllegalArgumentException thrown = assertThrows(IllegalArgumentException.class,
            () -> Setlist.named("at").drive(path).at(2).runAfter(() -> { }).freezeForTesting());
        assertTrue(thrown.getMessage().contains(fixture.get("routeName").getAsString()),
            thrown.getMessage());
    }

    @Test
    void aWarmUpPlansTheLaterLegsAndARobotThatMovedStartsWhereItIs() throws InterruptedException {
        harness.place(wpiPose(3.0, 3.0, 0.0));
        Composer path = Tempo.to(6.0, 3.0, edu.wpi.first.math.geometry.Rotation2d.kZero).to(6.0, 7.0);
        Command command = path.command();
        Warmable warmable = (Warmable) command;
        WarmProgress progress = WarmProgress.NOT_WARMED;
        for (int i = 0; i < 200 && !progress.ready(); i++) {
            warmable.warmup();
            progress = warmable.warmProgress();
            Thread.sleep(10);
        }
        assertTrue(progress.ready(), "the warm-up finishes: " + progress);
        assertEquals(1, progress.plansAsked(), "the later leg alone is planned ahead");
        // the robot is pushed before the auto starts
        harness.place(wpiPose(4.0, 2.0, 0.0));
        Pose2d[] firstPlanned = new Pose2d[1];
        assertTrue(harness.run(command, 0, 20.0, () -> {
            TempoAuto runtime = ComposerTestAccess.liveRuntime(path);
            if (firstPlanned[0] == null && runtime != null
                    && runtime.phase() == TempoAuto.Phase.DRIVING) {
                firstPlanned[0] = runtime.plannedPath()[0];
            }
        }));
        assertEquals(4.0, firstPlanned[0].getX(), 1e-6);
        assertEquals(2.0, firstPlanned[0].getY(), 1e-6);
        assertEquals(6.0, harness.pose().getX(), TOLERANCE_M);
        assertEquals(7.0, harness.pose().getY(), TOLERANCE_M);
    }

    @Test
    void aSimulationStartsAStartlessRouteWhereItIsTold() {
        Composer path = Tempo.to(6.0, 3.0);
        com.tempo.sim.SimRun run = com.tempo.sim.SimRun.of(path)
            .startingAt(wpiPose(3.0, 4.0, 0.0)).go();
        assertEquals(6.0, run.finalPose().getX(), TOLERANCE_M);
        assertEquals(3.0, run.finalPose().getY(), TOLERANCE_M);
        assertThrows(IllegalStateException.class,
            () -> com.tempo.sim.SimRun.of(Tempo.to(6.0, 3.0)).go());
    }

    @Test
    void aRouteIsComparedByContentWithoutReadingItsSupplier() {
        int[] reads = {0};
        Supplier<Translation2d> one = () -> { reads[0]++; return new Translation2d(5.0, 2.0); };
        Supplier<Translation2d> other = () -> { reads[0]++; return new Translation2d(5.0, 2.0); };
        String first = com.tempo.internal.ComposerAccess.fingerprint(
            Tempo.to(one));
        assertEquals(first, com.tempo.internal.ComposerAccess.fingerprint(
            Tempo.to(one)));
        assertFalse(first.equals(com.tempo.internal.ComposerAccess.fingerprint(
            Tempo.to(other))), "another supplier is another route");
        assertEquals(0, reads[0], "comparing reads no supplier");
    }

    @Test
    void theRouteHasNoStartUntilItRuns() {
        Composer path = Tempo.to(5.0, 2.0);
        assertFalse(ComposerTestAccess.segments(path).isEmpty());
        assertTrue(Double.isNaN(ComposerTestAccess.segments(path).get(0).startHeadingRad()));
    }
}
