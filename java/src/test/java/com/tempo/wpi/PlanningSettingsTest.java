package com.tempo.wpi;

import com.tempo.config.ModuleConfigs;
import com.tempo.config.ReplanningConfigs;
import com.tempo.config.PlanningConfigs;
import com.tempo.config.LimitsConfigs;
import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import com.tempo.internal.CoreSpeeds;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import static edu.wpi.first.units.Units.Kilograms;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.Alliance;
import com.tempo.Arrival;
import com.tempo.Auto;
import com.tempo.Composer;
import com.tempo.Tempo;
import com.tempo.TempoAuto;
import com.tempo.TempoAutos;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.AutoCoordination;
import com.tempo.internal.AutoRegistry;
import com.tempo.internal.Background;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.PlanningSettings;
import com.tempo.internal.TestPlanGate;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj2.command.Command;
import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * the robot-wide planning settings ({@code PlanningConfigs}) with the decisions of
 * {@code tests/fixtures/api/planningSettings.json}: where plans and builds run, whether a
 * disabled robot builds and warms its autos, and how far ahead a route plans. The suite runs
 * with {@code TEMPO_PLANNING_MODE=replay}, so an unstated setting replays and a stated one
 * shows it wins.
 */
class PlanningSettingsTest {
    private static final double DT = 0.02;
    private static final JsonObject FIXTURE = fixture();

    @TempDir Path scratch;
    private Path pack;
    private SetlistHarness harness;
    private boolean disabled = true;

    private static JsonObject fixture() {
        Path path = Path.of(System.getProperty("user.dir")).resolve("..")
            .resolve("tests/fixtures/api/planningSettings.json");
        try {
            return JsonParser.parseString(Files.readString(path)).getAsJsonObject();
        } catch (java.io.IOException error) {
            throw new AssertionError(error);
        }
    }

    private static String message(String name) {
        return FIXTURE.getAsJsonObject("messages").get(name).getAsString();
    }

    private static Boolean nullableBoolean(JsonElement element) {
        return element.isJsonNull() ? null : element.getAsBoolean();
    }

    private static String nullableString(JsonElement element) {
        return element.isJsonNull() ? null : element.getAsString();
    }

    @BeforeEach
    void setUp() throws Exception {
        pack = scratch.resolve("pack.toml");
        Files.writeString(pack, """
            [meta]
            name = "PlanningSettings"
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
            """);
        configure(new PlanningConfigs());
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        harness = new SetlistHarness();
        AutoRegistry.setDisabledForTesting(() -> disabled);
    }

    @AfterEach
    void tearDown() {
        harness.close();
        Setlist.resetForTesting();
        Tempo.resetForTesting();
    }

    private static TestConfigs.Part swerve() {
        return c -> c.withModule(new ModuleConfigs().wheelRadius(0.0508).topSpeed(4.5).cof(1.1).motor(edu.wpi.first.math.system.plant.DCMotor.getKrakenX60Foc(1)).ratio(6.75).statorCurrentLimit(60.0).motorCount(1)).withMass(Kilograms.of(55)).withModuleOffsets(new Translation2d(0.3, 0.3), new Translation2d(0.3, -0.3), new Translation2d(-0.3, 0.3), new Translation2d(-0.3, -0.3));
    }

    private static TempoConfig config() {
        return TestConfigs.assemble(swerve(), c -> c.withFootprint(RobotFootprint.circle(0.2)),
            c -> c.withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults())));
    }

    private static TempoConfig config(PlanningConfigs planning) {
        return config().withPlanning(planning);
    }

    private void configure() {
        Tempo.configureForTesting(config(), pack);
    }

    private void configure(PlanningConfigs planning) {
        Tempo.configureForTesting(config(planning), pack);
    }

    private void configure(PlanningConfigs planning, ReplanningConfigs replanning) {
        Tempo.configureForTesting(config(planning).withReplanning(replanning), pack);
    }

    private static Composer straight() {
        return Composer.startAt(wpiPose(2, 2, 0)).originAlliance(Alliance.BLUE)
            .resetOdometry(true).to(6.0, 2.0);
    }

    private static Composer twoLegs() {
        return Composer.startAt(wpiPose(2, 2, 0)).originAlliance(Alliance.BLUE)
            .resetOdometry(true).arrival(Arrival.STOP).to(6.0, 2.0).to(6.0, 5.0);
    }

    /** the route {@code auto}'s core runtime is built from, its planning keys included. */
    private static JsonObject plannedRoute(TempoAuto auto) throws Exception {
        auto.coordination().runtimeStartPose();
        java.lang.reflect.Method planned = TempoAuto.class.getDeclaredMethod("plannedRouteJson");
        planned.setAccessible(true);
        return JsonParser.parseString((String) planned.invoke(auto)).getAsJsonObject()
            .getAsJsonObject("config");
    }

    private static String stamp(TempoAuto auto) throws Exception {
        JsonElement mode = plannedRoute(auto).get("planningMode");
        return mode == null ? null : mode.getAsString();
    }

    private RouteCommand command(java.util.function.Supplier<TempoAuto> factory) {
        return new RouteCommand(harness.drive,
            () -> harness.pose(),
            reset -> harness.place(reset), harness::command,
            factory, RouteCommand.ResetPolicy.AUTHORED, () -> harness.t, harness.scheduler.neutral());
    }

    private static String captureErr(Runnable body) {
        PrintStream original = System.err;
        ByteArrayOutputStream buffer = new ByteArrayOutputStream();
        System.setErr(new PrintStream(buffer, true, StandardCharsets.UTF_8));
        try {
            body.run();
        } finally {
            System.setErr(original);
        }
        return buffer.toString(StandardCharsets.UTF_8);
    }

    @Test
    void everyBindingDecidesThePlanningModeAsTheFixtureDoes() {
        assertEquals(message("backgroundOff"), PlanningSettings.BACKGROUND_OFF);
        assertEquals(message("replayActive"), PlanningSettings.REPLAY_ACTIVE);
        assertEquals(message("environmentIgnored"), PlanningSettings.ENVIRONMENT_IGNORED);
        for (JsonElement element : FIXTURE.getAsJsonArray("planningMode")) {
            JsonObject row = element.getAsJsonObject();
            PlanningSettings.Decision decision = PlanningSettings.decide(
                nullableBoolean(row.get("inBackground")),
                row.get("environmentReplays").getAsBoolean(),
                row.get("realRobot").getAsBoolean());
            String name = nullableString(row.get("message"));
            assertEquals(nullableString(row.get("stamp")), decision.stamp(), row.toString());
            assertEquals(row.get("loopWaits").getAsBoolean(), decision.loopWaits(),
                row.toString());
            assertEquals(name == null ? null : message(name), decision.message(),
                row.toString());
        }
    }

    @Test
    void aConfigWithoutThePartPlansAsTheStandardOne() {
        JsonObject defaults = FIXTURE.getAsJsonObject("defaults");
        TempoConfig omitted = config();
        TempoConfig standard = config(new PlanningConfigs());
        for (TempoConfig built : List.of(omitted, standard)) {
            assertTrue(built.backgroundPlanning().isEmpty(), "an unstated setting was stated");
            assertEquals(defaults.get("warmWhileDisabled").getAsBoolean(),
                built.warmWhileDisabled());
            assertEquals(defaults.get("preplanAhead").getAsInt(), built.preplanAhead());
        }
        // unstated, a robot plans on the helper threads.
        assertEquals(defaults.get("inBackground").getAsBoolean(),
            !PlanningSettings.decide(null, false, true).loopWaits());
        TempoConfig stated = config(new PlanningConfigs().inBackground(false)
            .warmWhileDisabled(false).preplanAhead(5));
        assertEquals(java.util.Optional.of(false), stated.backgroundPlanning());
        assertFalse(stated.warmWhileDisabled());
        assertEquals(5, stated.preplanAhead());
        IllegalArgumentException negative = assertThrows(IllegalArgumentException.class,
            () -> new PlanningConfigs().preplanAhead(-1));
        assertEquals(message("negativePreplanAhead").replace("{units}", "-1"),
            negative.getMessage());
        assertEquals(1, config(new PlanningConfigs().preplanAhead(5))
            .withPlanning(new PlanningConfigs().preplanAhead(1)).preplanAhead(),
            "the last planning settings stand");
    }

    /**
     * the suite's environment asks for replay: unstated, a route replays and the loop waits; a
     * stated setting wins over the environment either way.
     */
    @Test
    void aStatedSettingWinsOverTheEnvironment() throws Exception {
        assertEquals("replay", System.getenv("TEMPO_PLANNING_MODE"),
            "the suite runs in the replay planning mode");
        Background.loopWaitsForTesting(null);
        configure();
        TempoAuto unstated = ComposerAccess.newRuntime(straight());
        assertNull(stamp(unstated), "an unstated setting named a mode");
        assertTrue(Background.loopWaits());
        unstated.close();

        configure(new PlanningConfigs().inBackground(true));
        TempoAuto background = ComposerAccess.newRuntime(straight());
        assertEquals("robot", stamp(background));
        assertFalse(Background.loopWaits(), "the environment overrode a stated setting");
        background.close();

        configure(new PlanningConfigs().inBackground(false));
        TempoAuto onLoop = ComposerAccess.newRuntime(straight());
        assertEquals("replay", stamp(onLoop));
        assertTrue(Background.loopWaits());
        onLoop.close();
    }

    /** the line a config that turns background planning off prints, once. */
    @Test
    void backgroundOffSaysSoOnce() throws Exception {
        java.lang.reflect.Field said =
            Class.forName("com.tempo.PlanningModes").getDeclaredField("BACKGROUND_OFF_SAID");
        said.setAccessible(true);
        ((java.util.concurrent.atomic.AtomicBoolean) said.get(null)).set(false);
        configure(new PlanningConfigs().inBackground(false));
        String printed = captureErr(() -> {
            for (int i = 0; i < 2; i++) {
                TempoAuto auto = ComposerAccess.newRuntime(straight());
                auto.coordination().runtimeStartPose();
                auto.close();
            }
        });
        assertEquals(1, printed.split(java.util.regex.Pattern.quote(message("backgroundOff")),
            -1).length - 1, printed);
    }

    /**
     * with background planning off, a start builds its runtime on the loop that starts it and
     * drives at once; with it on, the start holds at rest while a helper builds.
     */
    @Test
    void backgroundOffBuildsTheStartOnTheLoop() throws Exception {
        Background.loopWaitsForTesting(null);
        configure(new PlanningConfigs().inBackground(false));
        Composer route = straight();
        harness.place(wpiPose(2, 2, 0));
        RouteCommand onLoop = command(() -> ComposerAccess.newRuntime(route));
        onLoop.initialize(harness.t);
        assertFalse(onLoop.startPendingForTesting(), "the start waited for a helper");
        assertNotNull(onLoop.auto(), "the start built nothing on the loop");
        assertEquals("replay", stamp(onLoop.auto()));
        onLoop.end(true);

        configure(new PlanningConfigs().inBackground(true));
        CountDownLatch gate = new CountDownLatch(1);
        RouteCommand background = command(() -> {
            try {
                gate.await(10, TimeUnit.SECONDS);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
            }
            return ComposerAccess.newRuntime(route);
        });
        background.initialize(harness.t);
        assertTrue(background.startPendingForTesting(), "the loop built the start's runtime");
        gate.countDown();
        long deadline = System.nanoTime() + 10_000_000_000L;
        while (background.startPendingForTesting() && System.nanoTime() < deadline) {
            background.execute();
        }
        assertFalse(background.startPendingForTesting(), "the start never ran");
        assertEquals("robot", stamp(background.auto()));
        background.end(true);
    }

    /**
     * the commanded speeds of every driving tick of {@code route}, warmed first and ticked from
     * where the robot was commanded to go. A plan a worker makes lands before the tick after
     * the one that asked for it when {@code landEachPlan}.
     */
    private static List<CoreSpeeds> drivingCommands(Composer route, boolean landEachPlan)
            throws Exception {
        TempoAuto auto = ComposerAccess.newRuntime(route);
        AutoCoordination coordination = auto.coordination();
        List<CoreSpeeds> commands = new ArrayList<>();
        CorePose pose = coordination.runtimeStartPose();
        double t = 0.0;
        if (landEachPlan) {
            TestPlanGate.close();
        }
        try {
            // the first leg's plan is made before the first tick, as a disabled robot warms it.
            java.lang.reflect.Method progress =
                TempoAuto.class.getDeclaredMethod("warmProgress", int[].class);
            progress.setAccessible(true);
            int[] landed = new int[2];
            for (int i = 0; i < 1000; i++) {
                auto.warm();
                if (landEachPlan && TestPlanGate.held() > 0) {
                    assertTrue(TestPlanGate.release(), "a held plan did not land");
                    TestPlanGate.close();
                }
                if ((boolean) progress.invoke(auto, (Object) landed) && landed[1] > 0
                        && landed[0] >= landed[1]) {
                    break;
                }
                Thread.sleep(1);
            }
            assertTrue(landed[1] > 0 && landed[0] >= landed[1], "the warm-up never landed");
            while (t <= 30.0 && !auto.isComplete(t)) {
                CoreSpeeds cmd = auto.coordination().tick(pose, t);
                TempoAuto.Phase phase = auto.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING
                        || phase == TempoAuto.Phase.POST_BLOCKING) {
                    commands(coordination.drainPendingBlockingCommands());
                    coordination.notifyBlockingDone(t);
                } else if (phase == TempoAuto.Phase.DRIVING) {
                    commands.add(cmd);
                }
                commands(coordination.drainPendingScheduleCommands());
                if (landEachPlan && TestPlanGate.held() > 0) {
                    assertTrue(TestPlanGate.release(), "a held plan did not land");
                    TestPlanGate.close();
                }
                double cos = Math.cos(pose.headingRad());
                double sin = Math.sin(pose.headingRad());
                pose = new CorePose(
                    pose.xM() + (cmd.vxMps() * cos - cmd.vyMps() * sin) * DT,
                    pose.yM() + (cmd.vxMps() * sin + cmd.vyMps() * cos) * DT,
                    pose.headingRad() + cmd.omegaRadPs() * DT);
                t += DT;
            }
            assertTrue(auto.isComplete(t), "the route never finished");
            return commands;
        } finally {
            if (landEachPlan) {
                TestPlanGate.remove();
            }
            auto.close();
        }
    }

    /** where plans run never changes them: the driving ticks command the same speeds. */
    @Test
    void backgroundOffDrivesTheSamePlans() throws Exception {
        configure(new PlanningConfigs().inBackground(true),
            ReplanningConfigs.off());
        List<CoreSpeeds> background = drivingCommands(twoLegs(), true);
        configure(new PlanningConfigs().inBackground(false),
            ReplanningConfigs.off());
        List<CoreSpeeds> onLoop = drivingCommands(twoLegs(), false);
        assertTrue(onLoop.size() > 50, "the route drove " + onLoop.size() + " ticks");
        assertEquals(background, onLoop);
    }

    /**
     * with warming while disabled off, configuring builds no registered auto ahead and a
     * disabled loop warms no pick; a warm-up robot code asks for still warms. On, both happen.
     */
    @Test
    void warmWhileDisabledDecidesTheBuildAheadAndThePickWarm() throws Exception {
        for (JsonElement element : FIXTURE.getAsJsonArray("warmWhileDisabled")) {
            JsonObject row = element.getAsJsonObject();
            boolean warm = row.get("warmWhileDisabled").getAsBoolean();
            configure(new PlanningConfigs().inBackground(true)
                .warmWhileDisabled(warm));
            Setlist registered = Setlist.named("Registered " + warm).drive(straight());
            registered.command();
            AutoRegistry.prebuildAll();
            RouteCommand route = Setlist.rootRoutesForTesting(lifecycle(
                exported(registered.rootForTesting(false)))).get(0);
            assertEquals(row.get("configureBuilds").getAsBoolean(),
                route.buildForTesting() != null, row.toString());

            Setlist.configure(() -> harness.pose(),
                reset -> harness.place(reset), harness::command);
            Setlist picked = Setlist.named("Picked " + warm).drive(twoLegs());
            SendableChooser<Auto> chooser = TempoAutos.chooser();
            ChooserPicks.pick(chooser, "Picked " + warm);
            Command root = exported(picked.rootForTesting(true));
            for (long until = System.nanoTime() + 10_000_000_000L;
                    !((Warmable) root).warmProgress().ready() && System.nanoTime() < until; ) {
                Tempo.update();
                Thread.sleep(2);
            }
            boolean warms = row.get("disabledLoopWarms").getAsBoolean();
            assertEquals(warms, ((Warmable) root).warmProgress().ready(), row.toString());
            assertEquals(warms ? picked : null, AutoRegistry.pinnedForTesting(),
                row.toString());
            assertSame(picked, TempoAutos.selected(), "the pick was not recorded");
            if (!warms) {
                assertEquals(0, ((Warmable) root).warmProgress().plansAsked(),
                    "a disabled loop asked for plans");
                // a warm-up robot code asks for still runs.
                for (long until = System.nanoTime() + 10_000_000_000L;
                        !((Warmable) root).warmProgress().ready() && System.nanoTime() < until; ) {
                    ((Warmable) root).warmup();
                    Thread.sleep(2);
                }
                assertTrue(((Warmable) root).warmProgress().ready(),
                    "a warm-up robot code asked for did not warm");
            }

            // a prePlan supplier's pick warms whatever the setting says.
            Setlist explicit = Setlist.named("Explicit " + warm).drive(twoLegs());
            TempoAutos.prePlan(() -> explicit);
            Command explicitRoot = exported(explicit.rootForTesting(true));
            for (long until = System.nanoTime() + 10_000_000_000L;
                    !((Warmable) explicitRoot).warmProgress().ready()
                        && System.nanoTime() < until; ) {
                Tempo.update();
                Thread.sleep(2);
            }
            boolean prePlanWarms = row.get("prePlanWarms").getAsBoolean();
            assertEquals(prePlanWarms, ((Warmable) explicitRoot).warmProgress().ready(),
                row.toString());
            assertEquals(prePlanWarms ? explicit : null, AutoRegistry.pinnedForTesting(),
                row.toString());
            // a chooser picked on afterwards follows the setting again.
            ChooserPicks.pick(chooser, "Registered " + warm);
            Tempo.update();
            assertEquals(warms ? registered : null, AutoRegistry.pinnedForTesting(),
                row.toString());
            harness.close();
            Setlist.resetForTesting();
            Tempo.resetForTesting();
            com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
            harness = new SetlistHarness();
            AutoRegistry.setDisabledForTesting(() -> disabled);
        }
    }

    /** with warming while disabled off, a disabled loop freezes no auto ahead of its pick. */
    @Test
    void warmWhileDisabledOffTakesNoStepAhead() {
        configure(new PlanningConfigs().warmWhileDisabled(false));
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        AutoRegistry.setHelpersIdleForTesting(() -> true);
        Setlist.configure(() -> harness.pose(), reset -> harness.place(reset), harness::command);
        Setlist left = Setlist.named("Left").drive(twoLegs());
        Setlist middle = Setlist.named("Middle").drive(twoLegs());
        Composer right = Composer.named("Right").startAt(wpiPose(2, 8, 0))
            .originAlliance(Alliance.BLUE).resetOdometry(true).to(6.0, 8.0);
        TempoAutos.prePlan(() -> left);
        for (int i = 0; i < 6; i++) Tempo.update();
        assertTrue(left.isFrozenForTesting(), "a prePlan supplier warms its pick whatever the setting");
        assertFalse(middle.isFrozenForTesting() || right.isFrozen());
    }

    /**
     * a runtime built ahead under one stated background setting is not adopted by a start under
     * the other, whose planning mode differs; its start builds a runtime of its own.
     */
    @Test
    void aRuntimeBuiltUnderTheOtherSettingIsNotAdopted() {
        TempoConfig background = config(new PlanningConfigs().inBackground(true));
        TempoConfig onLoop = config(new PlanningConfigs().inBackground(false));
        assertFalse(com.tempo.internal.LiveConfig.samePlanning(background, onLoop));
        assertFalse(com.tempo.internal.LiveConfig.sameRouteInputs(background, config()));
        assertTrue(com.tempo.internal.LiveConfig.sameRouteInputs(onLoop,
            config(new PlanningConfigs().inBackground(false))));

        com.tempo.GamePack loaded;
        try {
            loaded = com.tempo.GamePack.load(pack);
        } catch (java.io.IOException error) {
            throw new AssertionError(error);
        }
        Tempo.configure(TestConfigs.assemble(swerve(), c -> c.withFootprint(RobotFootprint.circle(0.2)), c -> c.withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults())), c -> c.withPlanning(new PlanningConfigs().inBackground(true)), c -> c.withGamePack(loaded)));
        Setlist setlist = Setlist.named("Adopted").drive(straight());
        setlist.command();
        Command root = exported(setlist.rootForTesting(false));
        RouteCommand route = Setlist.rootRoutesForTesting(lifecycle(root)).get(0);
        route.settleWarmupForTesting();
        TempoAuto prebuilt = route.warmedAutoForTesting();
        assertNotNull(prebuilt, "nothing was built ahead");

        Tempo.configure(TestConfigs.assemble(swerve(), c -> c.withFootprint(RobotFootprint.circle(0.2)), c -> c.withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults())), c -> c.withPlanning(new PlanningConfigs().inBackground(false)), c -> c.withGamePack(loaded)));
        harness.place(wpiPose(2, 2, 0));
        root.initialize();
        assertNotNull(route.auto(), "the start built nothing on the loop");
        assertFalse(prebuilt == route.auto(),
            "a runtime built under the other setting was adopted");
        root.end(true);
    }

    @Test
    void theStatedValuesDecideAdoptionInEveryBinding() {
        for (JsonElement element : FIXTURE.getAsJsonArray("adoption")) {
            JsonObject row = element.getAsJsonObject();
            assertEquals(row.get("adopts").getAsBoolean(), PlanningSettings.adopts(
                nullableBoolean(row.get("builtUnder")), nullableBoolean(row.get("startsUnder"))),
                row.toString());
        }
    }

    /**
     * with background planning off, one warm-up call builds the route and plans it on the
     * calling loop; with it on, the call returns while a helper builds.
     */
    @Test
    void backgroundOffWarmsOnTheLoopThatAsks() throws Exception {
        for (boolean background : List.of(false, true)) {
            Background.loopWaitsForTesting(null);
            configure(new PlanningConfigs().inBackground(background)
                .warmWhileDisabled(false));
            Setlist setlist = Setlist.named("Warmed " + background).drive(straight());
            Command root = exported(setlist.rootForTesting(false));
            CountDownLatch release = new CountDownLatch(1);
            CountDownLatch busy = new CountDownLatch(1);
            // the background helper is held, so a build left to it cannot land early.
            Background.submit(() -> {
                busy.countDown();
                try {
                    release.await(10, TimeUnit.SECONDS);
                } catch (InterruptedException interrupted) {
                    Thread.currentThread().interrupt();
                }
                return null;
            });
            assertTrue(busy.await(10, TimeUnit.SECONDS));
            try {
                ((Warmable) root).warmup();
                RouteCommand route = Setlist.rootRoutesForTesting(lifecycle(root)).get(0);
                if (background) {
                    assertFalse(((Warmable) root).warmProgress().ready(),
                        "the warm-up waited for a helper");
                    assertNotNull(route.buildForTesting(), "nothing was left to a helper");
                } else {
                    assertTrue(((Warmable) root).warmProgress().ready(),
                        "the warm-up left its build or plan to a helper");
                    assertNull(route.buildForTesting(), "a build is still in flight");
                }
            } finally {
                release.countDown();
            }
        }
    }

    /**
     * on a real robot an unstated setting and a stated true both name the robot mode, and a
     * runtime built under one is still not adopted under the other, as in every binding.
     */
    @Test
    void anUnstatedRuntimeIsNotAdoptedUnderAStatedOneOnARobot() throws Exception {
        java.lang.reflect.Field real =
            Class.forName("com.tempo.PlanningModes").getDeclaredField("real");
        real.setAccessible(true);
        Object was = real.get(null);
        real.set(null, Boolean.TRUE);
        Background.loopWaitsForTesting(false);
        try {
            com.tempo.GamePack loaded = com.tempo.GamePack.load(pack);
            Tempo.configure(TestConfigs.assemble(swerve(), c -> c.withFootprint(RobotFootprint.circle(0.2)), c -> c.withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults())), c -> c.withGamePack(loaded)));
            Setlist setlist = Setlist.named("Robot").drive(straight());
            setlist.command();
            Command root = exported(setlist.rootForTesting(false));
            RouteCommand route = Setlist.rootRoutesForTesting(lifecycle(root)).get(0);
            route.settleWarmupForTesting();
            TempoAuto prebuilt = route.warmedAutoForTesting();
            assertNotNull(prebuilt, "nothing was built ahead");
            assertEquals("robot", stamp(prebuilt));
            Tempo.configure(TestConfigs.assemble(swerve(), c -> c.withFootprint(RobotFootprint.circle(0.2)), c -> c.withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults())), c -> c.withPlanning(new PlanningConfigs().inBackground(true)), c -> c.withGamePack(loaded)));
            harness.place(wpiPose(2, 2, 0));
            root.initialize();
            long deadline = System.nanoTime() + 10_000_000_000L;
            while (route.auto() == null && System.nanoTime() < deadline) {
                root.execute();
            }
            assertNotNull(route.auto(), "the start never ran");
            assertFalse(prebuilt == route.auto(),
                "a runtime built under an unstated setting was adopted under a stated one");
            root.end(true);
        } finally {
            real.set(null, was);
        }
    }

    /** the config.preplanAhead a route is serialized with. */
    private static int serializedPreplanAhead(TempoAuto auto) throws Exception {
        int units = plannedRoute(auto).get("preplanAhead").getAsInt();
        auto.close();
        return units;
    }

    @Test
    void preplanAheadReachesEveryRouteThatStatesNone() throws Exception {
        for (JsonElement element : FIXTURE.getAsJsonArray("preplanAhead")) {
            JsonObject row = element.getAsJsonObject();
            if (row.get("stated").isJsonNull()) {
                configure();
            } else {
                configure(new PlanningConfigs()
                    .preplanAhead(row.get("stated").getAsInt()));
            }
            Composer route = twoLegs();
            if (!row.get("composer").isJsonNull()) {
                route.preplanAhead(row.get("composer").getAsInt());
            }
            assertEquals(row.get("routePreplanAhead").getAsInt(),
                serializedPreplanAhead(ComposerAccess.newRuntime(route)), row.toString());
        }
    }

    /**
     * whether a driving tick of {@code route} ever reads a look-ahead plan. Each plan a worker
     * makes waits in the core's test gate and lands before the tick after the one that asked
     * for it, so a look-ahead asked for while a leg drives is read on that leg's next tick
     * however busy the workers are.
     */
    private static boolean plansAhead(Composer route) {
        TempoAuto auto = ComposerAccess.newRuntime(route);
        AutoCoordination coordination = auto.coordination();
        CorePose pose = coordination.runtimeStartPose();
        boolean ahead = false;
        double t = 0.0;
        TestPlanGate.close();
        try {
            while (t <= 30.0 && !auto.isComplete(t)) {
                CoreSpeeds cmd = auto.coordination().tick(pose, t);
                TempoAuto.Phase phase = auto.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING
                        || phase == TempoAuto.Phase.POST_BLOCKING) {
                    commands(coordination.drainPendingBlockingCommands());
                    coordination.notifyBlockingDone(t);
                } else if (phase == TempoAuto.Phase.DRIVING) {
                    ahead |= coordination.plannedPosesAhead(10).length > 0;
                }
                commands(coordination.drainPendingScheduleCommands());
                if (TestPlanGate.held() > 0) {
                    assertTrue(TestPlanGate.release(), "a held plan did not land");
                    TestPlanGate.close();
                }
                pose = new CorePose(pose.xM() + cmd.vxMps() * DT, pose.yM() + cmd.vyMps() * DT,
                    pose.headingRad() + cmd.omegaRadPs() * DT);
                t += DT;
            }
            assertTrue(auto.isComplete(t), "the route never finished");
            return ahead;
        } finally {
            TestPlanGate.remove();
            auto.close();
        }
    }

    @Test
    void preplanAheadZeroPlansNothingAheadAndTwoDoes() {
        configure(new PlanningConfigs().inBackground(false).preplanAhead(0));
        assertFalse(plansAhead(twoLegs()), "preplanAhead(0) planned a later leg ahead");
        configure(new PlanningConfigs().inBackground(false).preplanAhead(2));
        assertTrue(plansAhead(twoLegs()), "preplanAhead(2) never planned a later leg ahead");
    }
}
