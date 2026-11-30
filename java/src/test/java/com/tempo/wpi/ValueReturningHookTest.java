package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Auto;
import com.tempo.Composer;
import com.tempo.Condition;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.TempoConsole;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * a hook written as an expression lambda or a method reference whose call returns a value.
 * javac resolves it to the {@code Supplier} overload, so what the call returns decides what
 * the hook is, as it runs: a command is run to its end, and anything else was an action, which
 * ran once. Nothing is called before the hook's moment, and nothing is called twice. A
 * {@code boolean} given to {@code runBefore} or {@code runAfter} is a check and waits.
 */
class ValueReturningHookTest {
    private static final String PACK = """
        [meta]
        name = "ValueHooks"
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
    private static final int MAX_LOOPS = 2000;

    @TempDir Path tempDirectory;
    private SetlistHarness harness;
    private final List<String> log = new ArrayList<>();

    @BeforeEach
    void setUp() throws IOException {
        Path pack = tempDirectory.resolve("pack.toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), pack);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        harness = new SetlistHarness();
        Setlist.configure(() -> harness.pose(),
            reset -> {
                harness.resets.add(reset);
                harness.place(reset);
            },
            harness::command);
        harness.place(wpiPose(2, 2, 0));
        com.tempo.TempoAutos.autoRegister(false);
    }

    @AfterEach
    void tearDown() {
        Tempo.stop();
        harness.close();
        Tempo.resetForTesting();
    }

    /** what a vendor's setter hands back, as CTRE's {@code setControl} returns a status. */
    private enum Status { OK }

    /** a mechanism whose setters return a value, as vendor and fluent setters do. */
    private final class Motor implements Subsystem {
        int made;

        Status setControl(String request) {
            log.add(request);
            return Status.OK;
        }

        Motor withGoal(String goal) {
            log.add(goal);
            return this;
        }

        boolean deploy() {
            log.add("deploy");
            return log.stream().filter("deploy"::equals).count() >= 3;
        }

        Boolean stowed() {
            log.add("stowed");
            return Boolean.FALSE;
        }

        Status zero() {
            return setControl("zero");
        }

        Command spinCommand() {
            made++;
            return Commands.runOnce(() -> log.add("spun"));
        }

        Command holdCommand() {
            made++;
            return Commands.runOnce(() -> log.add("held"), this);
        }

        @Override public String getName() { return "Motor"; }
    }

    private Composer leg() {
        return Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(4, 2);
    }

    private void runToEnd(Auto auto) {
        auto.start();
        for (int loop = 0; loop < MAX_LOOPS && !auto.isFinished(); loop++) {
            Tempo.update();
            harness.advance();
        }
        assertTrue(auto.isFinished(), "the auto finished");
    }


    private String errorOutputOf(Runnable body) {
        PrintStream real = System.err;
        ByteArrayOutputStream captured = new ByteArrayOutputStream();
        System.setErr(new PrintStream(captured, true, StandardCharsets.UTF_8));
        try {
            body.run();
            TempoConsole.flush();
        } finally {
            System.setErr(real);
        }
        return captured.toString(StandardCharsets.UTF_8);
    }

    @Test
    void aValueReturningActionRunsOnceInEveryComposerHook() {
        Motor motor = new Motor();
        Composer route = leg()
            .runBefore(() -> motor.setControl("before"))
            .run(0.3, () -> motor.setControl("fraction"))
            .run(0.1, 0.9, () -> motor.setControl("window"))
            .run(Condition.progress(0.6), () -> motor.setControl("condition"))
            .runAfter(() -> motor.setControl("after"))
            .runAfter(motor::zero)
            .runOnFailure(() -> motor.setControl("failure"));
        route.warmup();
        assertEquals(List.of(), log, "nothing runs as the route freezes and pre-plans");
        runToEnd(route);
        assertEquals(List.of("before", "window", "fraction", "condition", "after", "zero"), log);
    }

    @Test
    void aValueReturningActionRunsOnceInEverySetlistHookAndStep() {
        Motor motor = new Motor();
        Setlist auto = Setlist.named("values")
            .then(() -> motor.setControl("first"))
            .drive(leg())
            .runBefore(() -> motor.setControl("before"))
            .run(0.3, () -> motor.setControl("fraction"))
            .run(0.1, 0.9, () -> motor.setControl("window"))
            .run(Condition.progress(0.6), () -> motor.setControl("condition"))
            .runAfter(() -> motor.setControl("after"))
            .runOnFailure(() -> motor.setControl("failure"))
            .then(motor::zero)
            .then(() -> motor.withGoal("stow"));
        auto.warmup();
        assertEquals(List.of(), log, "nothing runs as the Setlist freezes and pre-plans");
        runToEnd(auto);
        assertEquals(List.of("first", "before", "window", "fraction", "condition", "after",
            "zero", "stow"), log);
    }

    @Test
    void aValueReturningActionRunsOnceOnADriveStep() {
        Motor motor = new Motor();
        DriveStep step = Step.drive(leg())
            .runBefore(() -> motor.setControl("before"))
            .run(0.3, () -> motor.setControl("fraction"))
            .run(0.1, 0.9, () -> motor.setControl("window"))
            .run(Condition.progress(0.6), () -> motor.setControl("condition"))
            .runAfter(() -> motor.setControl("after"))
            .runOnFailure(() -> motor.setControl("failure"));
        Setlist auto = Setlist.named("driveStep")
            .sequence(step, (Runnable) () -> log.add("end"));
        auto.warmup();
        assertEquals(List.of(), log);
        runToEnd(auto);
        assertEquals(List.of("before", "window", "fraction", "condition", "after", "end"), log);
    }

    @Test
    void anAssignmentAnIncrementAndANullResultAreActions() {
        int[] count = {0};
        String[] state = {"idle"};
        Map<String, String> seen = new HashMap<>();
        Composer route = leg()
            .runBefore(() -> count[0]++)
            .run(0.5, () -> state[0] = "scoring")
            .runAfter(() -> seen.put("arrived", "yes"));
        runToEnd(route);
        assertEquals(1, count[0]);
        assertEquals("scoring", state[0]);
        assertEquals(Map.of("arrived", "yes"), seen);
    }

    @Test
    void aBooleanResultOnRunBeforeIsACheckThatWaits() {
        Motor motor = new Motor();
        Composer route = leg().runBefore(() -> motor.deploy());
        runToEnd(route);
        assertEquals(List.of("deploy", "deploy", "deploy"), log,
            "polled each loop until it returned true");
    }

    @Test
    void aBooleanResultElsewhereRunsOnceAndIsDropped() {
        Motor motor = new Motor();
        Setlist auto = Setlist.named("dropped").drive(leg()
            .run(0.5, () -> motor.deploy())
            .runAfter(() -> motor.stowed()));
        runToEnd(auto);
        assertEquals(List.of("deploy", "stowed"), log);
    }

    @Test
    void aCommandFactoryStillRunsItsCommandAndIsCalledOncePerStart() {
        Motor motor = new Motor();
        Composer route = leg()
            .runBefore(motor::holdCommand, motor)
            .run(0.5, motor::spinCommand)
            .runAfter(() -> motor.spinCommand());
        route.warmup();
        assertEquals(0, motor.made, "no factory is called before its hook runs");
        runToEnd(route);
        assertEquals(3, motor.made);
        assertEquals(List.of("held", "spun", "spun"), log);
    }

    @Test
    void aFactoryWhoseCommandNeedsAnUndeclaredSubsystemIsRefusedAsItRuns() {
        Motor motor = new Motor();
        Composer route = leg().runBefore(motor::holdCommand);
        String printed = errorOutputOf(() -> runToEnd(route));
        assertTrue(printed.contains("requires Motor that the hook did not declare;"
            + " declare them beside the factory: runBefore(factory, Motor). The drivetrain is"
            + " stopped and the rest of the auto does not run"), printed);
        assertEquals(1, motor.made);
        assertEquals(List.of(), log, "the refused command never starts");
    }

    @Test
    void anArrivalNeedsACommand() {
        Motor motor = new Motor();
        Composer route = leg().arriveWith(() -> motor.setControl("arrive"));
        String printed = errorOutputOf(() -> runToEnd(route));
        assertTrue(printed.contains("ended: the arriveWith lambda returned a Status, not a"
            + " command; an arrival is driven by a command, and an action goes in run(...) or"
            + " runAfter(...). The drivetrain is stopped"), printed);
        assertEquals(List.of("arrive"), log);
    }

    @Test
    void aSetlistReturnedFromALambdaIsReportedOnce() {
        Motor motor = new Motor();
        Setlist shot = Setlist.named("shot").then(() -> motor.setControl("shoot"));
        Setlist auto = Setlist.named("returned").drive(leg()).then(() -> shot);
        String printed = errorOutputOf(() -> {
            runToEnd(auto);
            runToEnd(auto);
        });
        String line = "[Tempo] the then lambda returned a Setlist, which does not run from"
            + " there; pass the Setlist itself in place of the lambda";
        assertEquals(1, printed.split(java.util.regex.Pattern.quote(line), -1).length - 1,
            printed);
        assertEquals(List.of(), log);
    }
}
