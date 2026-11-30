package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.assertFalse;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.sim.SimRun;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * {@code run(Condition.passed(id))} on a leg whose element lies at or past the leg's end
 * fires when the leg arrives, and the core names the trigger once when the route's runtime is
 * built.
 *
 * <p>The scene is shared with the Python and C++ suites, which pin the same console line: the
 * leg from (1.5, 6.5) to (2.5, 5.0) heads toward the blue hub, whose center projects to 2.10
 * along it.
 */
class PassedOnArrivalTest {

    private static final CorePose START = new CorePose(1.5, 6.5, 0.0);
    private static final String LINE =
        "[Tempo] passed(hubBlue) on the way to waypoint 1 fires on arrival: hubBlue projects to"
            + " 2.10 of the way there, which ends at 1.00";

    @BeforeEach
    void setUp() {
        Tempo.resetForTesting();
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.46)),
            Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"));
    }

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    private static Composer route(Command atHub, Command nextLeg) {
        return Composer.startAt(START)
            .originAlliance(Alliance.BLUE)
            .to(2.5, 5.0).run(Condition.passed("hubBlue"), atHub)
            .to(2.5, 2.5).run(0, 1, nextLeg);
    }

    private static String stderrOf(Runnable run) {
        PrintStream real = System.err;
        ByteArrayOutputStream captured = new ByteArrayOutputStream();
        System.setErr(new PrintStream(captured, true, StandardCharsets.UTF_8));
        try {
            run.run();
            com.tempo.internal.TempoConsole.flush();
        } finally {
            System.setErr(real);
        }
        return captured.toString(StandardCharsets.UTF_8);
    }

    @Test
    void buildingTheRuntimePrintsTheCoreLineOnceOnEitherAlliance() {
        for (Alliance alliance : List.of(Alliance.BLUE, Alliance.RED)) {
            setUp();
            com.tempo.internal.LiveAlliance.sourceForTesting(() -> alliance);
            TempoAuto auto = route(Commands.none(), Commands.none()).build();
            String console = stderrOf(
                () -> auto.tick(auto.coordination().runtimeStartPose(), 0.0));
            assertEquals(1, console.lines().filter(LINE::equals).count(),
                alliance + ": " + console);
            auto.close();
        }
    }

    @Test
    void anElementAlongTheLegPrintsNothing() {
        CorePose start = new CorePose(2.0, 7.5, 0.0);
        TempoAuto auto = Composer.startAt(start)
            .originAlliance(Alliance.BLUE)
            .to(12.0, 7.5).run(Condition.passed("hubBlue"), Commands.none())
            .build();
        String console = stderrOf(() -> auto.tick(start, 0.0));
        assertFalse(console.contains("[Tempo] passed("), console);
        auto.close();
    }

    @Test
    void theTriggerFiresOnceAsTheLegArrives() {
        Command atHub = Commands.none();
        Command nextLeg = Commands.none();
        SimRun[] run = new SimRun[1];
        stderrOf(() -> run[0] = SimRun.of(route(atHub, nextLeg)).go());

        List<SimRun.Fired> hub = firings(run[0], atHub);
        List<SimRun.Fired> next = firings(run[0], nextLeg);
        assertEquals(1, hub.size(), run[0].fired().toString());
        assertEquals(1, next.size(), run[0].fired().toString());
        // the two legs flow through waypoint 1 on one plan: passing it is leg 0's arrival,
        // which fires the hub trigger before leg 1's window starts, on the same tick.
        assertEquals(next.get(0).timeS(), hub.get(0).timeS(), 1e-9);
        assertTrue(run[0].fired().indexOf(hub.get(0)) < run[0].fired().indexOf(next.get(0)),
            run[0].fired().toString());
    }

    private static List<SimRun.Fired> firings(SimRun run, Command command) {
        return run.fired().stream().filter(f -> f.command() == lifecycle(command)).toList();
    }
}
