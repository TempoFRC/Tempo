package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;




import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.Condition;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * a run with its own commands starts a {@code run(Condition.passed(id))} hook whose element
 * lies past the leg's end on the loop the leg arrives, one loop before the leg's
 * {@code runAfter}. The path's own hook and the run's leg hook on the same element start
 * together, beside a whole-run {@code run} window. Mirrors the Python and C++ run cases.
 */
class SetlistPassedOnArrivalTest {
    // the zone centered at (8, 2) projects to 3.00 along the leg from (2, 2) to (4, 2).
    private static final String PACK = """
        [meta]
        name = "Passed on arrival"
        year = 2026
        schemaVersion = 1
        tempoVersion = "^1.0"
        [field]
        lengthM = 20.0
        widthM = 20.0
        origin = "alwaysBlue"
        [[field.zones]]
        id = "beyond"
        type = "rectangle"
        minM = [7.5, 1.5]
        maxM = [8.5, 2.5]
        [mirroring.alliance]
        strategy = "centerRotate"
        fieldCenterM = [10.0, 10.0]
        [mirroring.naming]
        allianceSwaps = []
        symmetrySwaps = []
        """;

    @TempDir Path tempDirectory;
    private SetlistHarness harness;
    private final Subsystem intake = new Subsystem() {
        @Override public String getName() { return "Intake"; }
    };

    /** a command that records the harness time of every start. */
    final class Probe extends Command {
        final List<Double> startedAt = new ArrayList<>();
        final List<String> events = new ArrayList<>();
        final int finishAfter;
        int executes;

        Probe(String name, int finishAfter, Subsystem... requirements) {
            this.finishAfter = finishAfter;
            setName(name);
            addRequirements(requirements);
        }
        @Override public void initialize() {
            events.add("initialize");
            startedAt.add(harness.t);
            executes = 0;
        }
        @Override public void execute() { executes++; }
        @Override public boolean isFinished() { return finishAfter >= 0 && executes >= finishAfter; }
        @Override public void end(boolean interrupted) {
            events.add(interrupted ? "interrupted" : "finished");
        }
    }

    @BeforeEach
    void setUp() throws IOException {
        Path pack = tempDirectory.resolve("pack.toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), pack);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        harness = new SetlistHarness();
    }

    @AfterEach
    void tearDown() {
        harness.close();
        Tempo.resetForTesting();
    }

    @Test
    void theHooksStartOnTheLoopTheLegArrivesInARunWithItsOwnCommands() {
        Probe spin = new Probe("spin", -1, intake);
        Probe pathHook = new Probe("path hook", 1);
        Probe runHook = new Probe("run hook", 1);
        Probe after = new Probe("after", 1);
        Composer path = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true);
        path.to(new Translation2d(4, 2)).run(Condition.passed("beyond"), pathHook);
        Command auto = Setlist.named("passed").drive(path)
            .run(0, 1, spin)
            .at(1)
                .run(Condition.passed("beyond"), runHook)
                .runAfter(after)
            .command();
        assertTrue(harness.run(auto, 20.0));

        assertEquals(List.of("initialize", "finished"), pathHook.events);
        assertEquals(List.of("initialize", "finished"), runHook.events);
        assertEquals(List.of("initialize", "finished"), after.events);
        double afterStarted = after.startedAt.get(0);
        assertEquals(afterStarted - SetlistHarness.DT, pathHook.startedAt.get(0), 1e-9,
            "the path's hook starts on the arrival loop, a loop before runAfter");
        assertEquals(afterStarted - SetlistHarness.DT, runHook.startedAt.get(0), 1e-9,
            "the run's leg hook starts on the arrival loop, a loop before runAfter");
        assertEquals(1, spin.startedAt.size(), "the whole-run window starts once");
        assertTrue(spin.startedAt.get(0) < pathHook.startedAt.get(0));
        assertEquals(List.of("initialize", "interrupted"), spin.events,
            "the whole-run window runs until the route ends");
    }
}
