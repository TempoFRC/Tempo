package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.CorePose;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.BiFunction;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * a blue region on a symmetric pack has a derived red copy under the same id, and every form
 * of a region condition holds in either copy: a plain {@code inside}, one under {@code and},
 * {@code or} and {@code not}, and the state a {@code runWhile} holds on.
 */
class ZoneCopiesTest {
    private static final double TICK_S = 0.02;
    private static final String PACK = """
        [meta]
        name = "ZoneCopies"
        year = 2026
        version = 1

        [field]
        lengthM = 16.0
        widthM = 8.0
        origin = "alwaysBlue"
        symmetry = "rotational"
        fieldCenterM = [8.0, 4.0]

        [[regions]]
        id = "zone"
        shape = "rectangle"
        minM = [1.0, 3.0]
        maxM = [3.0, 5.0]
        """;

    @TempDir Path tempDirectory;

    @BeforeEach
    void setUp() throws IOException {
        Path pack = tempDirectory.resolve("pack.toml");
        Files.writeString(pack, PACK);
        Tempo.resetForTesting();
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.3)), pack);
    }

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    /** the tick of every hook the route scheduled, driven along its own expected pose. */
    private static List<Integer> run(TempoAuto auto, CorePose start) {
        List<Integer> firedAtTick = new ArrayList<>();
        CorePose pose = start;
        double t = 0.0;
        for (int i = 0; i < 400 && !auto.isComplete(t); i++) {
            auto.tick(pose, t);
            for (Command ignored : commands(auto.drainPendingScheduleCommands())) {
                firedAtTick.add(i);
            }
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }
            CorePose expected = auto.coreExpectedPose(t);
            if (expected != null) {
                pose = expected;
            }
            t += TICK_S;
        }
        auto.close();
        return firedAtTick;
    }

    @Test
    void everyFormOfInsideHoldsInBothCopiesOfARegion() {
        Condition inside = Condition.inside("zone");
        Map<String, BiFunction<Composer, Command, Composer>> forms = new LinkedHashMap<>();
        forms.put("plain", (route, command) -> route.run(inside, command));
        forms.put("and", (route, command) ->
            route.run(inside.and(Condition.matchTime(Units.Seconds.of(0))), command));
        forms.put("or", (route, command) ->
            route.run(inside.or(Condition.when(() -> false)), command));
        forms.put("not not", (route, command) -> route.run(inside.not().not(), command));
        forms.put("while", (route, command) -> route.runWhile(inside, command));
        double[][] copies = {{2.0, 0.5}, {14.0, -0.5}};
        for (double[] copy : copies) {
            CorePose start = new CorePose(copy[0], 4.0, 0.0);
            assertTrue(Tempo.pack().pointInZone(new Translation2d(copy[0], 4.0), "zone"));
            forms.forEach((name, attach) -> {
                Composer route = Composer.startAt(start).originAlliance(Alliance.NEUTRAL)
                    .to(copy[0] + copy[1], 4.0);
                List<Integer> fired = run(attach.apply(route, Commands.none()).build(), start);
                assertEquals(List.of(0), fired, name + " starting at x = " + copy[0]);
            });
            // the robot never leaves the copy it starts in
            Composer route = Composer.startAt(start).originAlliance(Alliance.NEUTRAL)
                .to(copy[0] + copy[1], 4.0).run(inside.not(), Commands.none());
            assertEquals(List.of(), run(route.build(), start), "not, starting at x = " + copy[0]);
        }
    }
}
