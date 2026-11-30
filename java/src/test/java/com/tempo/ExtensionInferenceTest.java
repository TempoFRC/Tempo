package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class ExtensionInferenceTest {
    private static final String PACK = """
        [meta]
        name = "ExtInfer"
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
    private static final RobotExtension F = RobotExtension.front(0.2);

    @BeforeEach
    void setUp() throws IOException {
        Path tmp = Files.createTempFile("ext-infer-", ".toml");
        Files.writeString(tmp, PACK);
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(), TrajectoryConstraints.defaults(),
            FollowerGains.defaults(), RobotFootprint.circle(0.46)), tmp);
        Tempo.extensions().define("Front", F);
    }

    @AfterEach
    void tearDown() { Tempo.resetForTesting(); }

    @Test
    void duringSetPersistsThenClearReverts() {
        Command deploy = Commands.none();
        Command retract = Commands.none();
        Command run = Commands.none();
        Tempo.commands()
            .bind("deploy", deploy, CommandEffect.set("Front"))
            .bind("retract", retract, CommandEffect.clear())
            .bind("run", run, CommandEffect.whileRunning("Front"));

        TempoAuto auto = Composer.startAt(wpiPose(1, 1, 0))
            .to(2, 1).run(0, 1, deploy)
            .to(3, 1)
            .to(4, 1).runBefore(retract)
            .to(5, 1).run(0, 1, run)
            .to(6, 1)
            .build();

        List<Composer.SegmentSpec> s = auto.segmentsView();
        assertEquals(F, s.get(0).extension());
        assertEquals(F, s.get(1).extension());
        assertEquals(RobotExtension.none(), s.get(2).extension());
        assertEquals(F, s.get(3).extension());
        assertEquals(RobotExtension.none(), s.get(4).extension());
    }

    @Test
    void explicitExtensionIsPreservedAndClearable() {
        // with no command effects bound, extensions come from the Composer's own sticky
        // `.extension(...)` alone: inference leaves an explicit value in place, and an
        // explicit none() stays none(). The command walk contributes nothing here.
        TempoAuto auto = Composer.startAt(wpiPose(1, 1, 0))
            .extension(RobotExtension.back(0.3))
            .to(2, 1)
            .to(3, 1)
            .extension(RobotExtension.none())
            .build();
        List<Composer.SegmentSpec> s = auto.segmentsView();
        assertEquals(RobotExtension.back(0.3), s.get(0).extension());
        assertEquals(RobotExtension.none(), s.get(1).extension());
    }

    @Test
    void noEffectsLeavesExtensionsNone() {
        TempoAuto auto = Composer.startAt(wpiPose(1, 1, 0))
            .to(2, 1).to(3, 1)
            .build();
        for (Composer.SegmentSpec spec : auto.segmentsView()) {
            assertEquals(RobotExtension.none(), spec.extension());
        }
    }

    @Test
    void explicitExtensionBeatsConflictingCommandEffect() {
        Command deploy = Commands.none();
        Tempo.commands().bind("deploy", deploy, CommandEffect.set("Front"));
        TempoAuto auto = Composer.startAt(wpiPose(1, 1, 0))
            .extension(RobotExtension.back(0.3))
            .to(2, 1).run(0, 1, deploy)
            .build();
        assertEquals(RobotExtension.back(0.3), auto.segmentsView().get(0).extension(),
            "an explicit extension wins over a bound command effect on the same segment");
    }

    @Test
    void whileRunningInBeforeOrAfterPhaseIsFootprintNoOp() {
        // a whileRunning effect in runBefore/runAfter (not during) is a transient for a phase
        // where the robot is not driving, so it must not be applied to the segment's footprint
        // and must not persist into the sticky state.
        Command wf = Commands.none();
        Tempo.commands().bind("wf", wf, CommandEffect.whileRunning("Front"));

        TempoAuto auto = Composer.startAt(wpiPose(1, 1, 0))
            .to(2, 1).runBefore(wf)
            .to(3, 1)
            .to(4, 1).runAfter(wf)
            .to(5, 1)
            .build();

        List<Composer.SegmentSpec> s = auto.segmentsView();
        assertEquals(RobotExtension.none(), s.get(0).extension(),
            "runBefore whileRunning must not appear in seg0 footprint");
        assertEquals(RobotExtension.none(), s.get(1).extension(),
            "runBefore whileRunning must not persist to seg1");
        assertEquals(RobotExtension.none(), s.get(2).extension(),
            "runAfter whileRunning must not appear in seg2 footprint");
        assertEquals(RobotExtension.none(), s.get(3).extension(),
            "runAfter whileRunning must not persist to seg3");
    }

    @Test
    void multipleSetEffectsOnOneSegmentUnion() {
        // two runDuring commands with different set() effects on the same segment -> the segment's
        // extension must be the per-direction union of both extensions.
        Command setFront = Commands.none();
        Command setBack  = Commands.none();
        Tempo.commands()
            .bind("setFront", setFront, CommandEffect.set(RobotExtension.front(0.2)))
            .bind("setBack",  setBack,  CommandEffect.set(RobotExtension.back(0.3)));

        TempoAuto auto = Composer.startAt(wpiPose(1, 1, 0))
            .to(2, 1).run(0, 1, setFront).run(0, 1, setBack)
            .build();

        RobotExtension expected = RobotExtension.rect(0.2, 0.3, 0.0, 0.0);
        assertEquals(expected, auto.segmentsView().get(0).extension(),
            "two set() effects on one segment must be unioned per direction");
    }
}
