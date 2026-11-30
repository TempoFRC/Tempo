package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.units.Units;
import java.io.IOException;
import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * one policy for "that id is not in the pack", across every verb that takes one.
 *
 * <p>every id-taking verb raises a {@link TempoException} while the route is being
 * authored through {@code stayWithin}, {@code cross}, the trigger leaves and {@code Aim} gates
 * for unknown ids, wrong-bucket ids and blank ids alike. {@code ignore}/{@code allow} are
 * the exception: they keep their no-op, since a route may ignore a zone present on only one
 * alliance's pack, and report the unused id on stderr instead.
 */
class PackIdPolicyTest {

    // one of each bucket, so a wrong-bucket id can be told apart from an unknown one.
    private static final String PACK = """
        [meta]
        name = "PackIdPolicy"
        year = 2026
        version = 1
        tempoVersion = "^1.0"

        [field]
        lengthM = 16.0
        widthM = 8.0
        origin = "alwaysBlue"
        symmetry = "none"

        [[obstacles]]
        id = "pillar"
        shape = "rectangle"
        minM = [7.0, 3.0]
        maxM = [8.0, 5.0]
        alliance = "neutral"

        [[terrain]]
        id = "bump"
        shape = "rectangle"
        minM = [4.0, 1.0]
        maxM = [5.0, 7.0]
        alliance = "neutral"

        [[regions]]
        id = "neutralZone"
        shape = "rectangle"
        minM = [1.0, 1.0]
        maxM = [15.0, 7.0]
        alliance = "neutral"

        [[regions]]
        id = "keepOut"
        shape = "circle"
        centerM = [12.0, 4.0]
        radiusM = 1.0
        alliance = "neutral"
        effect = "avoid"
        """;

    @BeforeEach
    void setUp() throws IOException {
        Path pack = Files.createTempFile("pack-id-policy-", ".toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), pack);
    }

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    private static Composer route() {
        return Composer.startAt(wpiPose(1.0, 4.0, 0.0)).to(14.0, 4.0);
    }

    @Test
    void everyIdTakingVerbRejectsAnUnknownIdWithTheSameTypeAtAuthoring() {
        assertThrows(TempoException.class, () -> route().stayWithin(Zone.named("nope")));
        assertThrows(TempoException.class,
            () -> route().stayWithin(Region.near(Zone.named("nope"), Units.Meters.of(0.5))));
        assertThrows(TempoException.class, () -> route().cross(Terrain.named("nope")));
        assertThrows(TempoException.class,
            () -> route().cross(Terrain.named("nope").crossingDepth(Units.Meters.of(0.5))));
    }

    /**
     * the runtime's containment lookup reports "not there yet" and "no such element" as the
     * same {@code false}, so a trigger naming an absent id would stay unfired for the whole
     * match with nothing in the log. Authoring-time rejection is the only place the two can
     * be told apart. {@code centerLine} is the docs' example id and exists in no shipped
     * pack.
     */
    @Test
    void aTriggerNamingAnIdThatIsNotInThePackIsRejectedAtAuthoring() {
        TempoException passed = assertThrows(TempoException.class,
            () -> route().run(Condition.passed("centerLine"), edu.wpi.first.wpilibj2.command.Commands.none()));
        assertTrue(passed.getMessage().contains("passed(\"centerLine\")"), passed.getMessage());
        assertTrue(passed.getMessage().contains("can never fire"), passed.getMessage());
        // the message names the buckets a trigger id may come from, so the error stands
        // on its own.
        assertTrue(passed.getMessage().contains("[[obstacles]]"), passed.getMessage());
        assertTrue(passed.getMessage().contains("[[regions]]"), passed.getMessage());

        assertThrows(TempoException.class,
            () -> route().run(Condition.entered("nope"), edu.wpi.first.wpilibj2.command.Commands.none()));
        assertThrows(TempoException.class,
            () -> route().run(Condition.exited("nope"), edu.wpi.first.wpilibj2.command.Commands.none()));
    }

    /** And every id that IS in the pack still authors, from any bucket. */
    @Test
    void aTriggerNamingARealPackIdStillAuthors() {
        assertDoesNotThrow(() -> route()
            .run(Condition.passed("pillar"), edu.wpi.first.wpilibj2.command.Commands.none())
            .build());
        assertDoesNotThrow(() -> route()
            .run(Condition.entered("neutralZone"),
                edu.wpi.first.wpilibj2.command.Commands.none())
            .build());
        assertDoesNotThrow(() -> route()
            .run(Condition.passed("bump"), edu.wpi.first.wpilibj2.command.Commands.none())
            .build());
        // a robot-side predicate names nothing in the pack and must stay untouched.
        assertDoesNotThrow(() -> route()
            .run(Condition.when(() -> true), edu.wpi.first.wpilibj2.command.Commands.none())
            .build());
    }

    /**
     * an {@code [[obstacles]]} id handed to {@code entered}/{@code exited}/{@code inside}
     * clears the unknown-id check but cannot fire: zone containment searches
     * {@code [[regions]]} alone. Same policy as {@code cross()}: refuse it, and name the
     * bucket the id was found in.
     */
    @Test
    void aWrongBucketZoneTriggerIsRejectedAndSaysWhichBucketItFoundTheIdIn() {
        var noop = edu.wpi.first.wpilibj2.command.Commands.none();

        TempoException obstacle = assertThrows(TempoException.class,
            () -> route().run(Condition.entered("pillar"), noop));
        assertTrue(obstacle.getMessage().contains("as an [[obstacles]] entry,"),
            obstacle.getMessage());
        assertTrue(obstacle.getMessage().contains("entered(\"pillar\")"), obstacle.getMessage());
        // the message points at passed(), which takes any pack element.
        assertTrue(obstacle.getMessage().contains("Condition.passed(\"pillar\")"),
            obstacle.getMessage());

        TempoException terrain = assertThrows(TempoException.class,
            () -> route().run(Condition.exited("bump"), noop));
        assertTrue(terrain.getMessage().contains("[[terrain]] entry"), terrain.getMessage());

        TempoException avoid = assertThrows(TempoException.class,
            () -> route().run(Condition.inside("keepOut"), noop));
        assertTrue(avoid.getMessage().contains("as a [[regions]] entry with effect = \"avoid\","),
            avoid.getMessage());

        // a real region still authors on all three leaves.
        assertDoesNotThrow(() -> route().run(Condition.entered("neutralZone"), noop).build());
        assertDoesNotThrow(() -> route().run(Condition.exited("neutralZone"), noop).build());
        assertDoesNotThrow(() -> route().run(Condition.inside("neutralZone"), noop).build());
        // ...and passed() keeps taking any bucket, because it projects a bounding box.
        assertDoesNotThrow(() -> route().run(Condition.passed("pillar"), noop).build());
    }

    /**
     * the aim path resolves the same ids through {@link AimEvaluator}. An aim gated on an id
     * it cannot match is a rotation that does not happen, so both checks apply here too:
     * unknown id and wrong bucket.
     */
    @Test
    void anAimGatedOnABadZoneIdIsRejectedAtAuthoringToo() {
        assertThrows(TempoException.class, () -> route()
            .aimTarget(Condition.entered("nope"), new edu.wpi.first.math.geometry.Translation2d(8.0, 4.0)));
        assertThrows(TempoException.class, () -> route()
            .aimTarget(Condition.entered("pillar"), new edu.wpi.first.math.geometry.Translation2d(8.0, 4.0)));
        assertDoesNotThrow(() -> route()
            .aimTarget(Condition.entered("neutralZone"), new edu.wpi.first.math.geometry.Translation2d(8.0, 4.0))
            .build());
    }

    /** the bucket query the checks are built on, straight from the pack. */
    @Test
    void elementKindNamesTheBucketAndNothingElse() {
        GamePack pack = Tempo.pack();
        assertEquals(GamePack.ElementKind.OBSTACLE, pack.elementKind("pillar"));
        assertEquals(GamePack.ElementKind.TERRAIN, pack.elementKind("bump"));
        assertEquals(GamePack.ElementKind.REGION, pack.elementKind("neutralZone"));
        assertEquals(GamePack.ElementKind.AVOID_ZONE, pack.elementKind("keepOut"));
        assertEquals(null, pack.elementKind("centerLine"));
        // hasElement is exactly "elementKind named a bucket".
        assertTrue(pack.hasElement("bump"));
        assertFalse(pack.hasElement("centerLine"));
    }

    @Test
    void blankIdsThrowTheSameTypeAsUnknownIds() {
        assertThrows(TempoException.class, () -> Terrain.named(""));
        assertThrows(TempoException.class, () -> Terrain.named("   "));
        assertThrows(TempoException.class, () -> Zone.named(""));
        assertThrows(TempoException.class, () -> Zone.named("  "));
    }

    /**
     * {@code Terrain.named("pillar")} names something real that is not crossable, so it
     * clears the unknown-id check and the bucket check is what rejects it.
     */
    @Test
    void aWrongBucketCrossIdIsRejectedAndSaysWhichBucketItFoundTheIdIn() {
        TempoException obstacle = assertThrows(TempoException.class,
            () -> route().cross(Terrain.named("pillar")));
        assertTrue(obstacle.getMessage().contains("obstacle or region"), obstacle.getMessage());

        TempoException avoid = assertThrows(TempoException.class,
            () -> route().cross(Terrain.named("keepOut")));
        assertTrue(avoid.getMessage().contains("avoid zone"), avoid.getMessage());

        // And the real terrain id still authors.
        assertDoesNotThrow(() -> route().cross(Terrain.named("bump")).build());
    }

    /**
     * crossing ids resolve at authoring rather than inside {@code computePlanParams}, which
     * runs under {@code startSegment} inside {@code auto.tick()} and would surface a typo out
     * of {@code robotPeriodic} on the first tick of the match.
     */
    @Test
    void anUnknownCrossIdNeverReachesATick() {
        Composer composer = Composer.startAt(wpiPose(1.0, 4.0, 0.0));
        assertThrows(TempoException.class, () -> composer.to(14.0, 4.0).cross(Terrain.named("nope")));
        // the rejected crossing left nothing behind: the leg is still authorable and runs.
        TempoAuto auto = composer.build();
        assertEquals(1, auto.segmentsView().size());
        assertTrue(auto.segmentsView().get(0).crossings().isEmpty());
        assertDoesNotThrow(() -> auto.tick(new CorePose(1.0, 4.0, 0.0), 0.0));
        auto.close();
    }

    /**
     * {@code ignore}/{@code allow} keep the documented no-op, so a route may ignore a zone
     * that exists on only one alliance's pack. The unused id is reported on stderr at error
     * severity rather than passing in silence.
     */
    @Test
    void ignoreAndAllowStillNoOpOnAnUnknownIdButSaySo() {
        PrintStream realErr = System.err;
        ByteArrayOutputStream captured = new ByteArrayOutputStream();
        System.setErr(new PrintStream(captured, true));
        try {
            assertDoesNotThrow(() -> route().ignore(Zone.named("nope")).build());
            assertDoesNotThrow(() -> route().allow(Zone.named("nope")).build());
        } finally {
            System.setErr(realErr);
        }
        String warned = captured.toString();
        assertTrue(warned.contains("ignore(Zone.named(\"nope\")) does nothing"), warned);
        assertTrue(warned.contains("allow(Zone.named(\"nope\")) does nothing"), warned);
        // the report is error-severity and lists what the pack declares, so the typo is
        // diagnosable from the log alone.
        assertTrue(warned.contains("[Tempo] ignore(Zone.named("), warned);
        assertTrue(warned.contains("Declared avoid zones:"), warned);
        assertTrue(warned.contains("keepOut"), warned);

        // a real avoid-zone id stays quiet.
        captured.reset();
        System.setErr(new PrintStream(captured, true));
        try {
            assertDoesNotThrow(() -> route().ignore(Zone.named("keepOut")).build());
        } finally {
            System.setErr(realErr);
        }
        assertEquals("", captured.toString());
    }

    /**
     * the queries a team needs to unit-test its own route's ids. {@code pointInZone} sees
     * {@code [[regions]]} alone, so existence in the other buckets is only answerable
     * through these.
     */
    @Test
    void hasElementAnswersForEveryBucketAndTheIdQueriesArePublic() {
        GamePack pack = Tempo.pack();
        assertTrue(pack.hasElement("pillar"));
        assertTrue(pack.hasElement("bump"));
        assertTrue(pack.hasElement("neutralZone"));
        assertTrue(pack.hasElement("keepOut"));
        assertFalse(pack.hasElement("nope"));

        assertTrue(pack.terrainIndex("bump") >= 0);
        assertEquals(-1, pack.terrainIndex("pillar"));
        assertTrue(pack.avoidZoneIndex("keepOut") >= 0);
        assertEquals(-1, pack.avoidZoneIndex("neutralZone"));
        assertEquals(4, pack.elementBounds("pillar").length);
    }
}
