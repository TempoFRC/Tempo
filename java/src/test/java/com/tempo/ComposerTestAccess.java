package com.tempo;

import static com.tempo.testcommands.TestCommands.*;

import edu.wpi.first.wpilibj2.command.Command;
import java.util.List;

/** the authored and built legs of a Composer, for tests outside its package. */
public final class ComposerTestAccess {
    private ComposerTestAccess() {}

    /** have {@code auto}'s next tick take the core's fault path. */
    public static void faultNextTick(TempoAuto auto) {
        auto.faultNextTickForTest();
    }

    /** have the robot wait {@code seconds} at the waypoint ahead of the next leg. */
    public static Composer waitAhead(Composer composer, double seconds) {
        return composer.junction(Junction.wait(seconds));
    }

    /** report {@code auto}'s last leg as missed, with no failure, once it has left DRIVING. */
    public static void reportLastLegMissed(TempoAuto auto) {
        auto.reportLastLegMissedForTest();
    }

    /** have the core take {@code auto}'s driving leg as arrived with no wrapper call. */
    public static void arriveInCore(TempoAuto auto, double nowS) {
        auto.arriveInCoreForTest(nowS);
    }

    /**
     * what a test outside the package reads of one leg: its hook commands, the commands of
     * its {@code run} triggers in declaration order, its extension, its planned start heading,
     * its give-up time and fallback, and its limits.
     */
    public record Leg(
        List<Command> runBefore,
        List<Command> runAfter,
        List<Command> runs,
        RobotExtension extension,
        double startHeadingRad,
        Double failCaseTimeoutS,
        Command failCaseFallback,
        TrajectoryConstraints constraints) {

        static Leg of(Composer.SegmentSpec spec) {
            return new Leg(commands(spec.runBefore()), commands(spec.runAfter()),
                spec.timedTriggers().stream().map(TimedTrigger::command).toList(),
                spec.extension(), spec.rotation().startHeadingRad, spec.failCaseTimeoutS(),
                exported(spec.failCaseFallback()), spec.constraints());
        }
    }

    /** the legs as authored, before footprint inference; freezes {@code composer}. */
    public static List<Leg> segments(Composer composer) {
        composer.routeSectionForTesting();
        return composer.segments().stream().map(Leg::of).toList();
    }

    /** the runtime of {@code composer}'s current or last run; null before its first. */
    public static TempoAuto liveRuntime(Composer composer) {
        return composer.liveRuntime();
    }

    /** a fresh runtime of {@code composer}, as a route command's factory makes one. */
    public static TempoAuto build(Composer composer) {
        return composer.build();
    }

    /** the legs {@code auto} drives. */
    public static List<Leg> segments(TempoAuto auto) {
        return auto.segmentsView().stream().map(Leg::of).toList();
    }

    /** the legs a runtime of {@code composer} is built from, footprint inference applied. */
    public static List<Leg> built(Composer composer) {
        try (TempoAuto auto = composer.build()) {
            return auto.segmentsView().stream().map(Leg::of).toList();
        }
    }

    /** the leg {@code auto} is driving, or null when none is. */
    public static Leg currentLeg(TempoAuto auto) {
        Composer.SegmentSpec spec = auto.currentSegmentSpec();
        return spec == null ? null : Leg.of(spec);
    }
}
