package com.tempo.internal;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleUnaryOperator;

/**
 * the baked heading profile for one segment; the Java mirror of the Rust
 * {@code HeadingSpec}, and an implementation detail of how a rotation reaches
 * the core.
 *
 * <p>nothing authors one of these. A route says where to point with waypoint
 * headings, {@code .rotationTarget(...)} and {@code .facingTravel()}, which lower
 * to this on the way to the native side.
 *
 * <p>Flows Composer -> {@code TempoAuto} -> {@code Replanner} -> native.
 * a {@code HeadingSpec} bakes a deterministic heading profile for the segment:
 * a starting heading plus an ascending list of {@link Keyframe keyframes} that pin
 * the commanded angle at given path fractions. The native core interpolates between
 * them (respecting any {@code maxTurnRateRadS} cap) to produce the heading reference.
 *
 * <ul>
 *   <li>an empty keyframe list = hold {@code startHeadingRad} for the whole segment, unless
 *       {@link #freeHeading} is set.</li>
 *   <li>{@code freeHeading}: the waypoint names no heading. The core chooses the leg's
 *       heading: it holds when nothing later requires one and otherwise starts turning
 *       toward the next required heading.</li>
 *   <li>{@code faceTravel} (differential drives) couples heading to the path tangent;
 *       keyframes are ignored when set.</li>
 * </ul>
 *
 * <p>a tangent heading lowers to {@link #faceTravel(double)} on a differential drive, or to
 * {@link #hold(double)} on a swerve with no explicit rotation; a fixed angle lowers to a
 * single end keyframe {@code {1.0, angle, null}}. A dynamic {@code toward(...)} aim is
 * reactive and bakes into no spec: a static aim is expressed as a fixed end keyframe or
 * {@code hold}.
 */
public final class HeadingSpec {

    /** initial robot heading (radians) at the start of the segment. */
    public final double startHeadingRad;

    /** Differential drive: face the travel direction; {@link #keyframes} are ignored. */
    public final boolean faceTravel;

    /**
     * the leg requires no heading: its waypoint names none ({@code .to(x, y)}), and no
     * rotation target, aim or face-travel decides it. The core chooses one for it.
     * Serialized only when set.
     */
    public final boolean freeHeading;


    /**
     * Rotation Locks and Keys on this leg, in authored order. The core resolves them
     * across legs. Never null.
     */
    public final List<LockMarker> rotationLocks;

    /**
     * one Rotation Lock or Key.
     *
     * @param atFraction fraction of the leg's path distance, in [0, 1]
     * @param key        {@code true} for a Key, {@code false} for a Lock
     */
    public record LockMarker(double atFraction, boolean key) {}

    /**
     * heading keyframes, ascending by {@link Keyframe#atFraction()}. Empty means
     * hold {@link #startHeadingRad} for the entire segment. Never null.
     */
    public final List<Keyframe> keyframes;

    /**
     * one pinned heading along the segment.
     *
     * @param atFraction      path fraction in [0, 1] where this angle applies
     * @param angleRad        commanded field-frame heading (radians)
     * @param maxTurnRateRadS optional cap on angular velocity reaching this keyframe;
     *                        {@code null} = no cap (maps to NaN on the wire)
     */
    public record Keyframe(double atFraction, double angleRad, Double maxTurnRateRadS) {}

    public HeadingSpec(double startHeadingRad, boolean faceTravel, List<Keyframe> keyframes) {
        this(startHeadingRad, faceTravel, keyframes, List.of());
    }

    public HeadingSpec(double startHeadingRad, boolean faceTravel, List<Keyframe> keyframes,
            List<LockMarker> rotationLocks) {
        this(startHeadingRad, faceTravel, keyframes, rotationLocks, false);
    }

    public HeadingSpec(double startHeadingRad, boolean faceTravel, List<Keyframe> keyframes,
            List<LockMarker> rotationLocks, boolean freeHeading) {
        this.rotationLocks = rotationLocks == null ? List.of() : List.copyOf(rotationLocks);
        this.startHeadingRad = startHeadingRad;
        this.faceTravel = faceTravel;
        this.keyframes = keyframes == null ? List.of() : List.copyOf(keyframes);
        this.freeHeading = freeHeading;
    }

    /**
     * the profile of a one-shot drive (sim, a bare Replanner) that has no leg to carry
     * rotation targets: arrive at {@code endHeadingRad}, or hold the start heading when
     * it is {@code null}.
     */
    public static HeadingSpec ending(Double endHeadingRad, double startHeadingRad) {
        return endHeadingRad == null ? hold(startHeadingRad) : toAngle(startHeadingRad, endHeadingRad);
    }

    /** hold a constant heading for the whole segment (no keyframes). */
    public static HeadingSpec hold(double startHeadingRad) {
        return new HeadingSpec(startHeadingRad, false, List.of());
    }

    /** Face the travel direction (differential drives); keyframes ignored. */
    public static HeadingSpec faceTravel(double startHeadingRad) {
        return new HeadingSpec(startHeadingRad, true, List.of());
    }

    /**
     * single end keyframe: start at {@code startHeadingRad}, arrive at {@code endAngleRad}
     * by the end of the segment. The prior heading is the start and the fixed angle is
     * the goal.
     */
    public static HeadingSpec toAngle(double startHeadingRad, double endAngleRad) {
        return new HeadingSpec(
            startHeadingRad, false, List.of(new Keyframe(1.0, endAngleRad, null)));
    }

    /**
     * the determinate end heading this rotation aims for, or {@code null} when there
     * is none to be "within" (a {@link #faceTravel} segment). With no keyframes the
     * held {@link #startHeadingRad} is the target; otherwise the last keyframe's angle.
     * used for tolerance-based arrival checks.
     */
    public Double targetHeadingRad() {
        if (faceTravel) {
            return null;
        }
        if (keyframes.isEmpty()) {
            return startHeadingRad;
        }
        return keyframes.get(keyframes.size() - 1).angleRad();
    }

    /**
     * Alliance-flip mirror: each keyframe angle and the start heading are flipped via
     * {@code flipAngle} (typically a &plusmn;&pi; rotation), {@code faceTravel} preserved.
     *
     * @param flippedStartHeadingRad the already-flipped start heading
     * @param flipAngle              applied to every keyframe angle
     */
    public HeadingSpec flipped(double flippedStartHeadingRad, DoubleUnaryOperator flipAngle) {
        List<Keyframe> flippedKfs = new ArrayList<>(keyframes.size());
        for (Keyframe kf : keyframes) {
            flippedKfs.add(new Keyframe(
                kf.atFraction(), flipAngle.applyAsDouble(kf.angleRad()), kf.maxTurnRateRadS()));
        }
        return new HeadingSpec(
            flippedStartHeadingRad, faceTravel, flippedKfs, rotationLocks, freeHeading);
    }

    @Override
    public boolean equals(Object o) {
        if (this == o) {
            return true;
        }
        if (!(o instanceof HeadingSpec other)) {
            return false;
        }
        return Double.compare(startHeadingRad, other.startHeadingRad) == 0
            && faceTravel == other.faceTravel
            && freeHeading == other.freeHeading
            && keyframes.equals(other.keyframes)
            && rotationLocks.equals(other.rotationLocks);
    }

    @Override
    public int hashCode() {
        return java.util.Objects.hash(
            startHeadingRad, faceTravel, freeHeading, keyframes, rotationLocks);
    }
}
