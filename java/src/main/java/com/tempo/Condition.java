package com.tempo;

import java.util.Objects;

/**
 * one moment along a route, or a state the robot is in, shared by the places a route waits
 * on something: firing a command mid-leg with {@link Composer#run}, running one while a state
 * holds with {@link Composer#runWhile}, and starting an aim inside a segment
 * ({@code .aimTarget(Condition.entered("shootingZone"), HUB)}).
 *
 * <p>not every leaf makes sense in every place, and each side says so at authoring
 * time. {@code run} takes {@link #progress}, {@link #remaining}, {@link #matchTime},
 * {@link #passed}, {@link #entered}, {@link #exited}, {@link #inside}, {@link #near},
 * {@link #when} and their combinations. {@code runWhile} takes the states: {@link #inside},
 * {@link #near}, {@link #matchTime}, {@link #when} and their combinations.
 * {@code aimTarget(condition, ...)} takes {@link #passed}, {@link #entered},
 * {@link #exited}, {@link #inside}, {@link #near}, {@link #when}, {@link #always} and the
 * combinations; a point along the leg is {@code aimTarget(fraction, ...)} there.
 *
 * <p>{@link #and}, {@link #or} and {@link #not} combine states, the conditions that hold or
 * not at any moment: {@code Condition.near(HUB, Meters.of(2)).and(Condition.inside(
 * "allianceZone"))}. The core tests a near and a combination every loop against the robot's
 * pose, the auto clock and the {@link #when} answers the robot code gives it that loop.
 * Progress, remaining, passed, entered and exited are moments on one leg and are refused in a
 * combination.
 *
 * <p>immutable value type; the package-visible accessors below are read by the
 * route serializer and the per-tick evaluators.
 */
public final class Condition {

    enum Kind {
        ALWAYS,
        PASSED,
        ENTERED,
        EXITED,
        INSIDE,
        PREDICATE,
        PROGRESS,
        MATCH_TIME,
        REMAINING,
        NEAR,
        AND,
        OR,
        NOT,
        // a runWhile's state as its leg carries it: the core starts the command each time the
        // state comes to hold and ends it each time it stops, until the route ends.
        WHILE,
        // a Setlist run's own state trigger as its first leg carries it: the core fires it
        // once, the first time the state holds while the route drives.
        ROUTE
    }

    // tests/fixtures/api/conditions.json, messages.notAState
    static final String NOT_A_STATE = "[Tempo] and, or and not combine conditions that hold"
        + " or not at any moment: near, inside, matchTime, when and their combinations; got"
        + " {kind} condition";

    private final Kind kind;
    private final String name; // marker or zone id (PASSED / ENTERED / EXITED / INSIDE)
    private final double value; // PROGRESS fraction, MATCH_TIME seconds, REMAINING meters
    private java.util.function.BooleanSupplier predicate; // PREDICATE
    private com.tempo.internal.Point2d point; // NEAR, in the route's authored frame
    private java.util.List<Condition> parts = java.util.List.of(); // AND, OR, NOT, WHILE, ROUTE
    private boolean resume; // WHILE: continues the watch of a run's connecting drive
    // WHILE resumed: whether the connecting drive's watch held as it handed over.
    private java.util.function.BooleanSupplier resumeHeld;

    private Condition(Kind kind, String name, double value) {
        this.kind = kind;
        this.name = name;
        this.value = value;
    }

    private static Condition combined(Kind kind, java.util.List<Condition> given) {
        // a chain of one combination stays one node of many parts.
        java.util.List<Condition> parts = new java.util.ArrayList<>();
        for (Condition part : given) {
            if (part.kind == kind && kind != Kind.NOT) parts.addAll(part.parts);
            else parts.add(part);
        }
        for (Condition part : parts) {
            if (!part.isState()) {
                throw new IllegalArgumentException(NOT_A_STATE.replace("{kind}",
                    article(part.kindName())));
            }
        }
        Condition c = new Condition(kind, null, 0.0);
        c.parts = java.util.List.copyOf(parts);
        return c;
    }

    /** "a progress", "an entered": a kind as the messages name it. */
    static String article(String kindName) {
        return ("aeiou".indexOf(Character.toLowerCase(kindName.charAt(0))) >= 0 ? "an " : "a ")
            + kindName;
    }

    // leaf factories

    /**
     * True once the robot has covered {@code fraction} of the distance along the current
     * leg's planned path: 0 leaving the previous waypoint, 1 arriving. The robot's place is
     * its foot point on the active plan. A replan back onto the planned path keeps reading
     * along that path, the stretch its connector skips read while the robot drives the
     * connector; a replan to a new path reads against the new plan, keeping the distance
     * already covered. A command it fired is not fired again. Rotation targets, aims and the editor's markers place fractions the same way,
     * so a marker drawn halfway along the path fires halfway along the path.
     *
     * @param fraction fraction of distance along the leg's planned path, 0 to 1
     * @return a progress condition
     * @throws IllegalArgumentException if {@code fraction} is outside 0 to 1 or not finite
     */
    public static Condition progress(double fraction) {
        if (!Double.isFinite(fraction) || fraction < 0.0 || fraction > 1.0) {
            throw new IllegalArgumentException(
                "progress must be a fraction in [0, 1]; got " + fraction);
        }
        return new Condition(Kind.PROGRESS, null, fraction);
    }

    /**
     * True once the robot is within {@code distance} of the current leg's target. Distance
     * is the travel left along the planned path, never less than the straight line, so a
     * route that detours around an obstacle does not fire while the target is close across
     * it but far to drive. The plan is re-read every tick, so a replan moves the moment
     * with the path. A leg that starts within the distance fires on its first tick.
     *
     * @param distance travel left along the planned path to the leg's target; must be positive
     * @return a remaining condition
     * @throws IllegalArgumentException if {@code distance} is not finite and positive
     */
    public static Condition remaining(edu.wpi.first.units.measure.Distance distance) {
        return remaining(Objects.requireNonNull(distance, "distance")
            .in(edu.wpi.first.units.Units.Meters));
    }

    // Meters-keyed implementation behind the Distance overload.
    static Condition remaining(double meters) {
        if (!Double.isFinite(meters) || meters <= 0.0) {
            throw new IllegalArgumentException(
                "remaining distance must be finite and positive; got " + meters);
        }
        return new Condition(Kind.REMAINING, null, meters);
    }

    /**
     * True once {@code elapsed} has passed on the auto's clock. A Setlist's clock starts on
     * the auto's first loop and every route in it, nested Setlists included, counts from that
     * moment; a route run on its own counts from its own first loop. Whole-auto, not per-leg:
     * "five seconds in" means the same thing no matter which route or leg is driving, useful
     * for spinning up a shooter or committing to a fallback with the clock running out. A
     * moment that passed before its route started fires on that route's first tick.
     *
     * @param elapsed time on the auto's clock; must not be negative
     * @return a match-time condition
     * @throws IllegalArgumentException if {@code elapsed} is negative or not finite
     */
    public static Condition matchTime(edu.wpi.first.units.measure.Time elapsed) {
        return matchTime(Objects.requireNonNull(elapsed, "elapsed")
            .in(edu.wpi.first.units.Units.Seconds));
    }

    // Seconds-keyed implementation behind the Time overload.
    static Condition matchTime(double seconds) {
        if (!Double.isFinite(seconds) || seconds < 0.0) {
            throw new IllegalArgumentException(
                "match time must be finite and non-negative; got " + seconds);
        }
        return new Condition(Kind.MATCH_TIME, null, seconds);
    }

    /**
     * True once the robot passes a named pack element: an obstacle, terrain, region or avoid
     * zone. The element's bounding-box center is projected onto the leg's straight line, from
     * where the leg started to its target, and the condition holds once the robot's own
     * projection reaches it or the leg arrives, whichever comes first. An element that
     * projects behind the leg's start holds on the leg's first tick; one at or past the leg's
     * end holds only from the arrival.
     *
     * <p>A robot that arrives within tolerance stops short of its target, so the arrival is
     * what reaches an element in the last stretch of the leg or past its end. A
     * {@link Composer#run} trigger fires once, in declaration order with the triggers that
     * fire with it, and before the leg's {@code runAfter} commands. Building the route's
     * runtime prints a {@code [Tempo]} line for each trigger the arrival may fire. An
     * aim started on an element arms when a trigger on the same element fires, so it
     * steers while another required trigger holds the leg past its arrival.
     *
     * <p>A standalone {@link Replanner} sees no arrival. There an aim on an element at or past
     * the end, or closer to it than the config's default translation tolerance, arms once the
     * robot's projection comes within that tolerance of the end.
     *
     * @param markerName id of an obstacle, terrain, region or avoid zone in the loaded pack
     * @return a passed condition
     */
    public static Condition passed(String markerName) {
        Objects.requireNonNull(markerName, "markerName");
        return new Condition(Kind.PASSED, markerName, 0.0);
    }

    /**
     * fires when the robot crosses into a named zone. A leg starting inside the zone
     * does not fire this trigger; {@link #inside(String)} tests occupancy from tick zero.
     *
     * <p>checks the robot center against the pack's zone once per control tick,
     * detecting the crossing within one loop period.
     *
     * @param zoneName id of a {@code [[regions]]} entry in the loaded pack
     * @return an entered condition
     */
    public static Condition entered(String zoneName) {
        Objects.requireNonNull(zoneName, "zoneName");
        return new Condition(Kind.ENTERED, zoneName, 0.0);
    }

    /**
     * fires on the tick the robot <b>leaves</b> a named zone. The mirror of
     * {@link #entered(String)}: a leg that begins outside the zone and never enters it
     * never fires this.
     *
     * @param zoneName id of a {@code [[regions]]} entry in the loaded pack
     * @return an exited condition
     */
    public static Condition exited(String zoneName) {
        Objects.requireNonNull(zoneName, "zoneName");
        return new Condition(Kind.EXITED, zoneName, 0.0);
    }

    /**
     * True on every tick the robot is <b>inside</b> a named zone, including the very first
     * one: the state test next to {@link #entered(String)}'s crossing test.
     *
     * <p>this holds for as long as the robot is in the zone, where
     * {@link #entered(String)} fires only on the crossing into it: an aim that
     * must be live for a leg starting inside the zone, or a hook that must run whether
     * the robot drove in or was already there.
     *
     * @param zoneName id of a {@code [[regions]]} entry in the loaded pack
     * @return an inside condition
     */
    public static Condition inside(String zoneName) {
        Objects.requireNonNull(zoneName, "zoneName");
        return new Condition(Kind.INSIDE, zoneName, 0.0);
    }

    /**
     * True while an arbitrary robot-side predicate is true, polled on the robot every
     * control tick.
     *
     * @param predicate robot-code check read every control tick
     * @return a when condition
     */
    public static Condition when(java.util.function.BooleanSupplier predicate) {
        Objects.requireNonNull(predicate, "[Tempo] a when condition needs a predicate; got none");
        Condition c = new Condition(Kind.PREDICATE, null, 0.0);
        c.predicate = predicate;
        return c;
    }

    /**
     * Unconditionally true: an aim gated on it arms on the segment's first tick.
     *
     * @return an always condition
     */
    public static Condition always() {
        return new Condition(Kind.ALWAYS, null, 0.0);
    }

    /**
     * True while the robot's center is within {@code distance} of {@code point}, a straight
     * line on the field. The point is written as the route is authored and is mirrored with
     * the route when the route runs for the other alliance, as waypoints are.
     *
     * <p>once held, it stops holding beyond {@code distance} plus 5 cm or 5 percent of
     * {@code distance}, whichever is more.
     *
     * @param point field position, in the route's authored frame
     * @param distance straight-line radius around {@code point}; must be positive
     * @return a near condition
     * @throws IllegalArgumentException if {@code point} is not finite or {@code distance} is
     *     not finite and positive
     */
    public static Condition near(edu.wpi.first.math.geometry.Translation2d point,
            edu.wpi.first.units.measure.Distance distance) {
        Objects.requireNonNull(point, "point");
        return near(point.getX(), point.getY(), Objects.requireNonNull(distance, "distance")
            .in(edu.wpi.first.units.Units.Meters));
    }

    /**
     * {@link #near(edu.wpi.first.math.geometry.Translation2d, edu.wpi.first.units.measure.Distance)} at a pose's position.
     *
     * @param point field pose whose translation is the center; its rotation is ignored
     * @param distance straight-line radius around the pose's position; must be positive
     * @return a near condition
     */
    public static Condition near(edu.wpi.first.math.geometry.Pose2d point,
            edu.wpi.first.units.measure.Distance distance) {
        Objects.requireNonNull(point, "point");
        return near(point.getTranslation(), distance);
    }

    // meters-keyed implementation behind the WPILib overloads.
    static Condition near(double xM, double yM, double distanceM) {
        if (!Double.isFinite(xM) || !Double.isFinite(yM)) {
            throw new IllegalArgumentException("[Tempo] a near point must be finite; got ("
                + xM + ", " + yM + ")");
        }
        if (!Double.isFinite(distanceM) || distanceM <= 0.0) {
            throw new IllegalArgumentException(
                "[Tempo] a near distance must be finite and positive; got " + distanceM);
        }
        Condition c = new Condition(Kind.NEAR, null, distanceM);
        c.point = new com.tempo.internal.Point2d(xM, yM);
        return c;
    }

    /**
     * True while this condition and {@code other} both hold.
     *
     * @param other a state: near, inside, matchTime, when or a combination of them
     * @return a new combined condition
     * @throws IllegalArgumentException if either side is a moment on one leg
     */
    public Condition and(Condition other) {
        return combined(Kind.AND, java.util.List.of(this, Objects.requireNonNull(other, "other")));
    }

    /**
     * True while this condition holds and {@code check} returns true.
     *
     * @param check robot-code check read every control tick, as {@link #when}
     * @return a new combined condition
     * @throws IllegalArgumentException if this condition is a moment on one leg
     */
    public Condition and(java.util.function.BooleanSupplier check) {
        return and(when(check));
    }

    /**
     * True while this condition or {@code other} holds.
     *
     * @param other a state: near, inside, matchTime, when or a combination of them
     * @return a new combined condition
     * @throws IllegalArgumentException if either side is a moment on one leg
     */
    public Condition or(Condition other) {
        return combined(Kind.OR, java.util.List.of(this, Objects.requireNonNull(other, "other")));
    }

    /**
     * True while this condition holds or {@code check} returns true.
     *
     * @param check robot-code check read every control tick, as {@link #when}
     * @return a new combined condition
     * @throws IllegalArgumentException if this condition is a moment on one leg
     */
    public Condition or(java.util.function.BooleanSupplier check) {
        return or(when(check));
    }

    /**
     * True while this condition does not hold.
     *
     * @return a new negated condition
     * @throws IllegalArgumentException if this condition is a moment on one leg
     */
    public Condition not() {
        return combined(Kind.NOT, java.util.List.of(this));
    }

    /**
     * {@code state} as a Setlist run's runWhile on its route's first leg, continuing the watch
     * its connecting drive kept: the core's first test reports a state that does not hold, so
     * a command the connecting drive left running ends. {@code held} answers whether the
     * connecting drive's watch held as it handed over; the core starts the tree's near latches
     * there.
     */
    static Condition resumedWhile(Condition state, java.util.function.BooleanSupplier held) {
        Condition c = whileHolds(state);
        c.resume = true;
        c.resumeHeld = Objects.requireNonNull(held, "held");
        return c;
    }

    /**
     * the slot of a resumed runWhile's held check, numbering it after the tree's checks when
     * {@code slots} has not met it.
     */
    int resumeSlot(java.util.List<java.util.function.BooleanSupplier> slots) {
        return checkSlot(slots, resumeHeld);
    }

    /** The serializer and the runtime number checks by object identity in first-use order. */
    private static int checkSlot(java.util.List<java.util.function.BooleanSupplier> slots,
            java.util.function.BooleanSupplier check) {
        for (int i = 0; i < slots.size(); i++) {
            if (slots.get(i) == check) return i;
        }
        slots.add(check);
        return slots.size() - 1;
    }

    /** The slots this tree reads, with a resumed watch's held check numbered last. */
    long treeSlots(java.util.List<java.util.function.BooleanSupplier> slots) {
        if (kind == Kind.PREDICATE) return 1L << checkSlot(slots, predicate);
        long mask = 0;
        for (Condition part : parts) mask |= part.treeSlots(slots);
        if (resume) mask |= 1L << resumeSlot(slots);
        return mask;
    }

    /** whether this runWhile continues the watch of its run's connecting drive. */
    boolean resumes() {
        return resume;
    }

    /** {@code state} as a Setlist run's own once-trigger, carried by its first leg. */
    static Condition routeWide(Condition state) {
        Condition c = new Condition(Kind.ROUTE, null, 0.0);
        c.parts = java.util.List.of(Objects.requireNonNull(state, "condition"));
        return c;
    }

    /** {@code state} as a runWhile's leg carries it. */
    static Condition whileHolds(Condition state) {
        Objects.requireNonNull(state, "condition");
        if (!state.isState()) {
            throw new IllegalArgumentException(RUN_WHILE_STATE.replace("{kind}",
                article(state.kindName())));
        }
        Condition c = new Condition(Kind.WHILE, null, 0.0);
        c.parts = java.util.List.of(state);
        return c;
    }

    // tests/fixtures/api/conditions.json, messages.runWhileState
    static final String RUN_WHILE_STATE = "[Tempo] runWhile needs a condition that holds or"
        + " not at any moment: near, inside, matchTime, when or a combination of them; got"
        + " {kind} condition";

    /**
     * whether this condition holds or not at any moment, rather than marking one moment on a
     * leg: inside, near, matchTime, when, and their combinations.
     */
    boolean isState() {
        return switch (kind) {
            case INSIDE, PREDICATE, MATCH_TIME, NEAR, AND, OR, NOT -> true;
            default -> false;
        };
    }

    /**
     * whether this condition reaches the core only as a tree: a near, which has no leaf kind
     * of its own on the wire, and the and, or and not combinations.
     */
    boolean needsTree() {
        return switch (kind) {
            case NEAR, AND, OR, NOT -> true;
            default -> false;
        };
    }

    /** whether this is a runWhile's condition. */
    boolean isWhile() {
        return kind == Kind.WHILE;
    }

    /** the state a runWhile watches. */
    Condition watched() {
        return kind == Kind.WHILE ? parts.get(0) : this;
    }

    /** the condition kind the core reads: a tree goes down as {@code TREE}. */
    String wireKind() {
        return isTree() ? "TREE" : kind.name();
    }

    /** whether the core keeps this tree armed to the end of the route. */
    boolean routeWideTree() {
        return kind == Kind.WHILE || kind == Kind.ROUTE;
    }

    /**
     * the tree the core tests for a near, a combination, a runWhile or a Setlist run's own
     * state, in the route JSON's form. Each distinct {@link #when} check takes one slot, the
     * next one the first time {@code slots} meets it, so the robot code answers it in bit
     * {@code 63 - slot} of the loop's when bits.
     */
    com.google.gson.JsonObject tree(java.util.List<java.util.function.BooleanSupplier> slots) {
        com.google.gson.JsonObject node = new com.google.gson.JsonObject();
        switch (kind) {
            case NEAR -> {
                com.google.gson.JsonArray at = new com.google.gson.JsonArray();
                at.add(point.xM());
                at.add(point.yM());
                node.add("near", at);
                node.addProperty("distanceM", value);
            }
            case INSIDE -> node.addProperty("inside", name);
            case MATCH_TIME -> node.addProperty("matchTime", value);
            case PREDICATE -> node.addProperty("when", checkSlot(slots, predicate));
            case AND, OR -> {
                com.google.gson.JsonArray all = new com.google.gson.JsonArray();
                for (Condition part : parts) all.add(part.tree(slots));
                node.add(kind == Kind.AND ? "and" : "or", all);
            }
            case NOT -> node.add("not", parts.get(0).tree(slots));
            case WHILE, ROUTE -> {
                return parts.get(0).tree(slots);
            }
            default -> throw new IllegalStateException("[Tempo] " + kindName()
                + " is not a state the core tests every loop");
        }
        return node;
    }

    /** whether the core tests this condition as a tree: one that needs a tree, or a watch. */
    boolean isTree() {
        return needsTree() || kind == Kind.WHILE || kind == Kind.ROUTE;
    }

    /**
     * the kind a refusal names: the first near or inside in a combination, which ties it to a
     * route, else this condition's own kind.
     */
    String refusedKind() {
        for (Condition leaf : leaves()) {
            if (leaf.kind == Kind.NEAR || leaf.kind == Kind.INSIDE) return leaf.kind.name();
        }
        return kind.name();
    }

    /** this condition's leaves: itself, or the leaves of its parts. */
    java.util.List<Condition> leaves() {
        if (parts.isEmpty()) return java.util.List.of(this);
        java.util.List<Condition> all = new java.util.ArrayList<>();
        for (Condition part : parts) all.addAll(part.leaves());
        return all;
    }

    // package-visible accessors (route serializer and per-tick evaluators)

    /** this condition as text two conditions share exactly when they fire alike. */
    String fingerprint() {
        if (!parts.isEmpty()) {
            StringBuilder text = new StringBuilder(kind.name()).append('(');
            for (Condition part : parts) text.append(part.fingerprint()).append(',');
            return text.append(')').toString();
        }
        String test = predicate == null ? "" : com.tempo.internal.AutoRegistry.identity(predicate);
        String at = point == null ? "" : point.xM() + "," + point.yM();
        return kind + ":" + name + ":" + value + ":" + test + at;
    }

    Kind kind() {
        return kind;
    }

    /** the kind's name as the factory spells it: {@code matchTime}, {@code progress}. */
    String kindName() {
        String[] words = kind.name().toLowerCase(java.util.Locale.ROOT).split("_");
        StringBuilder name = new StringBuilder(words[0]);
        for (int i = 1; i < words.length; i++) {
            name.append(Character.toUpperCase(words[i].charAt(0))).append(words[i].substring(1));
        }
        return name.toString();
    }

    String eventName() {
        return switch (kind) {
            case PASSED, ENTERED, EXITED, INSIDE -> name;
            default -> null;
        };
    }

    /**
     * True for the leaves {@link AimEvaluator} knows how to arm on. It has no
     * evaluation for progress, remaining or matchTime, so {@code aimTarget(...)} rejects
     * them at authoring time rather than leaving the aim unarmed;
     * {@code aimTarget(fraction, ...)} starts an aim at a fraction of the leg.
     */
    boolean armsRotation() {
        return switch (kind) {
            case ALWAYS, PREDICATE, PASSED, ENTERED, EXITED, INSIDE, NEAR, AND, OR, NOT -> true;
            default -> false;
        };
    }

    /**
     * fraction of the leg's distance along the path, only meaningful when {@link #kind()} is
     * {@code PROGRESS}.
     */
    double progressFraction() {
        return value;
    }

    /** Auto-clock seconds, only meaningful when {@link #kind()} is {@code MATCH_TIME}. */
    double matchTimeSeconds() {
        return value;
    }

    /** Distance to the target in meters, only meaningful when {@link #kind()} is {@code REMAINING}. */
    double remainingMeters() {
        return value;
    }

    /**
     * True for the leaves {@code run(...)} can fire a command on mid-leg.
     * {@link #always} arms an aim and has no moment to fire at, so {@code run}
     * rejects it at authoring time with the fix named.
     */
    boolean firesCommands() {
        return switch (kind) {
            case PROGRESS, MATCH_TIME, REMAINING, PASSED, ENTERED, EXITED, INSIDE, PREDICATE,
                NEAR, AND, OR, NOT -> true;
            default -> false;
        };
    }

    /** the host-side predicate, only meaningful when {@link #kind()} is {@code PREDICATE}. */
    java.util.function.BooleanSupplier predicate() {
        return predicate;
    }
}
