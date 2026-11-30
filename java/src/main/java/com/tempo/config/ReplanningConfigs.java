package com.tempo.config;

import com.tempo.ReplanMode;
import com.tempo.ReplanSettings;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Frequency;
import edu.wpi.first.units.measure.Time;
import java.util.Objects;
import java.util.function.DoubleSupplier;

/**
 * when and how Tempo replans. {@link TempoConfig#withReplanning(ReplanningConfigs)} takes it for
 * the robot and {@code Composer.replanning(...)} for a leg.
 *
 * <pre>{@code
 * new ReplanningConfigs()                // derived drift, <=10 Hz, 250 ms blend
 * ReplanningConfigs.off()                // never replan
 *
 * new ReplanningConfigs()
 *     .drift(Sensitivity.HIGH)           // or Sensitivity.LOW, or 0.4 m
 *     .rate(8)                           // default 10 Hz
 *     .blend(0.3)                        // default 250 ms
 *     .openingFirst(true)                // default false
 *     .mode(ReplanMode.NEW_PATH);        // default ReplanMode.REJOIN_PATH
 * }</pre>
 *
 * <p>{@link #drift(DoubleSupplier)}, {@link #rate(DoubleSupplier)} and
 * {@link #blend(DoubleSupplier)} take a plain SI supplier, such as a {@code LoggedTunableNumber}.
 * On the robot's config Tempo samples it at 5 Hz and the next route it builds uses it. On a leg
 * it is read when the route is built, and the built route keeps that value. What a leg does not
 * state follows the robot's config each time the route is built.
 *
 * <p>Where planning runs, on Tempo's helper threads or in the robot loop, is
 * {@link PlanningConfigs#inBackground(boolean)}.
 */
public final class ReplanningConfigs {

    // the settings a leg states; the rest inherit the robot's, including its rate limit and
    // opening-first choice.
    private static final int NAMED_THRESHOLD = 1;
    private static final int NAMED_RATE = 1 << 1;
    private static final int NAMED_BLEND = 1 << 2;
    private static final int NAMED_ASYNC = 1 << 3;
    private static final int NAMED_MODE = 1 << 4;

    static {
        com.tempo.internal.ConfigAccess.installReplanning(
            new com.tempo.internal.ConfigAccess.Replanning() {
                @Override public ReplanningConfigs copy(ReplanningConfigs config) {
                    return config.copy();
                }

                @Override public ReplanSettings seed(ReplanningConfigs config) {
                    return config.settings;
                }

                @Override public ReplanningConfigs readForRoute(ReplanningConfigs config) {
                    return config.sampledForLeg();
                }

                @Override public void readOnLoop(ReplanningConfigs config) {
                    config.readOnLoop();
                }

                @Override public boolean hasSuppliers(ReplanningConfigs config) {
                    return config.hasSuppliers();
                }
            });
    }

    private ReplanSettings settings;
    // scale of the threshold derived from arrival tolerance and robot size; null means the exact
    // threshold in settings stands.
    private Double scale;
    private int named;
    // a setting's supplier, in place of its number
    private DoubleSupplier driftSource;
    private DoubleSupplier rateSource;
    private DoubleSupplier blendSource;
    final LiveValues live = new LiveValues();
    // whether a failed read on a route has printed its line.
    private volatile boolean reportedFailure;
    // what the robot loop read ahead of a freeze on a helper thread; null before it has.
    private volatile LoopRead loopRead;

    /** one read of the suppliers: the settings it gave, and why any supplier failed. */
    private record LoopRead(ReplanningConfigs values, String failure) {}

    /**
     * Replan when tracking drift exceeds the derived threshold (arrival tolerance + robot size;
     * 0.25 m for a typical robot), at most every 100 ms (10 Hz), blending old to new route over
     * 250 ms, planning each leg whole.
     */
    public ReplanningConfigs() {
        this(ReplanSettings.defaults(), 1.0, 0);
    }

    private ReplanningConfigs(ReplanSettings settings, Double scale, int named) {
        this.settings = settings;
        this.scale = scale;
        this.named = named;
    }

    /**
     * never replan; follow the originally planned route to the end.
     *
     * @return a replanning config with replanning disabled
     */
    public static ReplanningConfigs off() {
        return new ReplanningConfigs(ReplanSettings.defaults().disabled(), null, 0);
    }

    ReplanningConfigs copy() {
        ReplanningConfigs out = new ReplanningConfigs(settings, scale, named);
        out.driftSource = driftSource;
        out.rateSource = rateSource;
        out.blendSource = blendSource;
        out.live.addAll(live);
        return out;
    }

    /** these settings with each live setting given its answer as a plain number. */
    ReplanningConfigs answered(LiveValues.Answers answers) {
        if (!hasSuppliers()) {
            return this;
        }
        ReplanningConfigs out = copy();
        answers.apply("replanning.drift", out::drift);
        answers.apply("replanning.rate", out::rate);
        answers.apply("replanning.blend", out::blend);
        return out;
    }

    /** these settings with each supplier read once and checked as its number would be. */
    ReplanningConfigs sampled() {
        if (driftSource == null && rateSource == null && blendSource == null) {
            return this;
        }
        ReplanningConfigs out = copy();
        if (driftSource != null) out.drift(driftSource.getAsDouble());
        if (rateSource != null) out.rate(rateSource.getAsDouble());
        if (blendSource != null) out.blend(blendSource.getAsDouble());
        return out;
    }

    private boolean hasSuppliers() {
        return driftSource != null || rateSource != null || blendSource != null;
    }

    /**
     * these settings as a route being built holds them. A supplier that throws or answers an
     * invalid value leaves its setting to the robot's config, and one line says so. Suppliers
     * run only on the robot loop: on a helper thread this takes what the loop read ahead of the
     * freeze, and with no such read every supplied setting is left to the robot's config.
     */
    private ReplanningConfigs sampledForLeg() {
        if (!hasSuppliers()) {
            return this;
        }
        LoopRead read;
        if (com.tempo.internal.Background.onHelper()) {
            read = loopRead;
            if (read == null) {
                read = new LoopRead(withoutSuppliers(),
                    "a replanning supplier on a route written off the robot loop is not read");
            }
        } else {
            read = readSuppliers();
        }
        if (read.failure() != null && !reportedFailure) {
            reportedFailure = true;
            if (!com.tempo.internal.TempoConsole.quiet()) {
                System.err.println("[Tempo] live config value ignored: " + read.failure());
            }
        }
        return read.values();
    }

    private void readOnLoop() {
        if (hasSuppliers()) {
            loopRead = readSuppliers();
        }
    }

    private LoopRead readSuppliers() {
        ReplanningConfigs out = copy();
        out.driftSource = null;
        out.rateSource = null;
        out.blendSource = null;
        String failure = null;
        if (driftSource != null) {
            failure = readInto(() -> out.drift(driftSource.getAsDouble()), out, NAMED_THRESHOLD,
                failure);
        }
        if (rateSource != null) {
            failure = readInto(() -> out.rate(rateSource.getAsDouble()), out, NAMED_RATE, failure);
        }
        if (blendSource != null) {
            failure = readInto(() -> out.blend(blendSource.getAsDouble()), out, NAMED_BLEND,
                failure);
        }
        return new LoopRead(out, failure);
    }

    // the first failure among the reads so far; a setting whose read fails is left unstated
    private static String readInto(Runnable read, ReplanningConfigs into, int setting,
            String failure) {
        try {
            read.run();
            return failure;
        } catch (RuntimeException rejected) {
            into.named &= ~setting;
            return failure != null ? failure : String.valueOf(rejected.getMessage());
        }
    }

    // these settings with every supplied setting left to the robot's config
    private ReplanningConfigs withoutSuppliers() {
        ReplanningConfigs out = copy();
        if (driftSource != null) out.named &= ~NAMED_THRESHOLD;
        if (rateSource != null) out.named &= ~NAMED_RATE;
        if (blendSource != null) out.named &= ~NAMED_BLEND;
        out.driftSource = null;
        out.rateSource = null;
        out.blendSource = null;
        return out;
    }

    Double scale() {
        return scale;
    }

    /**
     * how touchy the drift trigger is: {@link Sensitivity#HIGH} reroutes at half the derived
     * threshold, {@link Sensitivity#LOW} tolerates double.
     *
     * @param sensitivity the scale applied to the derived drift threshold
     * @return this {@code ReplanningConfigs}, for chaining
     */
    public ReplanningConfigs drift(Sensitivity sensitivity) {
        scale = Objects.requireNonNull(sensitivity, "sensitivity").scale();
        named &= ~NAMED_THRESHOLD;
        driftSource = null;
        live.clear("replanning.drift");
        return this;
    }

    /**
     * the exact drift that triggers a replan.
     *
     * @param meters tracking error that triggers a replan, in meters; finite and positive
     * @return this {@code ReplanningConfigs}, for chaining
     * @throws IllegalArgumentException if {@code meters} is not finite and positive
     */
    public ReplanningConfigs drift(double meters) {
        if (!Double.isFinite(meters) || meters <= 0) {
            throw new IllegalArgumentException("drift threshold must be positive; got " + meters);
        }
        settings = new ReplanSettings(settings.enabled(), meters, settings.minIntervalS(),
            settings.blendDurationS(), settings.asyncReplan(), settings.mode());
        scale = null;
        named |= NAMED_THRESHOLD;
        driftSource = null;
        live.clear("replanning.drift");
        return this;
    }

    /**
     * the exact drift that triggers a replan, read live from {@code meters}.
     *
     * @param meters supplies the tracking error that triggers a replan, in meters
     * @return this {@code ReplanningConfigs}, for chaining
     */
    public ReplanningConfigs drift(DoubleSupplier meters) {
        driftSource = Objects.requireNonNull(meters, "drift");
        scale = null;
        named |= NAMED_THRESHOLD;
        live.set("replanning.drift", meters::getAsDouble,
            answer -> new ReplanningConfigs().drift(LiveValues.number(answer)));
        return this;
    }

    /**
     * the exact drift that triggers a replan.
     *
     * @param drift tracking error that triggers a replan; finite and positive
     * @return this {@code ReplanningConfigs}, for chaining
     * @throws IllegalArgumentException if {@code drift} is not finite and positive
     */
    public ReplanningConfigs drift(Distance drift) {
        return drift(Objects.requireNonNull(drift, "drift").in(Units.Meters));
    }

    /**
     * the most replans per second. Default 10 Hz.
     *
     * @param hz the most replans per second; finite and positive
     * @return this {@code ReplanningConfigs}, for chaining
     * @throws IllegalArgumentException if {@code hz} is not finite and positive
     */
    public ReplanningConfigs rate(double hz) {
        if (!Double.isFinite(hz) || hz <= 0) {
            throw new IllegalArgumentException("replan rate must be positive; got " + hz + " Hz");
        }
        settings = new ReplanSettings(settings.enabled(), settings.trackingErrorThresholdM(),
            1.0 / hz, settings.blendDurationS(), settings.asyncReplan(), settings.mode());
        named |= NAMED_RATE;
        rateSource = null;
        live.clear("replanning.rate");
        return this;
    }

    /**
     * the most replans per second, read live from {@code hz}.
     *
     * @param hz supplies the most replans per second
     * @return this {@code ReplanningConfigs}, for chaining
     */
    public ReplanningConfigs rate(DoubleSupplier hz) {
        rateSource = Objects.requireNonNull(hz, "rate");
        named |= NAMED_RATE;
        live.set("replanning.rate", hz::getAsDouble,
            answer -> new ReplanningConfigs().rate(LiveValues.number(answer)));
        return this;
    }

    /**
     * the most replans per second.
     *
     * @param rate the most replans per second; finite and positive
     * @return this {@code ReplanningConfigs}, for chaining
     * @throws IllegalArgumentException if {@code rate} is not finite and positive
     */
    public ReplanningConfigs rate(Frequency rate) {
        return rate(Objects.requireNonNull(rate, "rate").in(Units.Hertz));
    }

    /**
     * how long the old route blends into the new one. Default 250 ms.
     *
     * @param seconds time over which the new route blends in, in seconds; finite and not
     *     negative, zero for no blend
     * @return this {@code ReplanningConfigs}, for chaining
     * @throws IllegalArgumentException if {@code seconds} is negative or not finite
     */
    public ReplanningConfigs blend(double seconds) {
        if (!Double.isFinite(seconds) || seconds < 0) {
            throw new IllegalArgumentException("blend duration must be >= 0; got " + seconds);
        }
        settings = new ReplanSettings(settings.enabled(), settings.trackingErrorThresholdM(),
            settings.minIntervalS(), seconds, settings.asyncReplan(), settings.mode());
        named |= NAMED_BLEND;
        blendSource = null;
        live.clear("replanning.blend");
        return this;
    }

    /**
     * how long the old route blends into the new one, read live from {@code seconds}.
     *
     * @param seconds supplies the blend time, in seconds
     * @return this {@code ReplanningConfigs}, for chaining
     */
    public ReplanningConfigs blend(DoubleSupplier seconds) {
        blendSource = Objects.requireNonNull(seconds, "blend");
        named |= NAMED_BLEND;
        live.set("replanning.blend", seconds::getAsDouble,
            answer -> new ReplanningConfigs().blend(LiveValues.number(answer)));
        return this;
    }

    /**
     * how long the old route blends into the new one.
     *
     * @param duration time over which the new route blends in; finite and not negative, zero
     *     for no blend
     * @return this {@code ReplanningConfigs}, for chaining
     * @throws IllegalArgumentException if {@code duration} is negative or not finite
     */
    public ReplanningConfigs blend(Time duration) {
        return blend(Objects.requireNonNull(duration, "duration").in(Units.Seconds));
    }

    /**
     * whether a leg whose path is longer than 8 m plans its first 3 m first, so the robot starts
     * driving while the rest is planned and arrives as a replan. Default {@code false}: each leg
     * is planned whole before it drives. The opening's plan differs from the whole leg's, so the
     * path driven differs too. A replay runtime, such as {@code SimRun}'s, and a standalone
     * {@code Replanner} also take that leg's replans from a worker instead of the tick. It never
     * moves planning onto or off the robot loop; that is
     * {@link PlanningConfigs#inBackground(boolean)}.
     *
     * @param enabled true to plan a long leg's opening before the rest
     * @return this {@code ReplanningConfigs}, for chaining
     */
    public ReplanningConfigs openingFirst(boolean enabled) {
        settings = settings.asyncReplan(enabled);
        named |= NAMED_ASYNC;
        return this;
    }

    /**
     * where a replan heads after the robot is pushed off its path.
     * {@link ReplanMode#REJOIN_PATH} (the default) plans back onto the planned path at the
     * nearest point ahead and follows it, so a path shaped on purpose, such as a sweep over game
     * pieces, is still driven; with no clear way back it drives a new path to the leg's end and
     * logs the {@code rejoin} warning. {@link ReplanMode#NEW_PATH} plans a new path straight to
     * the leg's end.
     *
     * @param mode where a replan heads; not null
     * @return this {@code ReplanningConfigs}, for chaining
     */
    public ReplanningConfigs mode(ReplanMode mode) {
        settings = settings.mode(Objects.requireNonNull(mode, "mode"));
        named |= NAMED_MODE;
        return this;
    }

    /**
     * where a replan heads after the robot is pushed off its path ({@link #mode(ReplanMode)}).
     *
     * @return the replan mode
     */
    public ReplanMode mode() {
        return settings.mode();
    }

    /**
     * whether a long leg plans its opening first ({@link #openingFirst(boolean)}).
     *
     * @return true if a long leg plans its opening first
     */
    public boolean openingFirst() {
        return settings.asyncReplan();
    }

    /**
     * runtime settings before derivation. The drift threshold is 0.25 m regardless of
     * {@link Sensitivity}; the resolved threshold depends on arrival tolerance and robot size.
     * See {@link #resolveAgainst(TempoConfig)} for a leg's settings and
     * {@code Tempo.config().replanSettings()} for the robot's settings.
     *
     * @return the settings as given, before derivation, with any supplier read now
     */
    public ReplanSettings settings() {
        return sampled().settings;
    }

    /**
     * what this config means on a leg of a route, resolved against the robot's config: the
     * {@link Sensitivity} scale applied to that robot's <em>derived</em> threshold, and every
     * setting not stated here inherited from the robot.
     *
     * <p>A leg's config overrides only the settings it states. A leg with
     * {@code new ReplanningConfigs()} therefore keeps the robot's derived threshold and its
     * opening-first choice, and {@code .drift(Sensitivity.HIGH)} scales that derived threshold.
     * A supplier is read now on the robot loop, and never on one of Tempo's helper threads. One
     * that throws or answers an invalid value leaves its setting to the robot and prints one
     * line.
     *
     * @param global the robot's config, or null to return {@link #settings()} unchanged
     * @return the settings for the leg
     */
    public ReplanSettings resolveAgainst(TempoConfig global) {
        ReplanningConfigs read = sampledForLeg();
        if (global == null) {
            return read.settings;
        }
        ReplanSettings robot = global.replanSettings();
        double threshold;
        if ((read.named & NAMED_THRESHOLD) != 0) {
            threshold = read.settings.trackingErrorThresholdM();
        } else if (read.scale != null) {
            threshold = robot.trackingErrorThresholdM() * read.scale;
        } else {
            threshold = robot.trackingErrorThresholdM();
        }
        return new ReplanSettings(
            read.settings.enabled(),
            threshold,
            (read.named & NAMED_RATE) != 0 ? read.settings.minIntervalS() : robot.minIntervalS(),
            (read.named & NAMED_BLEND) != 0
                ? read.settings.blendDurationS() : robot.blendDurationS(),
            (read.named & NAMED_ASYNC) != 0 ? read.settings.asyncReplan() : robot.asyncReplan(),
            (read.named & NAMED_MODE) != 0 ? read.settings.mode() : robot.mode());
    }
}
