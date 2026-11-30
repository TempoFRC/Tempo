package com.tempo.wpi;

import com.tempo.FollowerGains;
import com.tempo.Tempo;
import com.tempo.TempoAuto;
import com.tempo.config.TempoConfig;
import com.tempo.internal.LiveConfig;
import java.util.function.Supplier;

/**
 * the follower gains a route command keeps its runtime on. A runtime starts on the gains its
 * route was built with, so a leg's own {@code Composer.gains(...)} stands until the configured
 * gains change; from then on the runtime takes each new value. Each command tracks what it
 * applied, so one run's change is not consumed by another.
 */
final class LiveGains {
    private final Supplier<FollowerGains> source;
    // whether this command samples the robot's live config: a throwaway route never reads the
    // robot's suppliers.
    private final boolean polls;
    private FollowerGains applied;

    /** the robot's configured gains, sampled from its live config. */
    LiveGains() {
        this(LiveGains::configured, true);
    }

    /** the gains {@code source} answers: a throwaway route's own, never the robot's. */
    LiveGains(Supplier<FollowerGains> source) {
        this(source, false);
    }

    private LiveGains(Supplier<FollowerGains> source, boolean polls) {
        this.source = source;
        this.polls = polls;
    }

    private static FollowerGains configured() {
        return Tempo.isReady() ? LiveConfig.gains() : null;
    }

    /** a run of {@code auto} starts: sample now, and apply what changed since it was built. */
    void reset(TempoAuto auto) {
        TempoConfig built = auto.coordination().builtConfig();
        applied = built != null ? built.gains() : null;
        if (polls) {
            LiveConfig.pollNow();
        }
        apply(auto);
    }

    /** one loop of the run at {@code nowS}: sample at most every 200 ms, and apply a change. */
    void update(TempoAuto auto, double nowS) {
        if (polls) {
            LiveConfig.poll(nowS);
        }
        apply(auto);
    }

    private void apply(TempoAuto auto) {
        FollowerGains value = source.get();
        if (value == null || value == applied) {
            return;
        }
        if (applied == null || !LiveConfig.sameGains(value, applied)) {
            auto.applyGains(value);
        }
        applied = value;
    }
}
