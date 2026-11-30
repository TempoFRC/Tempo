package com.tempo.config;

import com.tempo.FollowerGains;
import com.tempo.internal.LiveConfig;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.function.DoubleConsumer;
import java.util.function.Supplier;

/**
 * the suppliers a config section was given in place of numbers, one per setting, each with the
 * check its plain form makes. A setting given a plain number later drops its supplier, so only
 * settings that are still live are sampled.
 */
final class LiveValues {

    /** throws where the plain form of a setting refuses {@code answer}. */
    interface Check {
        void accept(Object answer);
    }

    /** what a supplier that threw answered. */
    record Failed(String reason) {}

    private record Source(Supplier<?> supplier, Check check) {}

    /**
     * one value for each live setting, which a config resolves from without calling a supplier.
     * The loop only hands the arrays over; whoever builds the config reads them by name.
     */
    static final class Answers implements LiveConfig.Snapshot {
        private final String[] settings;
        private final Object[] answers;
        private final FollowerGains movedGains;
        private final boolean unchanged;
        private Map<String, Object> values;

        Answers(String[] settings, Object[] answers, FollowerGains movedGains,
                boolean unchanged) {
            this.settings = settings;
            this.answers = answers;
            this.movedGains = movedGains;
            this.unchanged = unchanged;
        }

        Object[] answers() {
            return answers;
        }

        private Map<String, Object> values() {
            if (values == null) {
                Map<String, Object> read = new HashMap<>(settings.length * 2);
                for (int i = 0; i < settings.length; i++) {
                    read.put(settings[i], answers[i]);
                }
                values = read;
            }
            return values;
        }

        boolean has(String setting) {
            return values().containsKey(setting);
        }

        double number(String setting) {
            return (Double) values().get(setting);
        }

        /** hand {@code setting}'s answer to its plain setter, where it is live. */
        void apply(String setting, DoubleConsumer setter) {
            Object answer = values().get(setting);
            if (answer != null) {
                setter.accept((Double) answer);
            }
        }

        @Override public FollowerGains gains() {
            return movedGains;
        }

        @Override public boolean unchanged() {
            return unchanged;
        }
    }

    private final Map<String, Source> sources = new LinkedHashMap<>();

    void set(String setting, Supplier<?> source, Check check) {
        sources.put(setting, new Source(Objects.requireNonNull(source, setting),
            Objects.requireNonNull(check, setting)));
    }

    void clear(String setting) {
        sources.remove(setting);
    }

    void addAll(LiveValues other) {
        sources.putAll(other.sources);
    }

    boolean isEmpty() {
        return sources.isEmpty();
    }

    /** the live settings, in the order every answer array holds them. */
    String[] settings() {
        return sources.keySet().toArray(new String[0]);
    }

    /** the checks of the live settings, in the order of {@link #settings()}. */
    Check[] checks() {
        List<Check> out = new ArrayList<>(sources.size());
        for (Source source : sources.values()) {
            out.add(source.check());
        }
        return out.toArray(new Check[0]);
    }

    /** the suppliers of the live settings, in the order of {@link #settings()}. */
    Supplier<?>[] suppliers() {
        List<Supplier<?>> out = new ArrayList<>(sources.size());
        for (Source source : sources.values()) {
            out.add(source.supplier());
        }
        return out.toArray(new Supplier<?>[0]);
    }

    /** every live setting's current value, for a config being resolved; a failure throws. */
    Object[] sample() {
        Object[] out = new Object[sources.size()];
        int i = 0;
        for (Source source : sources.values()) {
            Object answer = source.supplier().get();
            source.check().accept(answer);
            out[i++] = answer;
        }
        return out;
    }

    /** the number {@code answer} holds, for a check. */
    static double number(Object answer) {
        return (Double) answer;
    }
}
