package com.tempo.internal;

import java.util.function.Consumer;

/**
 * the logging consumers {@code TempoLogging} installed, one slot per item in the bit order of
 * {@code tests/fixtures/api/logging.json}, and the mask the core takes. A route command reads
 * the installed wiring once as each run starts, so what it calls on the loop never changes
 * during a run.
 */
public final class LogWiring {

    /** how many logging items there are. */
    public static final int ITEMS = 19;

    public static final int POSE = 0;
    public static final int PLANNED_POSE = 1;
    public static final int PATH = 2;
    public static final int TARGET = 3;
    public static final int ERROR = 4;
    public static final int SPEEDS = 5;
    public static final int PLANNED_SPEEDS = 6;
    public static final int REPLANS = 7;
    public static final int CONNECTS = 8;
    public static final int GIVE_UPS = 9;
    public static final int COMMANDS = 10;
    public static final int ROTATION_EVENTS = 11;
    public static final int ARRIVALS = 12;
    public static final int WARNINGS = 13;
    public static final int STATE = 14;
    public static final int ZONES = 15;
    public static final int TIMING = 16;
    public static final int PRE_PLAN = 17;
    public static final int CALIBRATION = 18;

    /** no consumer for any item. */
    public static final LogWiring NONE = new LogWiring(new Consumer<?>[ITEMS]);

    private static volatile LogWiring active = NONE;

    private final Consumer<?>[] consumers;
    private final int mask;

    /** a wiring of {@code consumers}, indexed by item, null where an item has none. */
    public LogWiring(Consumer<?>[] consumers) {
        if (consumers.length != ITEMS) {
            throw new IllegalArgumentException("one consumer slot per item; got " + consumers.length);
        }
        this.consumers = consumers.clone();
        int bits = 0;
        for (int i = 0; i < ITEMS; i++) {
            if (consumers[i] != null) {
                bits |= 1 << i;
            }
        }
        this.mask = bits;
    }

    /** the wiring installed now. */
    public static LogWiring active() {
        return active;
    }

    /** install {@code wiring}; route runs that start from now on read it. */
    public static void install(LogWiring wiring) {
        active = wiring == null ? NONE : wiring;
    }

    /** the items with a consumer, a bit each. */
    public int mask() {
        return mask;
    }

    /** whether {@code item} has a consumer. */
    public boolean has(int item) {
        return (mask & (1 << item)) != 0;
    }

    /** the consumer of {@code item}, or null. */
    @SuppressWarnings("unchecked")
    public <T> Consumer<T> consumer(int item) {
        return (Consumer<T>) consumers[item];
    }
}
