package com.tempo.wpi;

import java.util.Map;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.TunableRegistry;
import org.wpilib.tunable.Tunables;

/**
 * picks an option on WPILib 2027 beta-1's chooser the way a dashboard does: through a
 * tunables backend, WPILib's MockTunableBackend standing in for NetworkTables.
 *
 * <p>A dashboard pick writes the chooser's "selected" value, and the next registry update
 * runs the chooser's onChange. {@code Selectable.setDefault} changes only the answer given
 * while nothing is selected and runs no onChange, so it does not model a pick.
 */
final class ChooserPicks {
    private ChooserPicks() {}

    private static final String PREFIX = "/tempoTestPicks";
    private static final MockTunableBackend BACKEND = new MockTunableBackend();
    private static final Map<Selectable<?>, String> PATHS = new java.util.IdentityHashMap<>();

    /** make {@code name} the chooser's selection, as a dashboard would, and run its onChange. */
    static synchronized <V> void pick(Selectable<V> chooser, String name) {
        BACKEND.setValue(publishedAt(chooser) + "/selected", name);
        TunableRegistry.update();
    }

    /** the option names {@code chooser} publishes to a dashboard, in order. */
    static synchronized <V> java.util.List<String> published(Selectable<V> chooser) {
        String path = publishedAt(chooser);
        TunableRegistry.update();
        return java.util.List.of(BACKEND.getValue(path + "/options", String[].class));
    }

    private static <V> String publishedAt(Selectable<V> chooser) {
        if (TunableRegistry.getBackend(PREFIX) != BACKEND) {
            TunableRegistry.registerBackend(PREFIX, BACKEND);
            PATHS.clear();
        }
        String path = PATHS.get(chooser);
        if (path == null) {
            path = PREFIX + "/chooser" + PATHS.size();
            if (!Tunables.publish(path, chooser)) {
                throw new IllegalStateException("could not publish the chooser at " + path);
            }
            PATHS.put(chooser, path);
        }
        return path;
    }

    /** set the one {@code onChange} listener {@code chooser} keeps, as a team's code does. */
    static <V> void listen(Selectable<V> chooser, java.util.function.Consumer<Object> listener) {
        chooser.onChange((name, value) -> listener.accept(value));
    }

    /** the command {@code routine} hands robot code, in the bundle's command type. */
    static Object commandOf(com.tempo.TempoCalibration.Routine routine) {
        return routine.command();
    }

    /** add an option of a team's own to {@code chooser}. */
    static <V> void add(Selectable<V> chooser, String name, V value) {
        chooser.add(name, value);
    }

    /** set {@code name} as the default of {@code chooser}, as a team's code does. */
    static <V> void setDefault(Selectable<V> chooser, String name, V value) {
        chooser.addDefault(name, value);
    }
}
