package com.tempo.wpi;

import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import java.lang.reflect.Proxy;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Consumer;

/** picks an option on a stock chooser the way a dashboard does, with no NetworkTables. */
final class ChooserPicks {
    private ChooserPicks() {}

    /**
     * select {@code name} through the "selected" property the chooser's initSendable publishes,
     * which fires its onChange.
     */
    @SuppressWarnings("unchecked")
    static <V> void pick(SendableChooser<V> chooser, String name) {
        AtomicReference<Consumer<String>> setter = new AtomicReference<>();
        SendableBuilder builder = (SendableBuilder) Proxy.newProxyInstance(
            SendableBuilder.class.getClassLoader(), new Class<?>[] {SendableBuilder.class},
            (proxy, method, args) -> {
                if (method.getName().equals("addStringProperty") && "selected".equals(args[0])) {
                    setter.set((Consumer<String>) args[2]);
                }
                Class<?> type = method.getReturnType();
                if (type == boolean.class) return false;
                if (type.isPrimitive() && type != void.class) return 0;
                return null;
            });
        chooser.initSendable(builder);
        setter.get().accept(name);
    }

    /** set the one {@code onChange} listener {@code chooser} keeps, as a team's code does. */
    static <V> void listen(SendableChooser<V> chooser, java.util.function.Consumer<Object> listener) {
        chooser.onChange(value -> listener.accept(value));
    }

    /** the option names {@code chooser} publishes to a dashboard, in order. */
    @SuppressWarnings("unchecked")
    static <V> java.util.List<String> published(SendableChooser<V> chooser) {
        AtomicReference<java.util.function.Supplier<String[]>> options = new AtomicReference<>();
        SendableBuilder builder = (SendableBuilder) Proxy.newProxyInstance(
            SendableBuilder.class.getClassLoader(), new Class<?>[] {SendableBuilder.class},
            (proxy, method, args) -> {
                if (method.getName().equals("addStringArrayProperty")
                        && "options".equals(args[0])) {
                    options.set((java.util.function.Supplier<String[]>) args[1]);
                }
                Class<?> type = method.getReturnType();
                if (type == boolean.class) return false;
                if (type.isPrimitive() && type != void.class) return 0;
                return null;
            });
        chooser.initSendable(builder);
        return java.util.List.of(options.get().get());
    }

    /** the command {@code routine} hands robot code, in the bundle's command type. */
    static Object commandOf(com.tempo.TempoCalibration.Routine routine) {
        return routine.command();
    }

    /** add an option of a team's own to {@code chooser}. */
    static <V> void add(SendableChooser<V> chooser, String name, V value) {
        chooser.addOption(name, value);
    }

    /** set {@code name} as the default of {@code chooser}, as a team's code does. */
    static <V> void setDefault(SendableChooser<V> chooser, String name, V value) {
        chooser.setDefaultOption(name, value);
    }
}
