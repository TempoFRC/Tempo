package com.tempo.internal;

import com.tempo.Auto;
import java.util.function.Consumer;
import org.wpilib.tunable.Selectable;

/**
 * the calls the registry makes on the season's stock chooser: WPILib 2027 beta-1's
 * {@code Selectable}, which a robot publishes with {@code Tunables.publish(name, chooser)}.
 * Its {@code onChange} passes the option's name before its value.
 */
final class Choosers {
    private Choosers() {}

    static Selectable<Auto> make() {
        return new Selectable<>();
    }

    static void add(Selectable<Auto> chooser, String name, Auto auto) {
        chooser.add(name, auto);
    }

    static void setDefault(Selectable<Auto> chooser, String name, Auto auto) {
        chooser.addDefault(name, auto);
    }

    static Auto selected(Selectable<Auto> chooser) {
        return chooser.getSelected();
    }

    static void onChange(Selectable<Auto> chooser, Consumer<Auto> action) {
        chooser.onChange((name, auto) -> action.accept(auto));
    }
}
