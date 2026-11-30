package com.tempo.internal;

import com.tempo.Auto;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import java.util.function.Consumer;

/**
 * the calls the registry makes on the season's stock chooser. WPILib 2026 and 2027 alpha-6 call
 * it {@code SendableChooser}; the 2027 alpha-7 build replaces this file with one over
 * {@code Selectable}, which spells the same calls {@code add}, {@code addDefault} and
 * {@code onChange}.
 */
final class Choosers {
    private Choosers() {}

    static SendableChooser<Auto> make() {
        return new SendableChooser<>();
    }

    static void add(SendableChooser<Auto> chooser, String name, Auto auto) {
        chooser.addOption(name, auto);
    }

    static void setDefault(SendableChooser<Auto> chooser, String name, Auto auto) {
        chooser.setDefaultOption(name, auto);
    }

    static Auto selected(SendableChooser<Auto> chooser) {
        return chooser.getSelected();
    }

    static void onChange(SendableChooser<Auto> chooser, Consumer<Auto> action) {
        chooser.onChange(action);
    }
}
