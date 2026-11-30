package com.tempo;

import com.tempo.internal.AutoRegistry;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import java.util.List;
import java.util.Objects;
import java.util.function.Supplier;
import java.util.function.UnaryOperator;
import java.util.regex.Pattern;

/**
 * every named auto, and a stock WPILib chooser of them.
 *
 * <p>A named auto registers itself as it is made: {@code Setlist.named("Two Piece")}, or a route
 * written {@code Composer.named("Taxi").startAt(...)}. An unnamed Composer never registers
 * itself. Autos may live anywhere: fields, constants, a class of their own; build each once. An
 * auto built again under its name is dropped when it is the same, with hooks that are the same
 * objects, the next time the registry is read, a chooser is built or the disabled pre-planning
 * loop runs. An auto that is not the same is refused by a call made before Tempo has seen the
 * robot enabled. The robot loop throws nothing, and nothing throws once Tempo has seen it:
 * the clash is printed once for the name and the first auto keeps the name.
 *
 * <pre>{@code
 * SendableChooser<Auto> autos = TempoAutos.chooser();
 * SmartDashboard.putData("Auto", autos);
 *
 * // command-based
 * public void autonomousInit() {
 *     Auto auto = autos.getSelected();
 *     if (auto != null) auto.schedule();
 * }
 *
 * // without the command scheduler
 * public void autonomousInit() {
 *     Auto auto = autos.getSelected();
 *     if (auto != null) auto.start();
 * }
 * public void robotPeriodic() { Tempo.update(); }
 * public void disabledInit() { Tempo.stop(); }
 * }</pre>
 *
 * <p>The chooser has no default unless one is given, so an empty selection runs nothing. While
 * the robot is disabled, the auto picked on it is pre-planned: its route runtimes and plans are
 * built in the background and kept up to date, and picking another re-plans. The pre-planning
 * runs on the loop that runs the auto: the command scheduler's loop when the drivetrain was given
 * with its subsystem, {@link Tempo#update()} when it was given without one. Nothing else needs
 * wiring.
 *
 * <p>A team keeping its own chooser of commands lists every named auto beside its other autos
 * with {@code populate}, and the pick on it is pre-planned the same way:
 *
 * <pre>{@code
 * SendableChooser<Command> autos = new SendableChooser<>();
 * TempoAutos.populate(autos);
 * autos.addOption("Drive forward", driveForward);
 * SmartDashboard.putData("Auto", autos);
 *
 * public Command getAutonomousCommand() { return autos.getSelected(); }
 * }</pre>
 */
public final class TempoAutos extends com.tempo.wpi.CommandResults.AutoOptions {
    private TempoAutos() {}

    /** which registered autos a chooser lists: {@code only -> only.setlists().named("Comp.*")}. */
    public static final class Filter {
        private final boolean setlists;
        private final boolean composers;
        private final Pattern named;

        private Filter(boolean setlists, boolean composers, Pattern named) {
            this.setlists = setlists;
            this.composers = composers;
            this.named = named;
        }

        /**
         * Setlists, and Composers too when {@link #composers()} is also given.
         *
         * @return a new Filter that also keeps Setlists
         */
        public Filter setlists() {
            return new Filter(true, composers, named);
        }

        /**
         * named Composers, and Setlists too when {@link #setlists()} is also given.
         *
         * @return a new Filter that also keeps named Composers
         */
        public Filter composers() {
            return new Filter(setlists, true, named);
        }

        /**
         * autos whose whole name matches the regular expression {@code regex}.
         *
         * @param regex a {@link Pattern} regular expression the whole name must match
         * @return a new Filter that keeps only matching names
         */
        public Filter named(String regex) {
            return new Filter(setlists, composers, Pattern.compile(regex));
        }
    }

    /**
     * register {@code auto} under its own name: a Setlist's, or the name a Composer was given
     * with {@code named(...)}. Registering an auto that registered itself keeps it registered
     * when auto-registration is turned off.
     *
     * @param auto the auto to register
     */
    public static void register(Auto auto) {
        Objects.requireNonNull(auto, "auto");
        AutoRegistry.register(null, auto);
    }

    /**
     * register {@code auto} under {@code name}, which replaces the name it registered itself
     * under. An unnamed Composer registers this way.
     *
     * @param name the name the chooser shows and {@link #get(String)} finds
     * @param auto the auto to register
     */
    public static void register(String name, Auto auto) {
        Objects.requireNonNull(auto, "auto");
        AutoRegistry.register(name, auto);
    }

    /**
     * whether named autos register themselves; on by default. Turning it off removes every auto
     * that registered itself, so it may come before or after the autos are made, but before a
     * chooser is built.
     *
     * @param enabled whether named autos register themselves as they are made
     */
    public static void autoRegister(boolean enabled) {
        AutoRegistry.autoRegister(enabled);
    }

    /**
     * a chooser of every registered auto, in the order they registered, with no default.
     *
     * @return a new stock WPILib chooser for robot code to publish
     */
    public static SendableChooser<Auto> chooser() {
        return AutoRegistry.chooser(null, AutoRegistry.Filter.ALL);
    }

    /**
     * a chooser of every registered auto with {@code defaultAuto}, a registered one, selected.
     *
     * @param defaultAuto the registered auto selected until another is picked
     * @return a new stock WPILib chooser for robot code to publish
     */
    public static SendableChooser<Auto> chooser(Auto defaultAuto) {
        return AutoRegistry.chooser(Objects.requireNonNull(defaultAuto, "defaultAuto"),
            AutoRegistry.Filter.ALL);
    }

    /**
     * a chooser of the registered autos {@code only} keeps, with no default.
     *
     * @param only narrows an empty {@link Filter}, such as
     *     {@code only -> only.setlists().named("Comp.*")}
     * @return a new stock WPILib chooser for robot code to publish
     */
    public static SendableChooser<Auto> chooser(UnaryOperator<Filter> only) {
        Filter filter = Objects.requireNonNull(only, "only").apply(new Filter(false, false, null));
        Objects.requireNonNull(filter, "filter");
        return AutoRegistry.chooser(null,
            new AutoRegistry.Filter(filter.setlists, filter.composers, filter.named));
    }

    /**
     * the registered names, in the order they registered.
     *
     * @return the registered names
     */
    public static List<String> names() {
        return AutoRegistry.names();
    }

    /**
     * the auto registered under {@code name}, or null.
     *
     * @param name the name the auto registered under
     * @return the auto, or null when no auto has that name
     */
    public static Auto get(String name) {
        return AutoRegistry.get(name);
    }

    /**
     * every registered auto, in the order they registered.
     *
     * @return the registered autos
     */
    public static List<Auto> all() {
        return AutoRegistry.all();
    }

    /**
     * the auto picked now, which Tempo pre-plans while disabled: the selection of the chooser
     * picked on last, or what the {@link #prePlan(Supplier)} supplier answers. Null when nothing
     * is picked.
     *
     * @return the picked auto, or null
     */
    public static Auto selected() {
        return AutoRegistry.selected();
    }

    /**
     * pre-plan what {@code pick} answers while the robot is disabled, as a Tempo chooser's pick
     * is: for a chooser robot code builds itself, {@code TempoAutos.prePlan(myChooser::getSelected)}.
     * It warms the pick even where {@code PlanningConfigs.warmWhileDisabled(false)} turns a
     * chooser's pick warming off.
     *
     * @param pick answers the auto picked now, or null for none; read on the disabled loop
     */
    public static void prePlan(Supplier<Auto> pick) {
        AutoRegistry.prePlan(pick);
    }

    /** forget every auto, chooser and pick, and turn auto-registration back on: a test seam. */
    public static void resetForTesting() {
        AutoRegistry.resetForTesting();
    }
}
