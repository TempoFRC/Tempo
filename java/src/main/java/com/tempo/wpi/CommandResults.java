package com.tempo.wpi;

import com.tempo.Tempo;
import com.tempo.internal.AutoRegistry;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.util.Objects;
import java.util.function.BiConsumer;
import java.util.function.Supplier;

/** Bundle-specific command return signatures for the shared authoring API. */
public final class CommandResults {
    private CommandResults() {}

    /** A command backed by a framework-neutral lifecycle. */
    public interface Value {
        com.tempo.internal.commands.Lifecycle lifecycle();
        default Command command() { return lifecycle().command(); }
    }

    /** A target-read failure's optional recovery. */
    public interface Recovery {
        com.tempo.internal.commands.Lifecycle lifecycle();
        default Command recovery() { return lifecycle() == null ? null : lifecycle().command(); }
    }

    /** Command lookup retains the installed framework's type. */
    public abstract static class Registry {
        protected abstract Object lookupCommand(String id);
        public Command get(String id) { return (Command) lookupCommand(id); }
    }

    /** The JVM warm-up command can be scheduled while disabled. */
    public abstract static class Warmup {
        public static Command warmupCommand() { return Tempo.warmupBody().command(); }
    }

    /** A team's own chooser of commands lists every named auto. */
    public abstract static class AutoOptions {
        /**
         * add every registered Setlist, Composer and calibration routine to {@code chooser}, in
         * registration order; autos registered later join as they register. Nothing is frozen:
         * each option is a command that reads its auto when it is scheduled or composed. The
         * chooser's selection is pre-planned while disabled, and its default and {@code onChange}
         * listener stay the team's.
         *
         * @param chooser the team's chooser of commands
         */
        public static void populate(SendableChooser<Command> chooser) {
            Objects.requireNonNull(chooser, "chooser");
            AutoRegistry.populate(chooser, (name, option) -> chooser.addOption(name, (Command) option),
                chooser::getSelected);
        }

        /**
         * {@link #populate(SendableChooser)} for a chooser that is not a stock one, such as
         * AdvantageKit's: {@code TempoAutos.populate(autos::addOption, autos::get)}.
         *
         * @param addOption adds one named option to the chooser
         * @param selected answers the chooser's selection
         */
        public static void populate(BiConsumer<String, Command> addOption,
                Supplier<Command> selected) {
            Objects.requireNonNull(addOption, "addOption");
            AutoRegistry.populate(addOption, (name, option) -> addOption.accept(name, (Command) option),
                selected);
        }
    }

    /** A capture command reads its pose and name when initialized. */
    public abstract static class PoseCapture extends PoseResults {
        protected PoseCapture(double x, double y, double radians) { super(x, y, radians); }
        public static Command captureCommand(Supplier<Pose2d> pose, Supplier<String> name) {
            return Pose.captureBody(pose, name).command();
        }
    }

    /** The drivetrain requirement retains its bundle type. */
    public interface DriveRequirement {
        Object driveRequirement();
        default Subsystem drive() { return com.tempo.internal.cmd2.Adapter.requirement(driveRequirement()); }
    }
}
