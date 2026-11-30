package com.tempo.internal.cmd2;

import com.tempo.internal.commands.Lifecycle;
import com.tempo.internal.commands.Lifecycles;
import com.tempo.internal.commands.Framework;
import com.tempo.internal.commands.LocalRequirement;
import java.util.IdentityHashMap;
import java.util.Map;
import java.util.Set;
import java.util.function.Consumer;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Subsystem;

/** Adapts neutral lifecycles to Commands v2 without changing its scheduling rules. */
public final class Adapter implements Framework {
    private static final Map<Object, Subsystem> localRequirements = new IdentityHashMap<>();
    private final Map<Runnable, Subsystem> markers = new IdentityHashMap<>();

    public boolean accepts(Object value) { return value instanceof edu.wpi.first.wpilibj2.command.Command; }
    public boolean acceptsRequirement(Object value) {
        return value instanceof Subsystem || value instanceof LocalRequirement;
    }
    public Lifecycle wrap(Object value) { return new External((edu.wpi.first.wpilibj2.command.Command) value); }

    public Object export(Lifecycle command) {
        Object source = command.source();
        if (source instanceof edu.wpi.first.wpilibj2.command.Command raw) return raw;
        Object existing = command.exported();
        if (existing != null) return existing;
        return command.exported(() -> new CommandFacade(command));
    }

    private edu.wpi.first.wpilibj2.command.Command nativeCommand(Lifecycle command) {
        return (edu.wpi.first.wpilibj2.command.Command) export(command);
    }
    private Lifecycle neutral(edu.wpi.first.wpilibj2.command.Command command) {
        if (command == null) return null;
        return command instanceof CommandFacade bridge ? bridge.body : Lifecycle.from(command);
    }
    public static synchronized Subsystem requirement(Object value) {
        if (value instanceof Subsystem subsystem) return subsystem;
        if (value instanceof LocalRequirement local) {
            return localRequirements.computeIfAbsent(value, ignored -> new Subsystem() {
                @Override public String getName() { return local.getName(); }
            });
        }
        throw new IllegalArgumentException("[Tempo] expected a Commands v2 subsystem; got "
            + value.getClass().getName());
    }
    public void schedule(Lifecycle command) { CommandScheduler.getInstance().schedule(nativeCommand(command)); }
    public void cancel(Lifecycle command) { CommandScheduler.getInstance().cancel(nativeCommand(command)); }
    public boolean isScheduled(Lifecycle command) {
        Object source = command.source();
        Object exported = source instanceof edu.wpi.first.wpilibj2.command.Command
            ? source : command.exported();
        return exported != null && CommandScheduler.getInstance().isScheduled(
            (edu.wpi.first.wpilibj2.command.Command) exported);
    }
    public boolean blocks(Lifecycle running, Lifecycle incoming) {
        return nativeCommand(running).getInterruptionBehavior()
            == edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior.kCancelIncoming;
    }
    public Lifecycle requiring(Object value) {
        return neutral(CommandScheduler.getInstance().requiring(requirement(value)));
    }
    public Lifecycle defaultCommand(Object value) {
        return neutral(CommandScheduler.getInstance().getDefaultCommand(requirement(value)));
    }
    public String requirementName(Object value) { return requirement(value).getName(); }
    public Object identity() { return CommandScheduler.getInstance(); }
    public void onCommandEnd(Consumer<Lifecycle> action) {
        CommandScheduler.getInstance().onCommandFinish(command -> action.accept(neutral(command)));
        CommandScheduler.getInstance().onCommandInterrupt(command -> action.accept(neutral(command)));
    }
    public void onCommandInitialize(Consumer<Lifecycle> action) {
        CommandScheduler.getInstance().onCommandInitialize(command -> action.accept(neutral(command)));
    }
    public void onLoopStart(Runnable action) {
        Subsystem marker = markers.computeIfAbsent(action, ignored -> new Subsystem() {
            @Override public void periodic() { action.run(); }
            @Override public String getName() { return "Tempo loop start"; }
        });
        CommandScheduler.getInstance().unregisterSubsystem(marker);
        CommandScheduler.getInstance().registerSubsystem(marker);
    }
    public Lifecycle group(Lifecycles.Group kind, Lifecycle[] members) {
        edu.wpi.first.wpilibj2.command.Command[] values = java.util.Arrays.stream(members)
            .map(this::nativeCommand).toArray(edu.wpi.first.wpilibj2.command.Command[]::new);
        var raw = switch (kind) {
            case SEQUENCE -> edu.wpi.first.wpilibj2.command.Commands.sequence(values);
            case PARALLEL -> edu.wpi.first.wpilibj2.command.Commands.parallel(values);
            case RACE -> edu.wpi.first.wpilibj2.command.Commands.race(values);
            case DEADLINE -> edu.wpi.first.wpilibj2.command.Commands.deadline(values[0],
                java.util.Arrays.copyOfRange(values, 1, values.length));
        };
        return Lifecycle.remember(raw, wrap(raw));
    }

    private static final class External extends Lifecycle {
        private final edu.wpi.first.wpilibj2.command.Command raw;
        private final Set<Object> requirements;
        External(edu.wpi.first.wpilibj2.command.Command raw) {
            this.raw = raw;
            requirements = Set.copyOf(raw.getRequirements());
        }
        @Override public Object source() { return raw; }
        @Override public String getName() { return raw.getName(); }
        @Override public Set<Object> getRequirements() { return requirements; }
        @Override public void initialize() { raw.initialize(); }
        @Override public void execute() { raw.execute(); }
        @Override public boolean isFinished() { return raw.isFinished(); }
        @Override public void end(boolean interrupted) { raw.end(interrupted); }
        @Override public boolean runsWhenDisabled() { return raw.runsWhenDisabled(); }
        @Override public Interruption getInterruptionBehavior() {
            return raw.getInterruptionBehavior() == edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior.kCancelIncoming
                ? Interruption.CANCEL_INCOMING : Interruption.CANCEL_SELF;
        }
    }
}
