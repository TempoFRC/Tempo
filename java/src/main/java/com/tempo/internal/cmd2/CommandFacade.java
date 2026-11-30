package com.tempo.internal.cmd2;

import com.tempo.wpi.Warmable;
import com.tempo.wpi.WarmProgress;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.util.Set;

/** A Commands v2 command delegates its lifecycle to the shared runtime. */
public class CommandFacade extends Command implements Warmable, com.tempo.internal.commands.Lifecycle.Wrapper {
    protected final com.tempo.internal.commands.Lifecycle body;
    private final boolean requirementsReadLate;
    // the body's requirements as last copied into this command's, for a body that reads them late.
    private Set<Object> copiedRequirements;
    @Override public com.tempo.internal.commands.Lifecycle lifecycle() { return body; }

    public CommandFacade(com.tempo.internal.commands.Lifecycle body) {
        this.body = body;
        requirementsReadLate = body.requirementsReadLate();
        setName(body.getName());
        if (!requirementsReadLate) {
            addRequirements(body.getRequirements().stream().map(Adapter::requirement).toList());
        }
        body.exported(() -> this);
    }

    @Override public Set<Subsystem> getRequirements() {
        if (requirementsReadLate) {
            Set<Object> read = body.getRequirements();
            if (read != copiedRequirements) {
                copiedRequirements = read;
                // this read comes on the loop that starts the auto, where a first lambda would
                // link and cost a roboRIO tens of milliseconds.
                for (Object requirement : read) addRequirements(Adapter.requirement(requirement));
            }
        }
        return super.getRequirements();
    }

    @Override public void setName(String name) {
        super.setName(name);
        if (body != null) body.setName(name);
    }
    @Override public void initialize() {
        if (!requirementsReadLate) body.addRequirements(getRequirements());
        body.initialize();
    }
    @Override public void execute() { body.execute(); }
    @Override public void end(boolean interrupted) { body.end(interrupted); }
    @Override public boolean isFinished() { return body.isFinished(); }
    @Override public boolean runsWhenDisabled() { return body.runsWhenDisabled(); }
    @Override public InterruptionBehavior getInterruptionBehavior() {
        return body.getInterruptionBehavior() == com.tempo.internal.commands.Lifecycle.Interruption.CANCEL_INCOMING
            ? InterruptionBehavior.kCancelIncoming : InterruptionBehavior.kCancelSelf;
    }
    @Override public void warmup() { if (body instanceof Warmable warmable) warmable.warmup(); }
    @Override public WarmProgress warmProgress() {
        return body instanceof Warmable warmable ? warmable.warmProgress() : new WarmProgress(0, 0, false);
    }
}
