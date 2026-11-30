package com.tempo;

import com.tempo.Composer.SegmentSpec;
import com.tempo.internal.commands.Lifecycle;

import java.util.ArrayList;
import java.util.List;

/**
 * Build-time footprint inference using the editor's safe-envelope sticky walk
 * (spec §4.2). For each segment whose extension is none(), the effective extension is computed from
 * the bound commands attached to it, carrying sticky state forward: {@code runBefore} commands
 * before the drive, {@code run} and {@code runWhile} commands during it, and {@code runAfter}
 * commands after it. A {@code runOnFailure} command is not walked, so its effect changes no
 * footprint. An explicitly-set (non-none) extension wins and seeds the sticky state.
 */
final class ExtensionInference {
    private ExtensionInference() {}

    static List<SegmentSpec> inferSegmentExtensions(List<SegmentSpec> specs, CommandRegistry registry) {
        List<SegmentSpec> out = new ArrayList<>(specs.size());
        // Command-effect sticky state, walked INDEPENDENTLY of each segment's own explicit extension.
        // (The Composer already carries explicit `.extension(...)` forward via its sticky; a segment's
        // explicit non-none extension wins, and this command walk fills the rest.)
        RobotExtension sticky = RobotExtension.none();
        for (SegmentSpec spec : specs) {
            // before-phase set/clear land before the drive
            for (Lifecycle c : spec.runBefore()) {
                CommandRegistry.ResolvedEffect r = registry.effectFor(c);
                if (r == null) continue;
                if (r.kind() == CommandEffect.Kind.SET) sticky = r.ext();
                else if (r.kind() == CommandEffect.Kind.CLEAR) sticky = RobotExtension.none();
            }
            // planning footprint = sticky, unioned with every during/at set or whileRunning
            // effect active this segment
            List<Lifecycle> duringCmds = during(spec);
            RobotExtension commandExt = sticky;
            for (Lifecycle c : duringCmds) {
                CommandRegistry.ResolvedEffect r = registry.effectFor(c);
                if (r != null && (r.kind() == CommandEffect.Kind.SET || r.kind() == CommandEffect.Kind.WHILE_RUNNING)) {
                    commandExt = commandExt.union(r.ext());
                }
            }
            // explicit (non-none) extension wins; else the inferred command extension. Keep the
            // original spec untouched when the value is unchanged (byte-identity for effect-free autos).
            RobotExtension finalExt = spec.extension().isNone() ? commandExt : spec.extension();
            out.add(finalExt.equals(spec.extension()) ? spec : spec.withExtension(finalExt));
            // during/at sticky writes persist before after writes: an after-phase command runs
            // once the drive completes, so its write is later and wins for the next segment.
            // The conformance fixtures pin this order.
            for (Lifecycle c : duringCmds) {
                CommandRegistry.ResolvedEffect r = registry.effectFor(c);
                if (r == null) continue;
                if (r.kind() == CommandEffect.Kind.SET) sticky = r.ext();
                else if (r.kind() == CommandEffect.Kind.CLEAR) sticky = RobotExtension.none();
            }
            for (Lifecycle c : spec.runAfter()) {
                CommandRegistry.ResolvedEffect r = registry.effectFor(c);
                if (r == null) continue;
                if (r.kind() == CommandEffect.Kind.SET) sticky = r.ext();
                else if (r.kind() == CommandEffect.Kind.CLEAR) sticky = RobotExtension.none();
            }
        }
        return out;
    }

    // during-phase commands: the runDuring list plus all timed-trigger commands (at-phase).
    private static List<Lifecycle> during(SegmentSpec spec) {
        List<Lifecycle> list = new ArrayList<>(spec.runDuring());
        for (TimedTrigger t : spec.timedTriggers()) { if (t.lifecycle() != null) list.add(t.lifecycle()); }
        return list;
    }
}
