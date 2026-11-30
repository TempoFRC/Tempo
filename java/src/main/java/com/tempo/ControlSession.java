package com.tempo;

import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/** one initialized controller, owned by a driving leg. */
final class ControlSession {
    private PathFollower follower;
    private int leg = -1;
    private double revision;
    private double lastTime;
    private boolean paused;
    private long generation;

    CoreSpeeds compute(Control control, int nextLeg, CorePose pose, double nowS,
                        double elapsedS, CoreSpeeds suggested, double[] reference, int status) {
        if (follower != null && leg != nextLeg) end(false);
        if (status < 0) throw new IllegalStateException("[Tempo] custom-control reference unavailable");
        if (status == 0) {
            paused = true;
            return CoreSpeeds.ZERO;
        }
        // a stop of the core's own, within the leg's limits, with no reference to track
        if (status == 3) {
            paused = true;
            return suggested;
        }
        boolean first = follower == null;
        boolean reset = first || paused || revision != reference[6]
            || nowS <= lastTime || nowS - lastTime > 5.0;
        ControlContext ctx = new ControlContext(pose.toWpi(),
            new CorePose(reference[0], reference[1], reference[2]).toWpi(), reference[3], reference[4],
            suggested.toWpi(), elapsedS, nowS, reset ? 0.0 : nowS - lastTime, reference[5]);
        if (first) {
            long acquiredGeneration = generation;
            PathFollower acquired = control.hook();
            if (acquiredGeneration != generation) {
                acquired.end(true);
                return CoreSpeeds.ZERO;
            }
            follower = acquired;
            leg = nextLeg;
        }
        revision = reference[6];
        lastTime = nowS;
        paused = false;
        PathFollower active = follower;
        if (first) active.initialize(ctx);
        else if (reset) active.reset(ctx);
        if (active != follower) return CoreSpeeds.ZERO;
        ChassisSpeeds out = active.compute(ctx);
        if (active != follower) return CoreSpeeds.ZERO;
        if (out == null) return CoreSpeeds.ZERO;
        CoreSpeeds cmd = CoreSpeeds.of(out);
        if (!Double.isFinite(cmd.vxMps()) || !Double.isFinite(cmd.vyMps())
                || !Double.isFinite(cmd.omegaRadPs())) {
            throw new IllegalArgumentException("[Tempo] custom controller must return finite robot-relative speeds");
        }
        return status == 2 ? new CoreSpeeds(0.0, 0.0, cmd.omegaRadPs()) : cmd;
    }

    void end(boolean interrupted) {
        generation++;
        PathFollower ended = follower;
        follower = null;
        leg = -1;
        paused = false;
        if (ended != null) ended.end(interrupted);
    }

    int activeLeg() { return leg; }
}
