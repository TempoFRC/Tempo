package com.tempo;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * what a {@link PathFollower custom control} receives each tick.
 *
 * <p>Tempo supplies the planned pose and field-frame velocity alongside the
 * measured robot pose. A custom controller turns these into robot-frame
 * {@link ChassisSpeeds}. Robot pose and setpoint heading are field-relative;
 * the setpoint heading includes active terrain and reactive rotation targets.
 *
 * <p>{@link #suggested()} is the command Tempo's own controller computed this tick.
 * a {@link Control#thenFilter filter} edits it; a full {@link Control#custom custom}
 * controller may ignore it and compute its own.
 *
 * @param robotPose      the robot's actual field-frame pose this tick
 * @param setpointPose   the planned position and commanded robot heading
 * @param setpointVxMps  planned field-frame X velocity (m/s)
 * @param setpointVyMps  planned field-frame Y velocity (m/s)
 * @param suggested      the robot-frame command Tempo's own controller produced
 * @param elapsedS       seconds since this leg started driving
 * @param timestampS     the runtime clock used for this tick
 * @param dtS            seconds since the preceding accepted controller tick; zero after reset
 * @param setpointOmegaRadPs planned heading rate in rad/s; zero for a held/overridden heading
 */
public record ControlContext(
    Pose2d robotPose,
    Pose2d setpointPose,
    double setpointVxMps,
    double setpointVyMps,
    ChassisSpeeds suggested,
    double elapsedS,
    double timestampS,
    double dtS,
    double setpointOmegaRadPs
) {
    public ControlContext(Pose2d robotPose, Pose2d setpointPose, double setpointVxMps,
                          double setpointVyMps, ChassisSpeeds suggested, double elapsedS) {
        this(robotPose, setpointPose, setpointVxMps, setpointVyMps, suggested, elapsedS,
             0.0, 0.0, 0.0);
    }
    /** time since this leg started driving. */
    public edu.wpi.first.units.measure.Time elapsed() {
        return edu.wpi.first.units.Units.Seconds.of(elapsedS);
    }
}
