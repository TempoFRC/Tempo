package com.tempo.internal;

import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * Tempo's internal robot-frame chassis velocity: {@code vxMps} forward, {@code vyMps} left
 * (the WPILib convention) and {@code omegaRadPs} counterclockwise. The public API takes and
 * returns WPILib {@link ChassisSpeeds}; this record is what the bindings exchange with the core.
 */
public record CoreSpeeds(double vxMps, double vyMps, double omegaRadPs) {

    /** the internal speeds of WPILib speeds, every component as it is. */
    public static CoreSpeeds of(ChassisSpeeds speeds) {
        return new CoreSpeeds(
            speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, speeds.omegaRadiansPerSecond);
    }

    /** these speeds as WPILib speeds. */
    public ChassisSpeeds toWpi() {
        return new ChassisSpeeds(vxMps, vyMps, omegaRadPs);
    }

    public static final CoreSpeeds ZERO = new CoreSpeeds(0.0, 0.0, 0.0);

    /** Linear speed (magnitude), in m/s. */
    public double linearSpeed() {
        return Math.sqrt(vxMps * vxMps + vyMps * vyMps);
    }

    @Override
    public String toString() {
        return String.format(
            "CoreSpeeds(vx=%.3fm/s, vy=%.3fm/s, ω=%.3frad/s)",
            vxMps, vyMps, omegaRadPs);
    }
}
