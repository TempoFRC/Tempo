package com.tempo.wpi;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.function.Consumer;

/** The last command sent through one drivetrain binding, shared by its routes. */
final class DriveOutput implements Consumer<ChassisSpeeds> {
    private final Consumer<ChassisSpeeds> output;
    private double lastVx;
    private double lastVy;
    private double lastOmega;
    private boolean sent;

    private DriveOutput(Consumer<ChassisSpeeds> output) {
        this.output = java.util.Objects.requireNonNull(output, "output");
    }

    static DriveOutput wrap(Consumer<ChassisSpeeds> output) {
        return output instanceof DriveOutput recorded ? recorded : new DriveOutput(output);
    }

    @Override public void accept(ChassisSpeeds command) {
        double vx = command.vxMetersPerSecond;
        double vy = command.vyMetersPerSecond;
        double omega = command.omegaRadiansPerSecond;
        output.accept(command);
        lastVx = vx;
        lastVy = vy;
        lastOmega = omega;
        sent = true;
    }

    ChassisSpeeds last() { return sent ? new ChassisSpeeds(lastVx, lastVy, lastOmega) : null; }
}
