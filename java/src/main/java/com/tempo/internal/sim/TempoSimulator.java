package com.tempo.internal.sim;

import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import com.tempo.Alliance;
import com.tempo.internal.Point2d;
import com.tempo.Replanner;
import com.tempo.sim.Realism;
import com.tempo.Tempo;

import java.io.IOException;
import java.io.Writer;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

/**
 * Drives a simulated robot through a Tempo trajectory and records every
 * tick. Useful for visualizing what Tempo plans without needing a real
 * robot or WPILib simulator.
 *
 * <p>physics model: each tick, the simulator integrates the commanded
 * chassis speeds forward in time with the core's sim physics step (see
 * {@link Chassis}). It optionally adds Gaussian noise to
 * model real-world drift, since a noiseless simulated robot never crosses the
 * replanner's drift threshold.
 *
 * <p>Call {@link #run()} to execute the simulation. Call {@link #writeCsv(Path)}
 * to produce a CSV of the recorded frames; {@link #writeCsv} names its columns.
 * Import into Excel, matplotlib, or any plotting tool.
 *
 * <h2>Example</h2>
 * <pre>{@code
 * Tempo.configure(tempoConfig);
 * TempoSimulator sim = new TempoSimulator(
 *     new CorePose(1.5, 4.0, 0.0),
 *     new Point2d(8.5, 4.0),
 *     Alliance.BLUE);
 * sim.run();
 * sim.writeCsv(Path.of("sim-output.csv"));
 * }</pre>
 */
public final class TempoSimulator {

    private static final double TICK_S = 0.02; // 50 Hz
    private static final double MAX_DURATION_S = 30.0; // safety cap

    private final CorePose startPose;
    private final Point2d endPoint;
    private final Alliance alliance;
    private final edu.wpi.first.math.geometry.Rotation2d endHeading;
    private final double driftStdevPerTickM;
    private final Shove shove;

    private final List<Frame> frames = new ArrayList<>();

    private Realism realism = Realism.none();
    private CorePose finalTruePose;

    /** enable realism effects for the next {@link #run()}. Fluent; default is {@code none()}. */
    public TempoSimulator withRealism(Realism realism) {
        if (realism == null) throw new IllegalArgumentException("realism must not be null");
        this.realism = realism;
        return this;
    }

    /**
     * final noise-free (physical) pose after {@link #run()}. With odometry noise active the
     * reported {@link #finalPose()} drifts off this; in perfect mode they are equal.
     */
    public CorePose truePose() {
        return finalTruePose != null ? finalTruePose : startPose;
    }

    public TempoSimulator(CorePose startPose, Point2d endPoint, Alliance alliance) {
        this(startPose, endPoint, alliance, (edu.wpi.first.math.geometry.Rotation2d) null, 0.0);
    }

    /**
     * @param driftStdevPerTickM Gaussian noise standard deviation per tick.
     *                           typical real-world drift is 0.002-0.01; 0
     *                           means a perfect simulated robot.
     */
    public TempoSimulator(
        CorePose startPose,
        Point2d endPoint,
        Alliance alliance,
        edu.wpi.first.math.geometry.Rotation2d endHeading,
        double driftStdevPerTickM
    ) {
        this(startPose, endPoint, alliance, endHeading, driftStdevPerTickM, null);
    }

    /**
     * @param shove One-time positional disturbance injected mid-run (a "kick"),
     *              or {@code null} for none. Used to demonstrate the replanner
     *              recovering: see {@code ShoveRecoveryTest}.
     */
    public TempoSimulator(
        CorePose startPose,
        Point2d endPoint,
        Alliance alliance,
        edu.wpi.first.math.geometry.Rotation2d endHeading,
        double driftStdevPerTickM,
        Shove shove
    ) {
        this.startPose = startPose;
        this.endPoint = endPoint;
        this.alliance = alliance;
        this.endHeading = endHeading;
        this.driftStdevPerTickM = driftStdevPerTickM;
        this.shove = shove;
    }

    /**
     * execute the simulation. Ticks the replanner at 50 Hz, integrates the
     * commanded chassis speeds to advance the simulated pose, and records
     * one frame per tick. Stops when the replanner reports complete or
     * after 30 seconds (safety cap).
     */
    public void run() {
        frames.clear();

        try (Replanner replanner = Replanner.build(
                Tempo.pack(), Tempo.config(), alliance, endHeading, startPose.toWpi(),
                new edu.wpi.first.math.geometry.Translation2d(endPoint.xM(), endPoint.yM()), 0.0)) {

            CorePose truePose = startPose;
            double odomDx = 0.0, odomDy = 0.0, odomDh = 0.0;
            Chassis chassis = new Chassis();
            // legacy drift RNG: seed and call-order must remain identical to the
            // original for perfect mode (Realism.none()) to be bit-identical.
            java.util.Random rng = new java.util.Random(42); // deterministic
            // separate stream for realism effects; never interleaved with rng.
            java.util.Random realismRng = new java.util.Random(realism.seed());
            boolean shoved = false;

            double t = 0.0;
            while (t <= MAX_DURATION_S) {
                // reported pose: truePose plus the accumulated odometry error.
                CorePose reported = new CorePose(
                    truePose.xM() + odomDx, truePose.yM() + odomDy, truePose.headingRad() + odomDh);

                // measure tracking error before tick(): tick() runs the replan
                // check first, so reading the error afterward samples the
                // freshly-replanned trajectory and hides a disturbance spike.
                double trackErr = replanner.trackingErrorM(reported.toWpi(), t);
                CoreSpeeds cmd = CoreSpeeds.of(replanner.tick(reported.toWpi(), t));

                boolean complete = replanner.isComplete(t);
                frames.add(new Frame(t, reported, cmd, trackErr, complete));

                if (complete) {
                    break;
                }

                // compute the effective loop period (jitter is a realism effect).
                double dt = TICK_S;
                if (realism.loopJitterSigmaS() > 0) {
                    dt = Math.max(0.005, TICK_S + realismRng.nextGaussian() * realism.loopJitterSigmaS());
                }

                chassis.step(cmd.vxMps(), cmd.vyMps(), cmd.omegaRadPs(), truePose.headingRad(),
                    dt, realism.motorLagTauS(), realism.accelLimitMps2());

                // legacy drift: rng x-then-y, every tick, regardless of value.
                double newX = truePose.xM() + chassis.vx * dt
                    + rng.nextGaussian() * driftStdevPerTickM;
                double newY = truePose.yM() + chassis.vy * dt
                    + rng.nextGaussian() * driftStdevPerTickM;
                double newH = truePose.headingRad() + chassis.omega * dt;

                // apply the one-time shove once the run reaches its trigger time.
                if (shove != null && !shoved && t >= shove.atTimeS()) {
                    newX += shove.dxM();
                    newY += shove.dyM();
                    shoved = true;
                }

                truePose = new CorePose(newX, newY, newH);

                // accumulate odometry noise (realism effect; separate RNG stream).
                if (realism.odomSigmaXyM() > 0 || realism.odomSigmaThetaRad() > 0) {
                    odomDx += realismRng.nextGaussian() * realism.odomSigmaXyM();
                    odomDy += realismRng.nextGaussian() * realism.odomSigmaXyM();
                    odomDh += realismRng.nextGaussian() * realism.odomSigmaThetaRad();
                }

                t += dt;
            }

            finalTruePose = truePose;
        }
    }

    /** Frames recorded during the last {@link #run()}. */
    public List<Frame> frames() {
        return List.copyOf(frames);
    }

    /** total simulated duration in seconds. */
    public double durationS() {
        if (frames.isEmpty()) return 0.0;
        return frames.get(frames.size() - 1).timeS;
    }

    /** final simulated pose. */
    public CorePose finalPose() {
        if (frames.isEmpty()) return startPose;
        return frames.get(frames.size() - 1).actualPose;
    }

    /** maximum tracking error observed during the run. */
    public double maxTrackingErrorM() {
        return frames.stream().mapToDouble(f -> f.trackingErrorM).max().orElse(0.0);
    }

    /**
     * write a CSV of the recorded frames. Columns:
     * {@code time_s, actual_x, actual_y, actual_h, commanded_vx, commanded_vy,
     * commanded_omega, tracking_error, complete}.
     */
    public void writeCsv(Path path) throws IOException {
        try (Writer w = Files.newBufferedWriter(path)) {
            w.write("time_s,actual_x,actual_y,actual_h,commanded_vx,commanded_vy,"
                + "commanded_omega,tracking_error,complete\n");
            for (Frame f : frames) {
                w.write(String.format(
                    "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%d%n",
                    f.timeS,
                    f.actualPose.xM(), f.actualPose.yM(), f.actualPose.headingRad(),
                    f.command.vxMps(), f.command.vyMps(), f.command.omegaRadPs(),
                    f.trackingErrorM,
                    f.complete ? 1 : 0));
            }
        }
    }

    /**
     * the simulated chassis between ticks: its achieved field-frame velocity and turn rate.
     *
     * <p>each {@link #step} is the core's sim physics step ({@code rust/core/src/sim_physics.rs}):
     * the robot-frame command turns into the field frame at the heading the tick starts from,
     * the first-order motor lag and the acceleration clamp act on that field-frame velocity,
     * and a non-finite command component is a stop on its axis. A robot spinning while it
     * holds a constant field velocity is therefore not accelerating. The caller integrates
     * the pose with forward Euler from {@link #vx}, {@link #vy} and {@link #omega}.
     */
    static final class Chassis {
        /** achieved velocity, field frame, m/s. */
        double vx;
        double vy;
        /** achieved turn rate, rad/s. */
        double omega;

        void step(double cmdVx, double cmdVy, double cmdOmega, double headingRad, double dt,
                double motorLagTauS, double accelLimitMps2) {
            double robotVx = Double.isFinite(cmdVx) ? cmdVx : 0.0;
            double robotVy = Double.isFinite(cmdVy) ? cmdVy : 0.0;
            double turn = Double.isFinite(cmdOmega) ? cmdOmega : 0.0;
            double cos = Math.cos(headingRad);
            double sin = Math.sin(headingRad);
            double fieldVx = robotVx * cos - robotVy * sin;
            double fieldVy = robotVx * sin + robotVy * cos;

            double prevVx = vx, prevVy = vy;
            if (motorLagTauS > 0) {
                double alpha = 1.0 - Math.exp(-dt / motorLagTauS);
                vx += (fieldVx - vx) * alpha;
                vy += (fieldVy - vy) * alpha;
                omega += (turn - omega) * alpha;
            } else {
                vx = fieldVx;
                vy = fieldVy;
                omega = turn;
            }

            if (accelLimitMps2 > 0) {
                double dvx = vx - prevVx, dvy = vy - prevVy;
                double dv = Math.hypot(dvx, dvy);
                double maxDv = accelLimitMps2 * dt;
                if (dv > maxDv) {
                    double k = maxDv / dv;
                    vx = prevVx + dvx * k;
                    vy = prevVy + dvy * k;
                }
            }
        }
    }

    /**
     * a one-time positional disturbance ("kick") injected during {@link #run()}.
     * on the first tick at or after {@code atTimeS}, {@code (dxM, dyM)} is added
     * to the simulated field-frame pose; modeling a defender bump or wheel slip
     * so the replanner's recovery can be observed.
     */
    public record Shove(double atTimeS, double dxM, double dyM) {}

    /**
     * one recorded tick. {@code actualPose} is the <em>reported</em> pose fed to the replanner
     * (equal to the physical/true pose in perfect mode; drifts off it when odometry noise is
     * active via {@link Realism#odometryNoise}). The noise-free physical pose after the full
     * run is available via {@link TempoSimulator#truePose()}.
     */
    public record Frame(
        double timeS,
        CorePose actualPose,
        CoreSpeeds command,
        double trackingErrorM,
        boolean complete
    ) {}
}
