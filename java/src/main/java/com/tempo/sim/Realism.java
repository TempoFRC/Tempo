package com.tempo.sim;

/**
 * Realism configuration for a {@link SimRun} ({@link SimRun#withRealism}): first-order motor
 * lag, momentum (accel clamping), seeded odometry noise (reported pose drifts off the true
 * pose), and loop-time jitter. {@link #none()} (the default) reproduces the perfect integrator exactly. Immutable;
 * each wither returns a new instance.
 */
public final class Realism {

    private final double motorLagTauS;
    private final double accelLimitMps2;
    private final double odomSigmaXyM;
    private final double odomSigmaThetaRad;
    private final double loopJitterSigmaS;
    private final long seed;

    private Realism(double motorLagTauS, double accelLimitMps2, double odomSigmaXyM,
            double odomSigmaThetaRad, double loopJitterSigmaS, long seed) {
        this.motorLagTauS = motorLagTauS;
        this.accelLimitMps2 = accelLimitMps2;
        this.odomSigmaXyM = odomSigmaXyM;
        this.odomSigmaThetaRad = odomSigmaThetaRad;
        this.loopJitterSigmaS = loopJitterSigmaS;
        this.seed = seed;
    }

    /** all effects off: identical to the perfect integrator. The default. */
    public static Realism none() {
        return new Realism(0.0, 0.0, 0.0, 0.0, 0.0, 42L);
    }

    /** representative real-robot values: 100 ms motor lag, 6 m/s^2 accel, mild noise and jitter. */
    public static Realism typical() {
        return none().motorLagTau(0.10).accelLimit(6.0).odometryNoise(0.002, 0.001).loopJitter(0.002);
    }

    /** First-order lag time constant on commanded chassis speeds, seconds. 0 = off. */
    public Realism motorLagTau(double tauS) {
        require(tauS, "motorLagTau");
        return new Realism(tauS, accelLimitMps2, odomSigmaXyM, odomSigmaThetaRad, loopJitterSigmaS, seed);
    }

    /** Max translational acceleration, m/s^2. 0 = unlimited. */
    public Realism accelLimit(double mps2) {
        require(mps2, "accelLimit");
        return new Realism(motorLagTauS, mps2, odomSigmaXyM, odomSigmaThetaRad, loopJitterSigmaS, seed);
    }

    /** Per-tick Gaussian random-walk sigma on the reported pose (m, rad). 0 = off. */
    public Realism odometryNoise(double sigmaXyM, double sigmaThetaRad) {
        require(sigmaXyM, "odometryNoise sigmaXy");
        require(sigmaThetaRad, "odometryNoise sigmaTheta");
        return new Realism(motorLagTauS, accelLimitMps2, sigmaXyM, sigmaThetaRad, loopJitterSigmaS, seed);
    }

    /** gaussian sigma on the loop period, seconds. 0 = fixed 20 ms. */
    public Realism loopJitter(double sigmaS) {
        require(sigmaS, "loopJitter");
        return new Realism(motorLagTauS, accelLimitMps2, odomSigmaXyM, odomSigmaThetaRad, sigmaS, seed);
    }

    /** seed for the realism noise streams (odometry + jitter). Same seed = identical run. */
    public Realism seed(long seed) {
        return new Realism(motorLagTauS, accelLimitMps2, odomSigmaXyM, odomSigmaThetaRad, loopJitterSigmaS, seed);
    }

    public double motorLagTauS() { return motorLagTauS; }
    public double accelLimitMps2() { return accelLimitMps2; }
    public double odomSigmaXyM() { return odomSigmaXyM; }
    public double odomSigmaThetaRad() { return odomSigmaThetaRad; }
    public double loopJitterSigmaS() { return loopJitterSigmaS; }
    public long seed() { return seed; }

    private static void require(double v, String name) {
        if (v < 0 || !Double.isFinite(v)) {
            throw new IllegalArgumentException(name + " must be finite and >= 0; got " + v);
        }
    }
}
