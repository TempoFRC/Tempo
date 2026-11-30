package com.tempo.config;

import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.TrajectoryConstraints;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.function.UnaryOperator;

/**
 * test configs for what no public call states: limits, replanning and gains taken exactly as
 * given with no drive model, and a resolved copy with one of those values replaced.
 */
public final class TestConfigs {

    private static final double DEFAULT_TRANSLATION_TOLERANCE_M = 0.05;
    private static final double DEFAULT_ROTATION_TOLERANCE_RAD = Math.toRadians(3.0);

    private TestConfigs() {}

    /** one section of a config, applied to the config being built. */
    @FunctionalInterface
    public interface Part extends UnaryOperator<TempoConfig> {}

    /**
     * a new config with each part applied in order.
     *
     * @param parts the sections
     * @return the config
     */
    public static TempoConfig assemble(Part... parts) {
        TempoConfig config = new TempoConfig();
        for (Part part : parts) {
            config = part.apply(config);
        }
        return config;
    }

    public static TempoConfig exact(ReplanSettings replan, TrajectoryConstraints constraints,
            FollowerGains gains, RobotFootprint footprint) {
        return TempoConfig.exact(replan, constraints, gains, footprint,
            DEFAULT_TRANSLATION_TOLERANCE_M, DEFAULT_ROTATION_TOLERANCE_RAD);
    }

    public static TempoConfig exact(ReplanSettings replan, TrajectoryConstraints constraints,
            FollowerGains gains, RobotFootprint footprint, double translationToleranceM,
            double rotationToleranceRad) {
        return TempoConfig.exact(replan, constraints, gains, footprint, translationToleranceM,
            rotationToleranceRad);
    }

    public static TempoConfig exact(ModuleConfigs module, double massKg, Translation2d[] offsets,
            ReplanSettings replan, FollowerGains gains) {
        return TempoConfig.exactHardware(module, massKg, offsets, replan, gains, null);
    }

    public static TempoConfig exact(ModuleConfigs module, double massKg, Translation2d[] offsets,
            ReplanSettings replan, FollowerGains gains, RobotFootprint footprint) {
        return TempoConfig.exactHardware(module, massKg, offsets, replan, gains, footprint);
    }

    public static TempoConfig withConstraints(TempoConfig config, TrajectoryConstraints limits) {
        return config.replacingConstraints(limits);
    }

    public static TempoConfig withGains(TempoConfig config, FollowerGains gains) {
        return config.replacingGains(gains);
    }

    public static TempoConfig withReplanSettings(TempoConfig config, ReplanSettings replan) {
        return config.replacingReplan(replan);
    }

    /** the footprint a rectangular frame and bumpers resolve to. */
    public static RobotFootprint framed(double widthM, double lengthM, BumperConfigs bumpers) {
        return RobotFootprint.framed(widthM, lengthM, bumpers);
    }
}
