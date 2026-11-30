package com.tempo.config;

import com.tempo.config.SwerveModules.SDS;
import com.tempo.config.SwerveModules.SdsMk4iGear;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import java.util.List;
import java.util.function.BiConsumer;
import java.util.function.DoubleSupplier;

/**
 * every setting that takes a supplier, each with a value, a second value and a value it refuses,
 * on one swerve robot that states all of them, so a test can walk the list.
 */
public final class TunableSettings {
    private TunableSettings() {}

    /** the module offsets of the robot every setting is stated on. */
    public static Translation2d[] offsets() {
        return new Translation2d[] {new Translation2d(0.3, 0.3), new Translation2d(0.3, -0.3),
            new Translation2d(-0.3, 0.3), new Translation2d(-0.3, -0.3)};
    }

    /** the groups of one config, built after a setting is applied to them. */
    public static final class Groups {
        /** the module, from a preset. */
        public final ModuleConfigs module =
            SDS.MK4i(SdsMk4iGear.L3, DCMotor.getKrakenX60Foc(1), 60.0).cof(1.2);
        /** the limits. */
        public final LimitsConfigs limits = new LimitsConfigs();
        /** the replanning settings. */
        public final ReplanningConfigs replanning = new ReplanningConfigs();
        /** the terrain caps. */
        public final TerrainConfigs terrain = new TerrainConfigs();
        /** the config the top-level settings are called on. */
        public TempoConfig top = new TempoConfig();

        /** the whole config. */
        public TempoConfig build() {
            return top.withModule(module)
                .withModuleOffsets(offsets())
                .withMass(55.0)
                .withFrame(0.7, 0.7)
                .withLimits(limits)
                .withReplanning(replanning)
                .withTerrain(terrain);
        }
    }

    /**
     * one tunable setting.
     *
     * @param name what a failure names it
     * @param value a value it accepts
     * @param changed a second value it accepts
     * @param invalid a value it refuses
     * @param gain whether it is a follower gain, which a running route takes and a warmed route
     *     keeps
     * @param number states the setting as a plain number
     * @param supplier states the setting as a supplier
     */
    public record Setting(String name, double value, double changed, double invalid, boolean gain,
            BiConsumer<Groups, Double> number, BiConsumer<Groups, DoubleSupplier> supplier) {
        /** the config stating this setting as the number {@code answer}. */
        public TempoConfig withNumber(double answer) {
            Groups groups = new Groups();
            number.accept(groups, answer);
            return groups.build();
        }

        /** the config stating this setting as {@code source}. */
        public TempoConfig withSupplier(DoubleSupplier source) {
            Groups groups = new Groups();
            supplier.accept(groups, source);
            return groups.build();
        }

        @Override public String toString() {
            return name;
        }
    }

    private static Setting setting(String name, double value, double changed, double invalid,
            BiConsumer<Groups, Double> number, BiConsumer<Groups, DoubleSupplier> supplier) {
        return new Setting(name, value, changed, invalid, false, number, supplier);
    }

    private static Setting gain(String name, double value, double changed,
            BiConsumer<Groups, Double> number, BiConsumer<Groups, DoubleSupplier> supplier) {
        return new Setting(name, value, changed, Double.NaN, true, number, supplier);
    }

    /** every tunable setting that takes a plain number. */
    public static List<Setting> all() {
        return List.of(
            gain("withPID translation", 6.0, 8.0,
                (g, v) -> g.top.withPID(v, 3.0),
                (g, s) -> g.top.withPID(s, () -> 3.0)),
            gain("withPID rotation", 4.0, 5.0,
                (g, v) -> g.top.withPID(3.0, v),
                (g, s) -> g.top.withPID(() -> 3.0, s)),
            setting("withTolerance translation", 0.06, 0.08, -1.0,
                (g, v) -> g.top.withTolerance(v, 0.05),
                (g, s) -> g.top.withTolerance(s, () -> 0.05)),
            setting("withTolerance rotation", 0.06, 0.08, -1.0,
                (g, v) -> g.top.withTolerance(0.05, v),
                (g, s) -> g.top.withTolerance(() -> 0.05, s)),
            setting("withLag", 0.03, 0.02, -1.0,
                (g, v) -> g.top.withLag(v),
                (g, s) -> g.top.withLag(s)),
            setting("withObstacleMargin", 0.12, 0.08, -1.0,
                (g, v) -> g.top.withObstacleMargin(v),
                (g, s) -> g.top.withObstacleMargin(s)),
            setting("cof", 1.1, 0.9, 0.0,
                (g, v) -> g.module.cof(v),
                (g, s) -> g.module.cof(s)),
            setting("topSpeed", 4.9, 4.8, -1.0,
                (g, v) -> g.module.topSpeed(v),
                (g, s) -> g.module.topSpeed(s)),
            setting("statorCurrentLimit", 55.0, 40.0, -1.0,
                (g, v) -> g.module.statorCurrentLimit(v),
                (g, s) -> g.module.statorCurrentLimit(s)),
            setting("supplyCurrentLimit", 50.0, 30.0, 0.0,
                (g, v) -> g.module.supplyCurrentLimit(v),
                (g, s) -> g.module.supplyCurrentLimit(s)),
            setting("maxVelocity", 3.5, 3.0, -1.0,
                (g, v) -> g.limits.maxVelocity(v),
                (g, s) -> g.limits.maxVelocity(s)),
            setting("maxAcceleration", 4.0, 3.0, -1.0,
                (g, v) -> g.limits.maxVelocity(3.5).maxAcceleration(v),
                (g, s) -> g.limits.maxVelocity(3.5).maxAcceleration(s)),
            setting("maxCentripetal", 4.0, 3.0, -1.0,
                (g, v) -> g.limits.maxVelocity(3.5).maxCentripetal(v),
                (g, s) -> g.limits.maxVelocity(3.5).maxCentripetal(s)),
            setting("maxAngularVelocity", 6.0, 5.0, -1.0,
                (g, v) -> g.limits.maxAngularVelocity(v),
                (g, s) -> g.limits.maxAngularVelocity(s)),
            setting("maxAngularAcceleration", 12.0, 10.0, -1.0,
                (g, v) -> g.limits.maxAngularAcceleration(v),
                (g, s) -> g.limits.maxAngularAcceleration(s)),
            setting("drift", 0.3, 0.4, Double.NaN,
                (g, v) -> g.replanning.drift(v),
                (g, s) -> g.replanning.drift(s)),
            setting("rate", 20.0, 8.0, Double.NaN,
                (g, v) -> g.replanning.rate(v),
                (g, s) -> g.replanning.rate(s)),
            setting("blend", 0.2, 0.3, Double.NaN,
                (g, v) -> g.replanning.blend(v),
                (g, s) -> g.replanning.blend(s)),
            setting("defaultCap", 2.5, 2.0, Double.NaN,
                (g, v) -> g.terrain.defaultCap(v),
                (g, s) -> g.terrain.defaultCap(s)),
            setting("cap", 2.0, 1.5, Double.NaN,
                (g, v) -> g.terrain.cap("block", v),
                (g, s) -> g.terrain.cap("block", s)));
    }
}
