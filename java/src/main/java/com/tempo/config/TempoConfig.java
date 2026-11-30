package com.tempo.config;

import com.tempo.FollowerGains;
import com.tempo.GamePack;
import com.tempo.GamePacks;
import com.tempo.PIDConstants;
import com.tempo.ReplanSettings;
import com.tempo.TrajectoryConstraints;
import com.tempo.internal.CoreMath;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Mass;
import edu.wpi.first.units.measure.Time;

import java.util.Objects;
import java.util.Optional;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Robot configuration for Tempo, written as one chain and passed to
 * {@link com.tempo.Tempo#configure(TempoConfig)}.
 *
 * <pre>{@code
 * public static final TempoConfig CONFIG = new TempoConfig()
 *     .withModule(SDS.MK4i(L3, DCMotor.getKrakenX60Foc(1), 60))
 *     .withModuleOffsets(frontLeft, frontRight, backLeft, backRight)
 *     .withMass(54)
 *     .withFrame(0.66, 0.66)
 *     .withBumpers(new BumperConfigs().thickness(0.083));
 * }</pre>
 *
 * <p>Only the robot's own values need stating. Replanning, follower gains and arrival tolerances
 * default to sensible FRC values, and speed limits are derived from the configured hardware.
 *
 * <p>Every call changes this config and returns it, so a call on its own line works. Calling the
 * same setter twice keeps the last value, and the order of the calls never matters: nothing is
 * resolved until the config is read or configured. A bad single value throws on its own call; a
 * problem with the config as a whole, such as a missing drivetrain, throws when it is resolved.
 * {@code withX(group)} copies the group, and {@code Tempo.configure(...)} copies the config, so
 * changing either afterward does nothing until the next configure. The config {@code
 * Tempo.config()} returns stays as it was installed: a {@code with} call on it returns a changed
 * copy to configure.
 *
 * <p>A plain number is always SI, and every setting with a unit also takes the WPILib unit.
 *
 * <p>The tunable settings also take a plain SI supplier, such as a {@code LoggedTunableNumber}:
 * PID, tolerance, lag, obstacle margin, and the module's grip, top speed and current limits, the
 * limits, the replanning drift, rate and blend, and the terrain caps. Tempo samples them at 5 Hz
 * while a route runs or warms. New follower gains reach the running route at once; anything else
 * reaches the next route Tempo builds, and a route warmed while disabled is built again once the
 * new values have held:
 * <pre>{@code
 * new TempoConfig()
 *     .withPID(kTranslationP, kRotationP)
 *     .withLimits(new LimitsConfigs().maxVelocity(kMaxSpeed));
 * }</pre>
 *
 * <p>A game pack is a shipped {@link GamePacks} value or a loaded {@link GamePack}. With none,
 * Tempo uses {@code deploy/tempo/game.toml}, then the pack bundled for the season.
 */
public final class TempoConfig {

    /**
     * which kind of drivetrain the robot has. {@code SWERVE} and {@code MECANUM} are both
     * holonomic; a mecanum plan also limits speed by direction relative to the robot and shares
     * wheel speed with turning (see {@link #mecanum()}). {@code DIFFERENTIAL} (tank) builds a
     * tank-feasible trajectory and couples heading to travel.
     */
    public enum DrivetrainType {
        /** a swerve drivetrain, holonomic. */
        SWERVE,
        /** a mecanum drivetrain, holonomic, with speed limited by direction relative to the robot. */
        MECANUM,
        /** a differential (tank) drivetrain; heading follows the direction of travel. */
        DIFFERENTIAL;

        /**
         * True when heading can be commanded independently of the direction of travel.
         *
         * @return true for {@link #SWERVE} and {@link #MECANUM}
         */
        public boolean isHolonomic() { return this != DIFFERENTIAL; }
    }

    /**
     * the mecanum settings of a {@code MECANUM} drivetrain, or {@code null} for swerve and tank.
     *
     * @param strafeEfficiency the share of commanded sideways speed the wheels deliver, in
     *     (0, 1]; the planner limits speed by direction relative to the robot with it, so a
     *     strafe runs slower than a forward drive
     * @param wheelOffsets the four wheel positions FL, FR, BL, BR in the robot frame (+x
     *     forward, +y left, meters), or {@code null} when not given; the planner shares wheel
     *     speed with turning about the largest {@code |x| + |y|} among them, and takes that
     *     radius from the footprint without them
     * @param mecanumMargin fraction of wheel speed and acceleration the plan leaves unused, in
     *     [0, 1)
     */
    public record Mecanum(double strafeEfficiency, java.util.List<Translation2d> wheelOffsets, double mecanumMargin) {
        /**
         * Settings with no planning margin.
         *
         * @param strafeEfficiency the share of commanded sideways speed the wheels deliver, in (0, 1]
         * @param wheelOffsets the four wheel positions FL, FR, BL, BR in the robot frame, in meters,
         *     or {@code null}
         */
        public Mecanum(double strafeEfficiency, java.util.List<Translation2d> wheelOffsets) {
            this(strafeEfficiency, wheelOffsets, 0.0);
        }

        /**
         * validates the settings and keeps an unmodifiable copy of the offsets.
         *
         * @param strafeEfficiency the share of commanded sideways speed the wheels deliver, in (0, 1]
         * @param wheelOffsets the four wheel positions FL, FR, BL, BR in the robot frame, in meters,
         *     or {@code null}
         * @param mecanumMargin fraction of wheel speed and acceleration the plan leaves unused, in
         *     [0, 1)
         * @throws IllegalArgumentException if a setting is out of range
         */
        public Mecanum {
            MecanumConfigs.requireStrafeEfficiency(strafeEfficiency);
            MecanumConfigs.requireMecanumMargin(mecanumMargin);
            if (wheelOffsets != null) {
                wheelOffsets = MecanumConfigs.requireWheelOffsets(wheelOffsets);
            }
        }

        /**
         * the turning radius the planner shares wheel speed with: the largest
         * {@code |x| + |y|} over the wheel offsets, or {@code null} without them.
         *
         * @return the turning radius in meters, or {@code null}
         */
        public Double turnRadiusM() {
            if (wheelOffsets == null) {
                return null;
            }
            double radius = 0.0;
            for (Translation2d offset : wheelOffsets) {
                radius = Math.max(radius, Math.abs(offset.getX()) + Math.abs(offset.getY()));
            }
            return radius;
        }
    }

    private static final double DEFAULT_TRANSLATION_TOLERANCE_M = 0.05;
    private static final double DEFAULT_ROTATION_TOLERANCE_RAD = Math.toRadians(3.0);
    private static final FollowerGains DEFAULT_GAINS = FollowerGains.defaults();

    static {
        com.tempo.internal.ConfigAccess.install(TempoConfig::frozen, TempoConfig::reread);
    }

    // what was written. The settings of a resolved copy never change.
    private final Settings settings;
    // the resolved values of a copy that cannot change; null on a config that can.
    private final Values values;
    // the resolved copy of this config, until its next change.
    private volatile TempoConfig resolvedCopy;

    /** a config with nothing set. It needs a drivetrain and an outline before it resolves. */
    public TempoConfig() {
        this(new Settings(), null);
    }

    private TempoConfig(Settings settings, Values values) {
        this.settings = settings;
        this.values = values;
    }

    private TempoConfig frozen() {
        if (values != null) {
            return this;
        }
        TempoConfig held = resolvedCopy;
        if (held == null) {
            held = settings.snapshot().freeze();
            resolvedCopy = held;
        }
        return held;
    }

    // a config that holds suppliers resolves again, reading them now, whether it can change or
    // is a resolved copy holding what they answered earlier.
    private TempoConfig reread() {
        if (!settings.hasLiveValues()) {
            return frozen();
        }
        if (values != null) {
            return settings.snapshot().freeze();
        }
        resolvedCopy = null;
        return frozen();
    }

    private Values read() {
        return values != null ? values : frozen().values;
    }

    // the config a call changes: this one, or a new one where this is a resolved copy.
    private TempoConfig change(Consumer<Settings> edit) {
        TempoConfig target = values == null ? this : new TempoConfig(settings.snapshot(), null);
        edit.accept(target.settings);
        target.resolvedCopy = null;
        return target;
    }

    /**
     * the swerve module, from a {@link SwerveModules} preset or {@code new ModuleConfigs()}; one
     * spec for all four.
     *
     * @param module the module; copied
     * @return this config, for chaining
     */
    public TempoConfig withModule(ModuleConfigs module) {
        ModuleConfigs copy = Objects.requireNonNull(module, "module").copy();
        return change(s -> s.module = copy);
    }

    /**
     * where each swerve module is, relative to the robot center.
     *
     * @param frontLeft front-left module position (+x forward, +y left), in meters
     * @param frontRight front-right module position, in meters
     * @param backLeft back-left module position, in meters
     * @param backRight back-right module position, in meters
     * @return this config, for chaining
     */
    public TempoConfig withModuleOffsets(Translation2d frontLeft, Translation2d frontRight,
            Translation2d backLeft, Translation2d backRight) {
        return withModuleOffsets(new Translation2d[] {frontLeft, frontRight, backLeft, backRight});
    }

    /**
     * where each swerve module is, relative to the robot center.
     *
     * @param offsets module positions in the robot frame (+x forward, +y left), in meters, in
     *     the order FL, FR, BL, BR; copied
     * @return this config, for chaining
     */
    public TempoConfig withModuleOffsets(Translation2d[] offsets) {
        Translation2d[] copy = Objects.requireNonNull(offsets, "offsets").clone();
        return change(s -> s.moduleOffsets = copy);
    }

    /**
     * a tank drivetrain.
     *
     * @param tank the drivetrain; copied
     * @return this config, for chaining
     */
    public TempoConfig withTank(TankConfigs tank) {
        TankConfigs copy = Objects.requireNonNull(tank, "tank").copy();
        return change(s -> s.tank = copy);
    }

    /**
     * a mecanum drivetrain.
     *
     * @param mecanum the drivetrain; copied
     * @return this config, for chaining
     */
    public TempoConfig withMecanum(MecanumConfigs mecanum) {
        MecanumConfigs copy = Objects.requireNonNull(mecanum, "mecanum").copy();
        return change(s -> s.mecanum = copy);
    }

    /**
     * total robot mass, bumpers and battery included.
     *
     * @param kilograms the mass, in kilograms; finite and positive
     * @return this config, for chaining
     */
    public TempoConfig withMass(double kilograms) {
        if (!Double.isFinite(kilograms) || kilograms <= 0) {
            throw new IllegalArgumentException(
                "robotMassKg must be finite and positive; got " + kilograms);
        }
        return change(s -> s.massKg = kilograms);
    }

    /**
     * total robot mass, bumpers and battery included.
     *
     * @param mass the mass; finite and positive
     * @return this config, for chaining
     */
    public TempoConfig withMass(Mass mass) {
        return withMass(Objects.requireNonNull(mass, "mass").in(Units.Kilograms));
    }

    /**
     * the frame size without bumpers.
     *
     * @param width frame width left to right (Y), in meters; finite and positive
     * @param length frame length front to back (X), in meters; finite and positive
     * @return this config, for chaining
     */
    public TempoConfig withFrame(double width, double length) {
        requireFrameSide(width, "frame width");
        requireFrameSide(length, "frame length");
        return change(s -> {
            s.frameWidthM = width;
            s.frameLengthM = length;
        });
    }

    /**
     * the frame size without bumpers.
     *
     * @param width frame width left to right (Y); finite and positive
     * @param length frame length front to back (X); finite and positive
     * @return this config, for chaining
     */
    public TempoConfig withFrame(Distance width, Distance length) {
        return withFrame(Objects.requireNonNull(width, "width").in(Units.Meters),
            Objects.requireNonNull(length, "length").in(Units.Meters));
    }

    private static void requireFrameSide(double value, String name) {
        if (!Double.isFinite(value) || value <= 0) {
            throw new IllegalArgumentException(name + " must be finite and positive; got " + value);
        }
    }

    /**
     * the bumpers around {@link #withFrame(double, double)}. Leave it out for none.
     *
     * @param bumpers the bumpers; copied
     * @return this config, for chaining
     */
    public TempoConfig withBumpers(BumperConfigs bumpers) {
        BumperConfigs copy = Objects.requireNonNull(bumpers, "bumpers").copy();
        return change(s -> s.bumpers = copy);
    }

    /**
     * a whole custom outline, bumpers included, in place of a frame and bumpers.
     *
     * @param outline the whole-robot outline
     * @return this config, for chaining
     */
    public TempoConfig withFootprint(RobotFootprint outline) {
        Objects.requireNonNull(outline, "footprint");
        return change(s -> s.footprint = outline);
    }

    /**
     * path-tracking PID gains.
     *
     * @param translation PID gains on translation error
     * @param rotation PID gains on heading error
     * @return this config, for chaining
     * @throws IllegalArgumentException if a gain is not finite
     */
    public TempoConfig withPID(PIDConstants translation, PIDConstants rotation) {
        FollowerGains gains = requireFinite(new FollowerGains(
            Objects.requireNonNull(translation, "translation"),
            Objects.requireNonNull(rotation, "rotation")));
        return change(s -> s.fixedGains(gains));
    }

    /**
     * path-tracking proportional gains.
     *
     * @param translationKp proportional gain on translation error
     * @param rotationKp proportional gain on heading error
     * @return this config, for chaining
     * @throws IllegalArgumentException if a gain is not finite
     */
    public TempoConfig withPID(double translationKp, double rotationKp) {
        return withPID(new PIDConstants(translationKp), new PIDConstants(rotationKp));
    }

    /**
     * path-tracking PID gains read live from the suppliers. A running route takes a new value
     * within 200 ms, on the leg it is driving and every later one.
     *
     * @param translation supplies the PID gains on translation error
     * @param rotation supplies the PID gains on heading error
     * @return this config, for chaining
     */
    public TempoConfig withTunablePID(
            Supplier<PIDConstants> translation, Supplier<PIDConstants> rotation) {
        Objects.requireNonNull(translation, "translation");
        Objects.requireNonNull(rotation, "rotation");
        return change(s -> {
            s.clearLiveGains();
            s.gains = () -> new FollowerGains(translation.get(), rotation.get());
            s.live.set("gains.translation", translation, TempoConfig::requirePid);
            s.live.set("gains.rotation", rotation, TempoConfig::requirePid);
        });
    }

    /**
     * path-tracking proportional gains read live from the suppliers. A running route takes a new
     * value within 200 ms, on the leg it is driving and every later one.
     *
     * @param translationKp supplies the proportional gain on translation error
     * @param rotationKp supplies the proportional gain on heading error
     * @return this config, for chaining
     */
    public TempoConfig withPID(DoubleSupplier translationKp, DoubleSupplier rotationKp) {
        Objects.requireNonNull(translationKp, "translationKp");
        Objects.requireNonNull(rotationKp, "rotationKp");
        return change(s -> {
            s.clearLiveGains();
            s.gains = () -> new FollowerGains(new PIDConstants(translationKp.getAsDouble()),
                new PIDConstants(rotationKp.getAsDouble()));
            s.live.set("gains.translationKp", translationKp::getAsDouble,
                TempoConfig::requireKp);
            s.live.set("gains.rotationKp", rotationKp::getAsDouble, TempoConfig::requireKp);
        });
    }

    private static void requirePid(Object answer) {
        if (!(answer instanceof PIDConstants pid)) {
            throw new IllegalArgumentException("follower gains must be finite; got " + answer);
        }
        requireFinite(new FollowerGains(pid, pid));
    }

    private static void requireKp(Object answer) {
        requirePid(new PIDConstants(LiveValues.number(answer)));
    }

    private static FollowerGains requireFinite(FollowerGains gains) {
        double[] terms = {gains.kpXy(), gains.kiXy(), gains.kdXy(),
            gains.kpTheta(), gains.kiTheta(), gains.kdTheta()};
        for (double term : terms) {
            if (!Double.isFinite(term)) {
                throw new IllegalArgumentException("follower gains must be finite; got " + gains);
            }
        }
        return gains;
    }

    /**
     * how close counts as arrived. Defaults to 5 cm / 3 degrees. A replan threshold derived from
     * the tolerance follows it.
     *
     * @param translation distance from a waypoint that counts as arrived, in meters
     * @param rotation heading error that counts as arrived, in radians
     * @return this config, for chaining
     * @throws IllegalArgumentException if a tolerance is not finite and positive
     */
    public TempoConfig withTolerance(double translation, double rotation) {
        requireTolerances(translation, rotation);
        return change(s -> {
            s.translationToleranceM = () -> translation;
            s.rotationToleranceRad = () -> rotation;
            s.live.clear("translationTolerance");
            s.live.clear("rotationTolerance");
        });
    }

    /**
     * how close counts as arrived.
     *
     * @param translation distance from a waypoint that counts as arrived
     * @param rotation heading error that counts as arrived
     * @return this config, for chaining
     * @throws IllegalArgumentException if a tolerance is not finite and positive
     */
    public TempoConfig withTolerance(Distance translation, Angle rotation) {
        return withTolerance(Objects.requireNonNull(translation, "translation").in(Units.Meters),
            Objects.requireNonNull(rotation, "rotation").in(Units.Radians));
    }

    /**
     * how close counts as arrived.
     *
     * @param translation distance from a waypoint that counts as arrived, in meters
     * @param rotation heading error that counts as arrived
     * @return this config, for chaining
     * @throws IllegalArgumentException if a tolerance is not finite and positive
     */
    public TempoConfig withTolerance(double translation, Angle rotation) {
        return withTolerance(translation,
            Objects.requireNonNull(rotation, "rotation").in(Units.Radians));
    }

    /**
     * how close counts as arrived, read live from the suppliers, in meters and radians. The next
     * route Tempo builds uses a new value. A value that is not finite and positive is ignored
     * and the previous one kept.
     *
     * @param translation supplies the arrival distance, in meters
     * @param rotation supplies the arrival heading error, in radians
     * @return this config, for chaining
     */
    public TempoConfig withTolerance(DoubleSupplier translation, DoubleSupplier rotation) {
        Objects.requireNonNull(translation, "translationM");
        Objects.requireNonNull(rotation, "rotationRad");
        return change(s -> {
            s.translationToleranceM = translation;
            s.rotationToleranceRad = rotation;
            s.live.set("translationTolerance", translation::getAsDouble,
                answer -> requireTranslationTolerance(LiveValues.number(answer)));
            s.live.set("rotationTolerance", rotation::getAsDouble,
                answer -> requireRotationTolerance(LiveValues.number(answer)));
        });
    }

    private static void requireTolerances(double translationM, double rotationRad) {
        requireTranslationTolerance(translationM);
        requireRotationTolerance(rotationRad);
    }

    private static void requireTranslationTolerance(double translationM) {
        if (!Double.isFinite(translationM) || translationM <= 0) {
            throw new IllegalArgumentException(
                "translationToleranceM must be finite and positive; got " + translationM);
        }
    }

    private static void requireRotationTolerance(double rotationRad) {
        if (!Double.isFinite(rotationRad) || rotationRad <= 0) {
            throw new IllegalArgumentException(
                "rotationToleranceRad must be finite and positive; got " + rotationRad);
        }
    }

    /**
     * how far the follower leads its commands: the sensor and actuation latency. Omit it to use
     * the physics-seeded lead derived from the drivetrain, which a route replaces with the lag
     * it measures on the drivetrain once that reads more than half a loop longer. Standard
     * control also anticipates the planned rotation during this delay when converting
     * field-relative commands to the robot frame.
     *
     * <p>The same delay sets where a route brakes for a stop: the follower counts the motion its
     * recent commands still owe as in flight. A route also measures how far the drivetrain
     * trails its commands while they ramp, and once that lag is longer than this latency by more
     * than half a loop it brakes for stops by the measured lag; the feedforward keeps leading by
     * this latency. The physics-seeded lead is at most 50 ms; measure the delay on the robot.
     *
     * @param seconds the feedforward lead, in seconds; finite and not negative, zero for none
     * @return this config, for chaining
     * @throws IllegalArgumentException if {@code seconds} is negative or not finite
     */
    public TempoConfig withLag(double seconds) {
        requireLag(seconds);
        return change(s -> {
            s.lagS = () -> seconds;
            s.live.clear("lag");
        });
    }

    /**
     * how far the follower leads its commands, read live from {@code seconds}. The next route
     * Tempo builds uses a new value.
     *
     * @param seconds supplies the feedforward lead, in seconds, sampled at 5 Hz
     * @return this config, for chaining
     * @see #withLag(double)
     */
    public TempoConfig withLag(DoubleSupplier seconds) {
        Objects.requireNonNull(seconds, "latency");
        return change(s -> {
            s.lagS = seconds;
            s.live.set("lag", seconds::getAsDouble,
                answer -> requireLag(LiveValues.number(answer)));
        });
    }

    private static double requireLag(double seconds) {
        if (!Double.isFinite(seconds) || seconds < 0) {
            throw new IllegalArgumentException(
                "followerLatencyS must be finite and non-negative; got " + seconds);
        }
        return seconds;
    }

    /**
     * how far the follower leads its commands; see {@link #withLag(double)}.
     *
     * @param lag the feedforward lead; finite and not negative, zero for none
     * @return this config, for chaining
     * @throws IllegalArgumentException if {@code lag} is negative or not finite
     */
    public TempoConfig withLag(Time lag) {
        return withLag(Objects.requireNonNull(lag, "latency").in(Units.Seconds));
    }

    /**
     * the speed and acceleration caps.
     *
     * @param limits the limits; copied
     * @return this config, for chaining
     */
    public TempoConfig withLimits(LimitsConfigs limits) {
        LimitsConfigs copy = Objects.requireNonNull(limits, "limits").copy();
        return change(s -> {
            s.limits = copy;
            s.exactConstraints = null;
        });
    }

    /**
     * the limits measured by calibration.
     *
     * @param measured the measured limits; copied
     * @return this config, for chaining
     * @throws IllegalArgumentException if the acceleration curve's slowest point has none
     */
    public TempoConfig withMeasured(MeasuredConfigs measured) {
        Objects.requireNonNull(measured, "measured").requireAccelerationFromRest();
        MeasuredConfigs copy = measured.isEmpty() ? null : measured.copy();
        return change(s -> s.measured = copy);
    }

    /**
     * the preferred gap kept from obstacles beyond the physical body. Default 10 cm; zero
     * disables it. The planner favors this gap within a small drive-time budget.
     *
     * @param meters the gap, in meters; finite and not negative
     * @return this config, for chaining
     * @throws IllegalArgumentException if {@code meters} is negative or not finite
     */
    public TempoConfig withObstacleMargin(double meters) {
        requireMargin(meters);
        return change(s -> {
            s.obstacleMarginM = () -> meters;
            s.live.clear("obstacleMargin");
        });
    }

    /**
     * the preferred gap kept from obstacles beyond the physical body.
     *
     * @param margin the gap; finite and not negative
     * @return this config, for chaining
     * @throws IllegalArgumentException if {@code margin} is negative or not finite
     */
    public TempoConfig withObstacleMargin(Distance margin) {
        return withObstacleMargin(Objects.requireNonNull(margin, "margin").in(Units.Meters));
    }

    /**
     * the preferred gap kept from obstacles, read live from {@code meters}. The next route Tempo
     * builds uses a new value.
     *
     * @param meters supplies the gap, in meters, sampled at 5 Hz
     * @return this config, for chaining
     */
    public TempoConfig withObstacleMargin(DoubleSupplier meters) {
        Objects.requireNonNull(meters, "margin");
        return change(s -> {
            s.obstacleMarginM = meters;
            s.live.set("obstacleMargin", meters::getAsDouble,
                answer -> requireMargin(LiveValues.number(answer)));
        });
    }

    private static double requireMargin(double meters) {
        if (!Double.isFinite(meters) || meters < 0.0) {
            throw new IllegalArgumentException(
                "[Tempo] obstacle margin must be finite and non-negative; got " + meters);
        }
        return meters;
    }

    /**
     * when and where Tempo plans.
     *
     * @param planning the planning settings; copied
     * @return this config, for chaining
     */
    public TempoConfig withPlanning(PlanningConfigs planning) {
        PlanningConfigs copy = Objects.requireNonNull(planning, "planning").copy();
        return change(s -> s.planning = copy);
    }

    /**
     * when and how Tempo replans.
     *
     * @param replanning the replanning settings; copied
     * @return this config, for chaining
     */
    public TempoConfig withReplanning(ReplanningConfigs replanning) {
        ReplanningConfigs copy = Objects.requireNonNull(replanning, "replanning").copy();
        return change(s -> {
            s.replanning = copy;
            s.exactReplan = null;
        });
    }

    /**
     * speed caps over terrain. Caps become trajectory speed zones on the next plan.
     *
     * @param terrain the terrain caps; copied
     * @return this config, for chaining
     */
    public TempoConfig withTerrain(TerrainConfigs terrain) {
        TerrainConfigs copy = Objects.requireNonNull(terrain, "terrain").copy();
        return change(s -> s.terrain = copy);
    }

    /**
     * a shipped game pack, loaded when the config is installed.
     *
     * @param pack the shipped pack
     * @return this config, for chaining
     */
    public TempoConfig withGamePack(GamePacks pack) {
        Objects.requireNonNull(pack, "pack");
        return change(s -> s.gamePackSource = () -> GamePack.bundled(pack));
    }

    /**
     * a loaded game pack, which Tempo owns once configured.
     *
     * @param pack the loaded pack
     * @return this config, for chaining
     */
    public TempoConfig withGamePack(GamePack pack) {
        Objects.requireNonNull(pack, "pack");
        return change(s -> s.gamePackSource = () -> pack);
    }

    /**
     * Explicit selection, freshly parsed for a bundled enum, or null for startup discovery.
     *
     * @return the selected game pack, or null when the config selects none
     */
    public GamePack gamePack() {
        return settings.gamePackSource == null ? null : settings.gamePackSource.get();
    }

    /**
     * how many future planning units a route keeps ready while driving. Default 2.
     *
     * @return the number of planning units kept ready
     */
    public int preplanAhead() { return read().preplanAhead; }

    /**
     * whether plans and route builds run on Tempo's helper threads ({@code true}) or in the
     * robot loop that needs them ({@code false}), as {@link PlanningConfigs#inBackground}
     * stated it; empty where the config leaves it to Tempo, which plans on the helper threads.
     *
     * @return the stated setting, or empty when unstated
     */
    public Optional<Boolean> backgroundPlanning() { return read().backgroundPlanning; }

    /**
     * whether Tempo builds registered autos as it is configured and plans the chosen auto on
     * each disabled loop ({@link PlanningConfigs#warmWhileDisabled}). Default true.
     *
     * @return true if autos are built and planned while disabled
     */
    public boolean warmWhileDisabled() { return read().warmWhileDisabled; }

    /**
     * Preferred obstacle gap beyond the body, in meters. Default 0.10.
     *
     * @return the preferred obstacle gap, in meters
     */
    public double obstacleMarginM() { return read().obstacleMarginM; }

    /**
     * True when the config retains four modules' hardware parameters.
     *
     * @return true for a config built from swerve module hardware
     */
    public boolean hasModulePhysics() {
        Values v = read();
        return v.module != null && v.moduleOffsets != null && v.moduleOffsets.length == 4;
    }

    /**
     * the swerve module hardware, or {@code null} where the config lacks the module, the mass or
     * the module offsets.
     *
     * @return a copy of the module config, or {@code null}
     */
    public ModuleConfigs moduleConfig() {
        ModuleConfigs module = read().module;
        return module == null ? null : module.copy();
    }

    /**
     * the mecanum settings for a {@code MECANUM} drivetrain, {@code null} for swerve and tank.
     *
     * @return the mecanum settings, or {@code null}
     */
    public Mecanum mecanum() { return read().mecanum; }

    /**
     * the limits measured on the robot ({@link MeasuredConfigs}), or null.
     *
     * @return a copy of the measured limits, or null
     */
    public MeasuredConfigs measuredLimits() {
        MeasuredConfigs measured = read().measured;
        return measured == null ? null : measured.copy();
    }

    /**
     * the tank hardware, or {@code null} for other drivetrains.
     *
     * @return a copy of the tank config, or {@code null}
     */
    public TankConfigs differentialConfig() {
        TankConfigs tank = read().tank;
        return tank == null ? null : tank.copy();
    }

    /**
     * Robot mass (kg) as configured from hardware; 0 without a drive model.
     *
     * @return the robot mass in kilograms, or 0
     */
    public double robotMassKg() { return read().robotMassKg; }

    /**
     * Module offsets from robot center, or {@code null} without a swerve drive model.
     *
     * @return a copy of the module offsets in meters, or {@code null}
     */
    public Translation2d[] moduleOffsets() {
        Translation2d[] offsets = read().moduleOffsets;
        return offsets == null ? null : offsets.clone();
    }

    /**
     * the replanning settings.
     *
     * @return the replanning settings
     */
    public ReplanSettings replanSettings() { return read().replanSettings; }

    /**
     * the trajectory limits routes plan with.
     *
     * @return the trajectory constraints
     */
    public TrajectoryConstraints constraints() { return read().constraints; }

    /**
     * the follower PID gains.
     *
     * @return the follower gains
     */
    public FollowerGains gains() { return read().gains; }

    /**
     * the configured drivetrain kind.
     *
     * @return the drivetrain kind
     */
    public DrivetrainType drivetrainType() { return read().drivetrainType; }

    /**
     * True when a differential/tank drivetrain was configured.
     *
     * @return true for {@link DrivetrainType#DIFFERENTIAL}
     */
    public boolean isDifferential() { return read().drivetrainType == DrivetrainType.DIFFERENTIAL; }

    /**
     * Track width (m) for a differential drivetrain; 0 for swerve.
     *
     * @return the track width in meters, or 0
     */
    public double trackWidthM() { return read().trackWidthM; }

    /**
     * Chassis max angular velocity (rad/s) as configured; {@code 0} = unset. For holonomic
     * drives the planner slew-limits the reference heading to this so a face-travel
     * reversal at a sharp node, or an uncapped rotation keyframe, ramps at a trackable
     * rate instead of stepping; heading feedback adds to that rate and may pass it, up to
     * the turn rate the drivetrain's free speed gives. Unset, routes take
     * full speed over the largest module offset; positive infinity, like any rate above the
     * drivetrain's ceiling, plans and runs at that ceiling (the theoretical wheel free speed
     * over the largest module offset), and leaves the turn uncapped only where the config has
     * no drive model. A swerve drive sets it with {@link LimitsConfigs#maxAngularVelocity}.
     *
     * @return the angular velocity limit in radians per second, or 0 when unset
     */
    public double maxAngularVelocityRadps() { return read().maxAngularVelocityRadps; }

    /**
     * Chassis angular acceleration limit in rad/s^2 as configured; zero = unset, where routes
     * plan and run at the angular acceleration the wheels' force at the robot's full
     * acceleration gives the chassis (that force through the modules' average distance from
     * the center, over the moment of inertia of the bumper outline). Positive infinity, like
     * any limit above the drivetrain's ceiling, plans and runs at that ceiling, and leaves the
     * turn rate free to step only where the config has no drive model. A swerve drive sets it
     * with {@link LimitsConfigs#maxAngularAcceleration}.
     *
     * @return the angular acceleration limit in radians per second squared, or 0 when unset
     */
    public double maxAngularAccelerationRadps2() { return read().maxAngularAccelerationRadps2; }

    /**
     * sensor + actuation latency (s) the time-controlled follower leads its feedforward
     * by; {@code 0} = none. Cancels the residual along-track lag (about v * latency) that
     * remains after the half-tick midpoint correction, so the robot sits on the
     * commanded position instead of trailing it. Set it with {@link #withLag(double)} to the
     * robot's measured control latency.
     *
     * @return the follower latency in seconds, or 0
     */
    public double followerLatencyS() { return read().followerLatencyS; }

    /**
     * whether {@link #followerLatencyS()} is the estimate from the drive model, with no
     * {@link #withLag(double)} stated and no calibrated lag. A route starts on an estimate and
     * leads by the lag it measures on the drivetrain once that reads more than half a loop
     * longer. A stated or calibrated latency is kept as it is.
     *
     * @return true when the follower latency is an estimate
     */
    public boolean followerLatencyEstimated() { return read().followerLatencyEstimated; }

    /**
     * whether {@link #followerLatencyS()} is the lag of the {@link MeasuredConfigs}, with no
     * {@link #withLag(double)} stated. On a swerve drive the follower then leads the direction
     * of its feedforward by the measured steering lag. A stated latency leads speed and
     * direction alike, whatever its value.
     *
     * @return true when the follower latency is the calibrated lag
     */
    public boolean followerLatencyCalibrated() { return read().followerLatencyCalibrated; }

    /**
     * the terrain cross-speed caps. Never null; with none set, every crossed terrain is driven
     * at full speed and {@link TerrainConfigs#defaultCapMps()} reads
     * {@code Double.POSITIVE_INFINITY}.
     *
     * @return a copy of the terrain config; never null
     */
    public TerrainConfigs terrain() { return read().terrain.copy(); }

    /**
     * the robot's exact outline.
     *
     * @return the footprint
     */
    public RobotFootprint footprint() { return read().footprint; }

    /**
     * Obstacle-clearance radius: the footprint's circumradius.
     *
     * @return the footprint's circumradius, in meters
     */
    public double robotRadiusM() { return read().footprint.circumradiusM(); }

    /**
     * the distance from a waypoint that counts as arrived where a leg sets none. Defaults to
     * 0.05 m.
     *
     * @return the arrival distance, in meters
     */
    public double defaultTranslationToleranceM() { return read().translationToleranceM; }

    /**
     * the heading error that counts as arrived where a leg sets none. Defaults to 3 degrees.
     *
     * @return the arrival heading error, in radians
     */
    public double defaultRotationToleranceRad() { return read().rotationToleranceRad; }

    /**
     * a resolved config that takes its limits, replanning and gains exactly as given, with no
     * drive model and no latency estimate.
     */
    static TempoConfig exact(ReplanSettings replanSettings, TrajectoryConstraints constraints,
            FollowerGains gains, RobotFootprint footprint, double translationToleranceM,
            double rotationToleranceRad) {
        Settings s = new Settings();
        s.exact = true;
        s.exactReplan = Objects.requireNonNull(replanSettings, "replanSettings is required");
        s.exactConstraints = Objects.requireNonNull(constraints, "constraints is required");
        FollowerGains fixed = Objects.requireNonNull(gains, "gains is required");
        s.gains = () -> fixed;
        s.footprint = Objects.requireNonNull(footprint, "footprint is required");
        s.translationToleranceM = () -> translationToleranceM;
        s.rotationToleranceRad = () -> rotationToleranceRad;
        return s.freeze();
    }

    /**
     * {@link #exact} with limits derived from swerve hardware, keeping the hardware for the
     * core's speed levels. The outline is {@code footprint}, or with none a circle of radius
     * {@code max(module offset norm) + 0.08 m}.
     */
    static TempoConfig exactHardware(ModuleConfigs module, double massKg, Translation2d[] offsets,
            ReplanSettings replanSettings, FollowerGains gains, RobotFootprint footprint) {
        if (offsets == null || offsets.length == 0) {
            throw new IllegalArgumentException("modulePositions must be non-null and non-empty");
        }
        TrajectoryConstraints derived = module.deriveConstraints(massKg, offsets.length);
        RobotFootprint outline =
            footprint != null ? footprint : RobotFootprint.circle(deriveRobotRadiusM(offsets));
        Settings s = exact(replanSettings, derived, gains, outline,
            DEFAULT_TRANSLATION_TOLERANCE_M, DEFAULT_ROTATION_TOLERANCE_RAD).settings.snapshot();
        s.module = module.copy();
        s.massKg = massKg;
        s.moduleOffsets = offsets.clone();
        return s.freeze();
    }

    /** a resolved copy with these trajectory limits in place of the resolved ones. */
    TempoConfig replacingConstraints(TrajectoryConstraints constraints) {
        Settings next = settings.snapshot();
        next.exactConstraints = Objects.requireNonNull(constraints, "constraints");
        return next.freeze();
    }

    /** a resolved copy with these follower gains. */
    TempoConfig replacingGains(FollowerGains gains) {
        Objects.requireNonNull(gains, "gains");
        Settings next = settings.snapshot();
        next.fixedGains(gains);
        return next.freeze();
    }

    /** a resolved copy with these replanning settings, exactly as given. */
    TempoConfig replacingReplan(ReplanSettings replan) {
        Settings next = settings.snapshot();
        next.exactReplan = Objects.requireNonNull(replan, "replanSettings");
        return next.freeze();
    }

    private static double deriveRobotRadiusM(Translation2d[] modulePositions) {
        double maxNorm = 0.0;
        for (var t : modulePositions) {
            maxNorm = Math.max(maxNorm, CoreMath.hypot(t.getX(), t.getY()));
        }
        return maxNorm + 0.08;
    }

    /** the values a resolved config reads. */
    private static final class Values {
        ReplanSettings replanSettings;
        TrajectoryConstraints constraints;
        FollowerGains gains;
        RobotFootprint footprint;
        double translationToleranceM;
        double rotationToleranceRad;
        DrivetrainType drivetrainType;
        double trackWidthM;
        double maxAngularVelocityRadps;
        double maxAngularAccelerationRadps2;
        double followerLatencyS;
        boolean followerLatencyEstimated;
        boolean followerLatencyCalibrated;
        TerrainConfigs terrain;
        ModuleConfigs module;
        TankConfigs tank;
        double robotMassKg;
        Translation2d[] moduleOffsets;
        Mecanum mecanum;
        MeasuredConfigs measured;
        int preplanAhead;
        Optional<Boolean> backgroundPlanning;
        boolean warmWhileDisabled;
        double obstacleMarginM;
    }

    /**
     * what a config was told. The groups held here are private copies that are replaced and
     * never changed in place, so a snapshot shares them.
     */
    private static final class Settings {
        Supplier<GamePack> gamePackSource;
        ModuleConfigs module;
        TankConfigs tank;
        MecanumConfigs mecanum;
        Double massKg;
        Translation2d[] moduleOffsets;
        Double frameWidthM;
        Double frameLengthM;
        BumperConfigs bumpers;
        RobotFootprint footprint;
        Supplier<FollowerGains> gains = () -> DEFAULT_GAINS;
        DoubleSupplier translationToleranceM = () -> DEFAULT_TRANSLATION_TOLERANCE_M;
        DoubleSupplier rotationToleranceRad = () -> DEFAULT_ROTATION_TOLERANCE_RAD;
        DoubleSupplier obstacleMarginM = () -> 0.10;
        DoubleSupplier lagS;
        LimitsConfigs limits;
        MeasuredConfigs measured;
        PlanningConfigs planning;
        ReplanningConfigs replanning;
        TerrainConfigs terrain;
        // the suppliers among the gains, tolerances, margin and lag; each group holds its own.
        final LiveValues live = new LiveValues();
        // set on a config whose values are stated whole: it needs no drivetrain call and has no
        // latency estimate.
        boolean exact;
        TrajectoryConstraints exactConstraints;
        ReplanSettings exactReplan;

        Settings snapshot() {
            Settings copy = new Settings();
            copy.gamePackSource = gamePackSource;
            copy.module = module;
            copy.tank = tank;
            copy.mecanum = mecanum;
            copy.massKg = massKg;
            copy.moduleOffsets = moduleOffsets;
            copy.frameWidthM = frameWidthM;
            copy.frameLengthM = frameLengthM;
            copy.bumpers = bumpers;
            copy.footprint = footprint;
            copy.gains = gains;
            copy.translationToleranceM = translationToleranceM;
            copy.rotationToleranceRad = rotationToleranceRad;
            copy.obstacleMarginM = obstacleMarginM;
            copy.lagS = lagS;
            copy.limits = limits;
            copy.measured = measured;
            copy.planning = planning;
            copy.replanning = replanning;
            copy.terrain = terrain;
            copy.live.addAll(live);
            copy.exact = exact;
            copy.exactConstraints = exactConstraints;
            copy.exactReplan = exactReplan;
            return copy;
        }

        void clearLiveGains() {
            live.clear("gains.translation");
            live.clear("gains.rotation");
            live.clear("gains.translationKp");
            live.clear("gains.rotationKp");
        }

        void fixedGains(FollowerGains fixed) {
            clearLiveGains();
            gains = () -> fixed;
        }

        private LiveValues liveValues() {
            LiveValues sources = new LiveValues();
            sources.addAll(live);
            if (limits != null) {
                sources.addAll(limits.live);
            }
            if (module != null) {
                sources.addAll(module.live);
            }
            if (replanning != null) {
                sources.addAll(replanning.live);
            }
            if (terrain != null) {
                sources.addAll(terrain.live);
            }
            return sources;
        }

        boolean hasLiveValues() {
            return !liveValues().isEmpty();
        }

        /** the resolved config of these settings, which are not changed again. */
        TempoConfig freeze() {
            LiveValues sources = liveValues();
            if (sources.isEmpty()) {
                return new TempoConfig(this, resolve());
            }
            // each supplier read once, so the values one config holds belong together
            Object[] answers = sources.sample();
            Recipe recipe = new Recipe(this, sources, answers);
            TempoConfig built = new TempoConfig(this, recipe.resolved(answers));
            com.tempo.internal.LiveConfig.register(built, recipe);
            return built;
        }

        /** these settings with each live setting replaced by its answer. */
        private Settings answering(LiveValues.Answers answers, FollowerGains stated) {
            Settings out = snapshot();
            out.module = module == null ? null : module.answered(answers);
            out.limits = limits == null ? null : limits.answered(answers);
            out.replanning = replanning == null ? null : replanning.answered(answers);
            out.terrain = terrain == null ? null : terrain.answered(answers);
            if (answers.has("translationTolerance")) {
                double value = answers.number("translationTolerance");
                out.translationToleranceM = () -> value;
            }
            if (answers.has("rotationTolerance")) {
                double value = answers.number("rotationTolerance");
                out.rotationToleranceRad = () -> value;
            }
            if (answers.has("obstacleMargin")) {
                double value = answers.number("obstacleMargin");
                out.obstacleMarginM = () -> value;
            }
            if (answers.has("lag")) {
                double value = requireLag(answers.number("lag"));
                out.lagS = () -> value;
            }
            if (stated != null) {
                out.gains = () -> stated;
            }
            return out;
        }

        /**
         * what a live config's poller asks of the settings it was built from. {@link #sample}
         * runs on the robot loop and is the only part that calls a team supplier;
         * {@link #build} runs on a helper thread from the answers it is given.
         */
        private static final class Recipe implements com.tempo.internal.LiveConfig.Recipe {
            private final Settings settings;
            private final String[] names;
            private final Supplier<?>[] suppliers;
            private final LiveValues.Check[] checks;
            // where the gains sit among the answers, -1 where they are not live
            private final int translationAt;
            private final int rotationAt;
            // where the turn limits sit, and whether they are robot-wide caps that may be infinite
            private final int angularVelocityAt;
            private final int angularAccelerationAt;
            private final boolean swerve;
            private final boolean teamMotor;
            // what each supplier last answered, good or bad
            private Object[] answered;
            // the answers of the last config installed, each setting's last good value
            private Object[] installed;
            // the answers last handed to a build, refused or not
            private Object[] attempted;
            // the cause each setting's answer is refused for, without the number it refused,
            // already printed; null where it is good
            private final String[] refusals;
            // the cause the newest answers are refused together for, already printed
            private String combination;
            // the calibration warnings this config has printed; a helper thread adds to it
            private final java.util.Set<String> said =
                java.util.concurrent.ConcurrentHashMap.newKeySet();

            Recipe(Settings settings, LiveValues sources, Object[] answers) {
                this.settings = settings;
                names = sources.settings();
                suppliers = sources.suppliers();
                checks = sources.checks();
                swerve = settings.exact || settings.module != null;
                teamMotor = settings.module != null && settings.module.hasTeamMotor()
                    || settings.tank != null && settings.tank.hasTeamMotor();
                int turnRate = -1;
                int turnAcceleration = -1;
                int translation = -1;
                int rotation = -1;
                for (int i = 0; i < names.length; i++) {
                    if (names[i].equals("limits.maxAngularVelocity")) {
                        turnRate = i;
                    } else if (names[i].equals("limits.maxAngularAcceleration")) {
                        turnAcceleration = i;
                    }
                    if (names[i].equals("gains.translation")
                            || names[i].equals("gains.translationKp")) {
                        translation = i;
                    } else if (names[i].equals("gains.rotation")
                            || names[i].equals("gains.rotationKp")) {
                        rotation = i;
                    }
                }
                translationAt = translation;
                rotationAt = rotation;
                angularVelocityAt = turnRate;
                angularAccelerationAt = turnAcceleration;
                answered = answers;
                installed = answers;
                attempted = answers;
                refusals = new String[names.length];
            }

            TempoConfig.Values resolved(Object[] answers) {
                return resolvedFrom(new LiveValues.Answers(names, answers, null, false));
            }

            private Values resolvedFrom(LiveValues.Answers read) {
                FollowerGains stated = gainsOf(read.answers());
                return com.tempo.internal.DrivePhysics.sayingOnce(said,
                    () -> settings.answering(read, stated).resolve());
            }

            // the gains the answers state, or null where the gains are not live
            private FollowerGains gainsOf(Object[] answers) {
                if (translationAt < 0) {
                    return null;
                }
                return new FollowerGains(pid(answers[translationAt]), pid(answers[rotationAt]));
            }

            private static PIDConstants pid(Object answer) {
                return answer instanceof PIDConstants constants
                    ? constants : new PIDConstants((Double) answer);
            }

            // runs at 5 Hz on the loop, interpreted on a roboRIO: an answer that has not moved
            // is not checked again.
            @Override public com.tempo.internal.LiveConfig.Snapshot sample() {
                Object[] now = new Object[suppliers.length];
                for (int i = 0; i < now.length; i++) {
                    try {
                        now[i] = suppliers[i].get();
                    } catch (RuntimeException thrown) {
                        now[i] = new LiveValues.Failed(String.valueOf(thrown.getMessage()));
                    }
                }
                Object[] before = answered;
                boolean moved = false;
                for (int i = 0; i < now.length && !moved; i++) {
                    moved = !sameAnswer(now[i], before[i]);
                }
                if (!moved) {
                    return null;
                }
                answered = now;
                Object[] wanted = installed.clone();
                for (int i = 0; i < now.length; i++) {
                    if (!sameAnswer(now[i], before[i])) {
                        String refusal = refusalOf(i, now[i]);
                        if (refusal == null) {
                            refusals[i] = null;
                        } else {
                            String cause = causeOf(refusal);
                            if (!cause.equals(refusals[i])) {
                                refusals[i] = cause;
                                com.tempo.internal.TempoConsole.err(
                                    "[Tempo] live config value ignored: " + names[i] + ": "
                                        + refusal);
                            }
                        }
                    }
                    if (refusals[i] == null) {
                        wanted[i] = now[i];
                    }
                }
                if (sameAnswers(wanted, attempted)) {
                    return null;
                }
                boolean gainsMoved = translationAt >= 0
                    && (!sameAnswer(wanted[translationAt], attempted[translationAt])
                        || !sameAnswer(wanted[rotationAt], attempted[rotationAt]));
                attempted = wanted;
                return new LiveValues.Answers(names, wanted, gainsMoved ? gainsOf(wanted) : null,
                    sameAnswers(wanted, installed));
            }

            private static boolean sameAnswers(Object[] a, Object[] b) {
                for (int i = 0; i < a.length; i++) {
                    if (!sameAnswer(a[i], b[i])) {
                        return false;
                    }
                }
                return true;
            }

            // compared by value here: a record's equals links an invokedynamic bootstrap the
            // first time it runs, tens of milliseconds of a roboRIO loop
            private static boolean sameAnswer(Object a, Object b) {
                if (a instanceof Double x && b instanceof Double y) {
                    return Double.compare(x, y) == 0;
                }
                if (a instanceof PIDConstants x && b instanceof PIDConstants y) {
                    return Double.compare(x.kP(), y.kP()) == 0
                        && Double.compare(x.kI(), y.kI()) == 0
                        && Double.compare(x.kD(), y.kD()) == 0;
                }
                if (a instanceof LiveValues.Failed x && b instanceof LiveValues.Failed y) {
                    return x.reason().equals(y.reason());
                }
                return a == b;
            }

            // a refusal without the number it names, so another bad number says nothing new
            private static String causeOf(String refusal) {
                int number = refusal.indexOf("; got");
                return number < 0 ? refusal : refusal.substring(0, number);
            }

            private String refusalOf(int setting, Object answer) {
                if (answer instanceof LiveValues.Failed failed) {
                    return failed.reason();
                }
                try {
                    checks[setting].accept(answer);
                    // on tank and mecanum the turn limits are trajectory limits, always finite
                    if (!swerve && (setting == angularVelocityAt
                            || setting == angularAccelerationAt)) {
                        LimitsConfigs.requireFiniteAngular(LiveValues.number(answer));
                    }
                    return null;
                } catch (RuntimeException refused) {
                    return String.valueOf(refused.getMessage());
                }
            }

            @Override public TempoConfig build(com.tempo.internal.LiveConfig.Snapshot snapshot) {
                TempoConfig next =
                    new TempoConfig(settings, resolvedFrom((LiveValues.Answers) snapshot));
                com.tempo.internal.LiveConfig.register(next, this);
                return next;
            }

            @Override public void refused(String reason) {
                String cause = causeOf(reason);
                if (!cause.equals(combination)) {
                    combination = cause;
                    com.tempo.internal.TempoConsole.err(
                        "[Tempo] live config value ignored: " + reason);
                }
            }

            @Override public void applied(com.tempo.internal.LiveConfig.Snapshot snapshot) {
                installed = ((LiveValues.Answers) snapshot).answers();
                combination = null;
            }

            @Override public boolean buildsOnLoop() {
                return teamMotor;
            }

            @Override public void rehearse() {
                new LiveValues.Answers(names, installed, gainsOf(installed), false).gains();
                sameAnswers(installed, attempted);
                for (int i = 0; i < names.length; i++) {
                    refusalOf(i, installed[i]);
                }
            }
        }

        private DrivetrainType requireDrivetrain() {
            if (exact) {
                return DrivetrainType.SWERVE;
            }
            String first = module != null ? "withModule" : tank != null ? "withTank"
                : mecanum != null ? "withMecanum" : null;
            if (first == null) {
                throw new IllegalArgumentException(
                    "TempoConfig needs one drivetrain: withModule, withTank or withMecanum");
            }
            String second = module != null && tank != null ? "withTank"
                : mecanum != null && (module != null || tank != null) ? "withMecanum" : null;
            if (second != null) {
                throw new IllegalArgumentException(
                    "TempoConfig takes one drivetrain; got " + first + " and " + second);
            }
            if (module != null) {
                module.requireComplete();
                return DrivetrainType.SWERVE;
            }
            if (tank != null) {
                tank.requireComplete();
                if (massKg == null) {
                    throw new IllegalArgumentException(
                        "TempoConfig needs withMass beside withTank");
                }
                return DrivetrainType.DIFFERENTIAL;
            }
            return DrivetrainType.MECANUM;
        }

        // the values these settings resolve to; a live setting holds its answer by now.
        Values resolve() {
            DrivetrainType type = requireDrivetrain();
            if (module != null) {
                module.driveMotor();
            }
            if (tank != null) {
                tank.gearMotors();
            }
            Values v = new Values();
            v.drivetrainType = type;
            v.translationToleranceM = translationToleranceM.getAsDouble();
            v.rotationToleranceRad = rotationToleranceRad.getAsDouble();
            requireTolerances(v.translationToleranceM, v.rotationToleranceRad);
            v.obstacleMarginM = requireMargin(obstacleMarginM.getAsDouble());
            v.gains = requireFinite(Objects.requireNonNull(gains.get(), "gains"));
            v.footprint = resolveFootprint();
            v.replanSettings = resolveReplanning(v.footprint, v.translationToleranceM);
            v.constraints = resolveConstraints(type);
            boolean swerve = type == DrivetrainType.SWERVE;
            v.maxAngularVelocityRadps =
                swerve && limits != null ? limits.robotAngularVelocityRadS() : 0.0;
            v.maxAngularAccelerationRadps2 =
                swerve && limits != null ? limits.robotAngularAccelerationRadS2() : 0.0;
            v.followerLatencyS = resolveFollowerLatency();
            boolean calibratedLag = measured != null && !Double.isNaN(measured.lagS());
            v.followerLatencyEstimated = !exact && lagS == null && !calibratedLag;
            v.followerLatencyCalibrated = !exact && lagS == null && calibratedLag;
            v.terrain = terrain != null ? terrain : new TerrainConfigs();
            if (module != null && massKg != null && moduleOffsets != null) {
                v.module = module;
                v.robotMassKg = massKg;
                v.moduleOffsets = moduleOffsets;
            }
            if (tank != null) {
                v.tank = tank;
                v.robotMassKg = massKg;
                v.trackWidthM = tank.trackWidthM();
            }
            if (mecanum != null) {
                v.mecanum = mecanum.resolve();
            }
            v.measured = measured;
            PlanningConfigs plan = planning != null ? planning : new PlanningConfigs();
            v.preplanAhead = Math.max(0, plan.preplanAhead);
            v.backgroundPlanning = Optional.ofNullable(plan.background);
            v.warmWhileDisabled = plan.warm;
            return v;
        }

        /**
         * the replanning settings. A drift stated in meters stands as given. Otherwise the
         * threshold is derived from values the config already carries, a larger arrival
         * tolerance or footprint permitting more drift before replanning, and scaled by the
         * stated {@link Sensitivity}. Rate limiting and the blend window are runtime settings
         * and are not derived from the robot.
         */
        private ReplanSettings resolveReplanning(
                RobotFootprint resolvedFootprint, double translationTolerance) {
            if (exactReplan != null) {
                return exactReplan;
            }
            ReplanningConfigs group = replanning != null ? replanning : new ReplanningConfigs();
            ReplanSettings given = group.settings();
            Double scale = group.scale();
            double threshold = given.trackingErrorThresholdM();
            if (scale != null) {
                double derived = Math.max(
                    3.0 * translationTolerance, 0.4 * resolvedFootprint.circumradiusM());
                threshold = derived * scale;
            }
            return new ReplanSettings(given.enabled(), threshold, given.minIntervalS(),
                given.blendDurationS(), given.asyncReplan(), given.mode());
        }

        // a stated lag always wins, then a measured one. Otherwise a hardware model gives a
        // conservative physics-seeded feedforward lead, so the followers are sized to the robot.
        private double resolveFollowerLatency() {
            if (lagS != null) {
                return requireLag(lagS.getAsDouble());
            }
            if (exact) {
                return 0.0;
            }
            if (measured != null && !Double.isNaN(measured.lagS())) {
                return measured.lagS();
            }
            if (module != null && massKg != null && moduleOffsets != null
                    && moduleOffsets.length > 0) {
                return module.deriveFeedforwardLatency(massKg, moduleOffsets.length);
            }
            if (tank != null) {
                return tank.deriveFeedforwardLatency(massKg);
            }
            return 0.0;
        }

        private TrajectoryConstraints resolveConstraints(DrivetrainType type) {
            if (exactConstraints != null) {
                return exactConstraints;
            }
            TrajectoryConstraints hardware = null;
            if (tank != null) {
                hardware = measuredOver(tank.deriveConstraints(massKg));
            } else if (module != null && massKg != null && moduleOffsets != null
                    && moduleOffsets.length > 0) {
                hardware = measuredOver(module.deriveConstraints(massKg, moduleOffsets.length));
            }
            boolean swerve = type == DrivetrainType.SWERVE;
            if (limits != null && (limits.statesLinear() || (!swerve && hardware != null))) {
                return limits.resolveAgainst(hardware, swerve);
            }
            if (hardware != null) {
                return hardware;
            }
            throw new IllegalStateException("TempoConfig needs limits to plan with: withLimits,"
                + " or withModule with withMass and withModuleOffsets, or withTank");
        }

        // the derived constraints with the measured top speed and planning acceleration in place
        // of the motor model's; a limit the team states still applies over them
        private TrajectoryConstraints measuredOver(TrajectoryConstraints derived) {
            if (measured == null) {
                return derived;
            }
            double velocity = measured.maxVelocityMps();
            double acceleration = measured.planningAccelerationMps2();
            return new TrajectoryConstraints(
                Double.isNaN(velocity) ? derived.maxVelocityMps() : velocity,
                Double.isNaN(acceleration) ? derived.maxAccelerationMps2() : acceleration,
                derived.maxCentripetalMps2(), derived.startVelocityMps(), derived.endVelocityMps(),
                derived.maxSteerRateRadps(), derived.maxAngularVelocityRadS(),
                derived.maxAngularAccelerationRadS2());
        }

        private RobotFootprint resolveFootprint() {
            if (frameWidthM != null || bumpers != null) {
                if (footprint != null) {
                    throw new IllegalStateException(
                        "TempoConfig takes withFootprint or withFrame with withBumpers, not both");
                }
                if (frameWidthM == null) {
                    throw new IllegalStateException("TempoConfig needs withFrame beside withBumpers");
                }
                return RobotFootprint.framed(frameWidthM, frameLengthM,
                    bumpers != null ? bumpers : new BumperConfigs());
            }
            if (footprint != null) {
                return footprint;
            }
            if (moduleOffsets != null && moduleOffsets.length > 0) {
                return RobotFootprint.circle(deriveRobotRadiusM(moduleOffsets));
            }
            throw new IllegalStateException("TempoConfig needs the robot's outline: withFrame,"
                + " withFootprint or withModuleOffsets");
        }
    }
}
