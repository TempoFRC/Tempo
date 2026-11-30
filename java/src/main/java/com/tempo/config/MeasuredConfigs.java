package com.tempo.config;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;

import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Time;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;

/**
 * limits measured on the robot by {@link com.tempo.TempoCalibration}. Each measured value takes
 * the place of the one Tempo derives from the motor, gearing, current limit and wheel friction;
 * a limit stated in {@link LimitsConfigs} stays a ceiling over it. Routes plan their acceleration with the smaller of the measured acceleration and
 * deceleration, under the measured acceleration at each speed where the drive speeds up, and a
 * swerve leg that turns while it drives keeps its speed plus its turn rate within the module
 * speed fitted to the measured turning headroom.
 *
 * <p>Paste the block a calibration prints into {@link TempoConfig#withMeasured}, or load the file
 * it saved:
 *
 * <pre>{@code
 * config.withMeasured(new MeasuredConfigs()
 *     .maxVelocity(3.962).maxAcceleration(8.104)
 *     .accelerationAt(1.21, 8.104).accelerationAt(2.37, 6.82).accelerationAt(3.30, 4.10)
 *     .maxDeceleration(7.951)
 *     .maxAngularVelocity(11.03).maxAngularAcceleration(37.07)
 *     .lag(0.042).steeringLag(0.031)
 *     .turningAt(0.99, 8.31, 30.2).turningAt(1.98, 5.52, 22.1));
 *
 * config.withMeasured(MeasuredConfigs.saved());
 * }</pre>
 *
 * <p>Plain numbers are SI: meters per second, meters per second squared, radians per second,
 * radians per second squared and seconds. The typed overloads take WPILib units. A measured
 * wheel radius is read from and written to the saved file, and belongs on the module with
 * {@link ModuleConfigs#wheelRadius(double)}.
 */
public final class MeasuredConfigs {

    /** the file a calibration saves its result to, under the robot's operating directory. */
    public static final String SAVED_FILE = "tempo/calibration.json";

    private double maxVelocityMps = Double.NaN;
    private double maxAccelerationMps2 = Double.NaN;
    private double maxDecelerationMps2 = Double.NaN;
    private double maxAngularVelocityRadS = Double.NaN;
    private double maxAngularAccelerationRadS2 = Double.NaN;
    private double lagS = Double.NaN;
    private double steeringLagS = Double.NaN;
    private double wheelRadiusM = Double.NaN;
    private final List<double[]> acceleration = new ArrayList<>();
    private final List<double[]> turning = new ArrayList<>();

    /** no measured limits yet; add each with the methods below. */
    public MeasuredConfigs() {}

    MeasuredConfigs copy() {
        MeasuredConfigs out = new MeasuredConfigs();
        out.maxVelocityMps = maxVelocityMps;
        out.maxAccelerationMps2 = maxAccelerationMps2;
        out.maxDecelerationMps2 = maxDecelerationMps2;
        out.maxAngularVelocityRadS = maxAngularVelocityRadS;
        out.maxAngularAccelerationRadS2 = maxAngularAccelerationRadS2;
        out.lagS = lagS;
        out.steeringLagS = steeringLagS;
        out.wheelRadiusM = wheelRadiusM;
        for (double[] point : acceleration) out.acceleration.add(point.clone());
        for (double[] point : turning) out.turning.add(point.clone());
        return out;
    }

    /**
     * the limits the last calibration saved on this robot ({@link #savedFile()}), else the copy
     * kept in {@code deploy/tempo/calibration.json}, else none, with a printed note. A file on
     * the robot that cannot be read is ignored with a printed warning. A deploy copy that
     * cannot be read is an error.
     *
     * @return the saved limits, or empty limits when no file exists
     * @throws IllegalArgumentException if the deploy copy cannot be read
     */
    public static MeasuredConfigs saved() {
        Path file = savedFile();
        boolean ignored = false;
        if (Files.isRegularFile(file)) {
            try {
                return read(file);
            } catch (Unreadable damaged) {
                ignored = true;
                if (!com.tempo.internal.TempoConsole.quiet()) {
                    System.err.println("[Tempo] ignored the saved calibration in " + file
                        + ": it cannot be read (" + damaged.getMessage()
                        + "). Run the calibration again to replace it.");
                }
            }
        }
        Path deployed = deployFile();
        if (deployed != null && Files.isRegularFile(deployed)) {
            return fromFile(deployed);
        }
        if (!ignored && !com.tempo.internal.TempoConsole.quiet()) {
            System.err.println("[Tempo] no saved calibration in " + savedFile()
                + "; routes plan with the configured limits until one runs.");
        }
        return new MeasuredConfigs();
    }

    /**
     * the measured limits in {@code file}, a calibration's saved result.
     *
     * @param file a calibration's saved result file
     * @return the limits in the file
     * @throws IllegalArgumentException if the file cannot be read or does not hold a
     *     calibration's result
     */
    public static MeasuredConfigs fromFile(Path file) {
        Objects.requireNonNull(file, "file");
        try {
            return read(file);
        } catch (Unreadable e) {
            throw new IllegalArgumentException("[Tempo] cannot read " + file + ": " + e.getMessage(),
                e.getCause());
        }
    }

    /** why a file gave no limits; the cause is the reader's or the parser's own error. */
    private static final class Unreadable extends Exception {
        private static final long serialVersionUID = 1L;

        Unreadable(String why, Throwable cause) {
            super(firstLine(why), cause);
        }

        // Gson 2.13 follows a parse error with a second line that links its troubleshooting
        // page; the reason goes into a one-line console message.
        private static String firstLine(String why) {
            int end = why.indexOf('\n');
            return (end < 0 ? why : why.substring(0, end)).strip();
        }
    }

    private static MeasuredConfigs read(Path file) throws Unreadable {
        String text;
        try {
            text = Files.readString(file, StandardCharsets.UTF_8);
        } catch (IOException e) {
            throw new Unreadable(e.getMessage() == null ? e.getClass().getSimpleName() : e.getMessage(), e);
        }
        if (text.isBlank()) {
            throw new Unreadable("the file is empty", null);
        }
        try {
            return fromJson(text);
        } catch (RuntimeException e) {
            // the JSON parser's own errors name neither the file nor Tempo
            throw new Unreadable(e.getMessage() == null ? e.getClass().getSimpleName() : e.getMessage(), e);
        }
    }

    /**
     * the measured limits in {@code json}: a calibration's result ({@code tempo.calibration/v1})
     * or its {@code measured} block alone.
     *
     * @param json a {@code tempo.calibration/v1} result, or its {@code measured} block
     * @return the limits in the JSON
     */
    public static MeasuredConfigs fromJson(String json) {
        Objects.requireNonNull(json, "json");
        JsonElement parsed = JsonParser.parseString(json);
        if (!parsed.isJsonObject()) {
            throw new IllegalArgumentException("[Tempo] measured limits are a JSON object");
        }
        JsonObject root = parsed.getAsJsonObject();
        JsonElement measured = root.get("measured");
        if (measured != null && !measured.isJsonObject()) {
            throw new IllegalArgumentException("[Tempo] measured: expected an object");
        }
        JsonObject block = measured != null ? measured.getAsJsonObject() : root;
        MeasuredConfigs out = new MeasuredConfigs();
        Double v;
        if ((v = number(block, "maxVelocityMps")) != null) out.maxVelocity(v);
        if ((v = number(block, "maxAccelerationMps2")) != null) out.maxAcceleration(v);
        if ((v = number(block, "maxDecelerationMps2")) != null) out.maxDeceleration(v);
        if ((v = number(block, "maxAngularVelocityRadS")) != null) out.maxAngularVelocity(v);
        if ((v = number(block, "maxAngularAccelerationRadS2")) != null) {
            out.maxAngularAcceleration(v);
        }
        if ((v = number(block, "lagS")) != null) out.lag(v);
        if ((v = number(block, "steeringLagS")) != null) out.steeringLag(v);
        if ((v = number(block, "wheelRadiusM")) != null) out.wheelRadiusM = positive("wheel radius", v);
        for (double[] p : points(block, "acceleration", 2, "[speed, acceleration] pairs")) {
            out.accelerationAt(p[0], p[1]);
        }
        for (double[] p : points(block, "turning", 3, "[speed, rate, acceleration] triples")) {
            out.turningAt(p[0], p[1], p[2]);
        }
        out.requireAccelerationFromRest();
        return out;
    }

    /**
     * refuse an acceleration curve whose slowest point has no acceleration: the core refuses a
     * curve that starts at none, and a config built on one plans with an acceleration of zero.
     * A curve is checked whole, as a file is read and as a config takes these limits, since
     * points may be added in any order.
     */
    void requireAccelerationFromRest() {
        double[] slowest = acceleration.stream()
            .min((x, y) -> Double.compare(x[0], y[0])).orElse(null);
        if (slowest != null && slowest[1] <= 0.0) {
            throw new IllegalArgumentException("[Tempo] measured.acceleration: the slowest point"
                + " needs a positive acceleration");
        }
    }

    // a JSON number, or null where the key is absent or null. A string or a boolean is refused,
    // as the core refuses it in a config.
    private static Double number(JsonObject block, String key) {
        JsonElement value = block.get(key);
        if (value == null || value.isJsonNull()) return null;
        return numberOf(value, "measured." + key);
    }

    private static double numberOf(JsonElement value, String what) {
        if (!value.isJsonPrimitive() || !value.getAsJsonPrimitive().isNumber()) {
            throw new IllegalArgumentException("[Tempo] " + what + ": expected a number");
        }
        return value.getAsDouble();
    }

    private static List<double[]> points(JsonObject block, String key, int size, String shape) {
        JsonElement value = block.get(key);
        List<double[]> out = new ArrayList<>();
        if (value == null || value.isJsonNull()) return out;
        String what = "measured." + key;
        if (!value.isJsonArray()) {
            throw new IllegalArgumentException("[Tempo] " + what + ": expected " + shape);
        }
        for (JsonElement point : value.getAsJsonArray()) {
            if (!point.isJsonArray() || point.getAsJsonArray().size() != size) {
                throw new IllegalArgumentException("[Tempo] " + what + ": expected " + shape);
            }
            double[] p = new double[size];
            for (int i = 0; i < size; i++) p[i] = numberOf(point.getAsJsonArray().get(i), what);
            out.add(p);
        }
        return out;
    }

    /**
     * where a calibration saves its result on this robot: {@code tempo/calibration.json} under
     * the operating directory, {@code /home/lvuser} on a roboRIO and {@code /home/systemcore} on a
     * SystemCore, which a deploy leaves alone.
     *
     * @return the path a calibration saves to and {@link #saved()} reads first
     */
    public static Path savedFile() {
        Path override = savedFileOverride;
        return override != null ? override
            : edu.wpi.first.wpilibj.Filesystem.getOperatingDirectory().toPath().resolve(SAVED_FILE);
    }

    private static volatile Path savedFileOverride;

    /**
     * save to and read from {@code file} instead; null restores the default. A test seam.
     *
     * @param file the file to use, or null for the default
     */
    public static void savedFileForTesting(Path file) {
        savedFileOverride = file;
    }

    private static volatile Path deployFileOverride;

    /** read the deploy copy from {@code file} instead; null restores the default. A test seam. */
    static void deployFileForTesting(Path file) {
        deployFileOverride = file;
    }

    // the deploy copy, or null where a test's saved file stands alone
    private static Path deployFile() {
        Path override = deployFileOverride;
        if (override != null) return override;
        if (savedFileOverride != null) return null;
        return edu.wpi.first.wpilibj.Filesystem.getDeployDirectory().toPath()
            .resolve("tempo").resolve("calibration.json");
    }

    private static double positive(String what, double value) {
        if (!Double.isFinite(value) || value <= 0.0) {
            throw new IllegalArgumentException(
                "[Tempo] a measured " + what + " must be finite and positive; got " + value);
        }
        return value;
    }

    /**
     * the measured top speed (m/s).
     *
     * @param mps the measured top speed, in meters per second; finite and positive
     * @return this {@code MeasuredConfigs}, for chaining
     */
    public MeasuredConfigs maxVelocity(double mps) {
        maxVelocityMps = positive("top speed", mps);
        return this;
    }

    /**
     * the measured top speed.
     *
     * @param velocity the measured top speed; finite and positive
     * @return this {@code MeasuredConfigs}, for chaining
     */
    public MeasuredConfigs maxVelocity(LinearVelocity velocity) {
        return maxVelocity(velocity.in(edu.wpi.first.units.Units.MetersPerSecond));
    }

    /**
     * the measured acceleration (m/s^2).
     *
     * @param mps2 the measured acceleration, in meters per second squared; finite and positive
     * @return this {@code MeasuredConfigs}, for chaining
     */
    public MeasuredConfigs maxAcceleration(double mps2) {
        maxAccelerationMps2 = positive("acceleration", mps2);
        return this;
    }

    /**
     * the measured acceleration.
     *
     * @param acceleration the measured acceleration; finite and positive
     * @return this {@code MeasuredConfigs}, for chaining
     */
    public MeasuredConfigs maxAcceleration(LinearAcceleration acceleration) {
        return maxAcceleration(acceleration.in(edu.wpi.first.units.Units.MetersPerSecondPerSecond));
    }

    /**
     * one point of the acceleration curve: the acceleration (m/s^2) the robot reached while
     * speeding up through {@code speedMps}. Routes speed up within the curve, read on a straight
     * line between points, the slowest point's below them and the fastest's beyond them; a point
     * reading more than a slower one is lowered to it.
     *
     * @param speedMps the speed of the point, in meters per second; not negative
     * @param accelerationMps2 the acceleration reached through that speed, in meters per second
     *     squared; not negative, and positive at the slowest point, which a config checks as it
     *     takes these limits
     * @return this {@code MeasuredConfigs}, for chaining
     */
    public MeasuredConfigs accelerationAt(double speedMps, double accelerationMps2) {
        if (!Double.isFinite(speedMps) || speedMps < 0.0 || !Double.isFinite(accelerationMps2)
                || accelerationMps2 < 0.0) {
            throw new IllegalArgumentException("[Tempo] an acceleration point needs a finite speed"
                + " and acceleration, neither negative; got " + speedMps + ", " + accelerationMps2);
        }
        acceleration.add(new double[] {speedMps, accelerationMps2});
        return this;
    }

    /**
     * one point of the acceleration curve.
     *
     * @param speed the speed of the point; not negative
     * @param acceleration the acceleration reached through that speed; not negative
     * @return this {@code MeasuredConfigs}, for chaining
     */
    public MeasuredConfigs accelerationAt(LinearVelocity speed, LinearAcceleration acceleration) {
        return accelerationAt(speed.in(edu.wpi.first.units.Units.MetersPerSecond),
            acceleration.in(edu.wpi.first.units.Units.MetersPerSecondPerSecond));
    }

    /**
     * the measured braking deceleration (m/s^2).
     *
     * @param mps2 the measured braking deceleration, in meters per second squared; finite and
     *     positive
     * @return this {@code MeasuredConfigs}, for chaining
     */
    public MeasuredConfigs maxDeceleration(double mps2) {
        maxDecelerationMps2 = positive("deceleration", mps2);
        return this;
    }

    /**
     * the measured braking deceleration.
     *
     * @param deceleration the measured braking deceleration; finite and positive
     * @return this {@code MeasuredConfigs}, for chaining
     */
    public MeasuredConfigs maxDeceleration(LinearAcceleration deceleration) {
        return maxDeceleration(deceleration.in(edu.wpi.first.units.Units.MetersPerSecondPerSecond));
    }

    /**
     * the measured top turn rate in place (rad/s).
     *
     * @param radPerSec the measured top turn rate, in radians per second; finite and positive
     * @return this {@code MeasuredConfigs}, for chaining
     */
    public MeasuredConfigs maxAngularVelocity(double radPerSec) {
        maxAngularVelocityRadS = positive("turn rate", radPerSec);
        return this;
    }

    /**
     * the measured top turn rate in place.
     *
     * @param rate the measured top turn rate; finite and positive
     * @return this {@code MeasuredConfigs}, for chaining
     */
    public MeasuredConfigs maxAngularVelocity(AngularVelocity rate) {
        return maxAngularVelocity(rate.in(edu.wpi.first.units.Units.RadiansPerSecond));
    }

    /**
     * the measured angular acceleration in place (rad/s^2).
     *
     * @param radPerSec2 the measured angular acceleration, in radians per second squared; finite
     *     and positive
     * @return this {@code MeasuredConfigs}, for chaining
     */
    public MeasuredConfigs maxAngularAcceleration(double radPerSec2) {
        maxAngularAccelerationRadS2 = positive("angular acceleration", radPerSec2);
        return this;
    }

    /**
     * the measured angular acceleration in place.
     *
     * @param acceleration the measured angular acceleration; finite and positive
     * @return this {@code MeasuredConfigs}, for chaining
     */
    public MeasuredConfigs maxAngularAcceleration(AngularAcceleration acceleration) {
        return maxAngularAcceleration(
            acceleration.in(edu.wpi.first.units.Units.RadiansPerSecondPerSecond));
    }

    /**
     * the measured command lag (s): how long after a command the drivetrain moves with it. It
     * becomes the follower latency unless the drivetrain config states one.
     *
     * @param seconds the measured command lag, in seconds; not negative
     * @return this {@code MeasuredConfigs}, for chaining
     */
    public MeasuredConfigs lag(double seconds) {
        if (!Double.isFinite(seconds) || seconds < 0.0) {
            throw new IllegalArgumentException(
                "[Tempo] a measured lag must be finite and not negative; got " + seconds);
        }
        lagS = seconds;
        return this;
    }

    /**
     * the measured command lag.
     *
     * @param lag the measured command lag; not negative
     * @return this {@code MeasuredConfigs}, for chaining
     */
    public MeasuredConfigs lag(Time lag) {
        return lag(lag.in(edu.wpi.first.units.Units.Seconds));
    }

    /**
     * the measured steering lag (s) of a swerve drive: how long after a command the robot
     * travels in the direction commanded, where {@link #lag(double)} is how long after it the
     * wheels reach the speed commanded. Where the follower latency is the measured lag, the
     * direction of the route's motion is sent this much ahead and its speed the lag ahead.
     *
     * @param seconds the measured steering lag, in seconds; not negative
     * @return this {@code MeasuredConfigs}, for chaining
     */
    public MeasuredConfigs steeringLag(double seconds) {
        if (!Double.isFinite(seconds) || seconds < 0.0) {
            throw new IllegalArgumentException(
                "[Tempo] a measured steering lag must be finite and not negative; got " + seconds);
        }
        steeringLagS = seconds;
        return this;
    }

    /**
     * the measured steering lag of a swerve drive.
     *
     * @param lag the measured steering lag; not negative
     * @return this {@code MeasuredConfigs}, for chaining
     */
    public MeasuredConfigs steeringLag(Time lag) {
        return steeringLag(lag.in(edu.wpi.first.units.Units.Seconds));
    }

    /**
     * one point of the turning headroom: the turn rate (rad/s) and angular acceleration
     * (rad/s^2) the robot reached while driving at {@code speedMps}.
     *
     * @param speedMps the speed of the point, in meters per second; not negative
     * @param rateRadPerSec the turn rate reached at that speed, in radians per second; not negative
     * @param accelerationRadPerSec2 the angular acceleration reached at that speed, in radians per
     *     second squared; finite and positive
     * @return this {@code MeasuredConfigs}, for chaining
     */
    public MeasuredConfigs turningAt(double speedMps, double rateRadPerSec,
            double accelerationRadPerSec2) {
        if (!Double.isFinite(speedMps) || speedMps < 0.0 || !Double.isFinite(rateRadPerSec)
                || rateRadPerSec < 0.0) {
            throw new IllegalArgumentException("[Tempo] a turning point needs a finite speed and"
                + " turn rate, neither negative; got " + speedMps + ", " + rateRadPerSec);
        }
        turning.add(new double[] {speedMps, rateRadPerSec,
            positive("turning acceleration", accelerationRadPerSec2)});
        return this;
    }

    /**
     * one point of the turning headroom.
     *
     * @param speed the speed of the point; not negative
     * @param rate the turn rate reached at that speed; not negative
     * @param acceleration the angular acceleration reached at that speed; finite and positive
     * @return this {@code MeasuredConfigs}, for chaining
     */
    public MeasuredConfigs turningAt(LinearVelocity speed, AngularVelocity rate,
            AngularAcceleration acceleration) {
        return turningAt(speed.in(edu.wpi.first.units.Units.MetersPerSecond),
            rate.in(edu.wpi.first.units.Units.RadiansPerSecond),
            acceleration.in(edu.wpi.first.units.Units.RadiansPerSecondPerSecond));
    }

    /**
     * the measured top speed (m/s), NaN where not measured.
     *
     * @return the top speed in meters per second, or NaN
     */
    public double maxVelocityMps() { return maxVelocityMps; }
    /**
     * the measured acceleration (m/s^2), NaN where not measured.
     *
     * @return the acceleration in meters per second squared, or NaN
     */
    public double maxAccelerationMps2() { return maxAccelerationMps2; }
    /**
     * the measured deceleration (m/s^2), NaN where not measured.
     *
     * @return the deceleration in meters per second squared, or NaN
     */
    public double maxDecelerationMps2() { return maxDecelerationMps2; }
    /**
     * the measured top turn rate (rad/s), NaN where not measured.
     *
     * @return the turn rate in radians per second, or NaN
     */
    public double maxAngularVelocityRadS() { return maxAngularVelocityRadS; }
    /**
     * the measured angular acceleration (rad/s^2), NaN where not measured.
     *
     * @return the angular acceleration in radians per second squared, or NaN
     */
    public double maxAngularAccelerationRadS2() { return maxAngularAccelerationRadS2; }
    /**
     * the measured command lag (s), NaN where not measured.
     *
     * @return the lag in seconds, or NaN
     */
    public double lagS() { return lagS; }
    /**
     * the measured steering lag (s), NaN where not measured.
     *
     * @return the steering lag in seconds, or NaN
     */
    public double steeringLagS() { return steeringLagS; }
    /**
     * the measured wheel radius (m), NaN where not measured.
     *
     * @return the wheel radius in meters, or NaN
     */
    public double wheelRadiusM() { return wheelRadiusM; }

    /**
     * the acceleration curve, {@code {speed, acceleration}} per point.
     *
     * @return a copy of the points, speed in meters per second and acceleration in meters per
     *     second squared
     */
    public double[][] acceleration() {
        return acceleration.stream().map(double[]::clone).toArray(double[][]::new);
    }

    /**
     * the turning headroom, {@code {speed, rate, acceleration}} per point.
     *
     * @return a copy of the points, speed in meters per second, rate in radians per second and
     *     acceleration in radians per second squared
     */
    public double[][] turning() {
        return turning.stream().map(double[]::clone).toArray(double[][]::new);
    }

    /**
     * the acceleration routes plan with: the smaller of the measured acceleration (else the
     * acceleration curve's slowest point) and deceleration, NaN with neither.
     *
     * @return the planning acceleration in meters per second squared, or NaN
     */
    public double planningAccelerationMps2() {
        double launch = maxAccelerationMps2;
        if (Double.isNaN(launch) && !acceleration.isEmpty()) {
            launch = acceleration.stream().min((a, b) -> Double.compare(a[0], b[0])).get()[1];
        }
        if (Double.isNaN(launch)) return maxDecelerationMps2;
        if (Double.isNaN(maxDecelerationMps2)) return launch;
        return Math.min(launch, maxDecelerationMps2);
    }

    /**
     * whether nothing was measured.
     *
     * @return true if no value or point is set
     */
    public boolean isEmpty() {
        return Double.isNaN(maxVelocityMps) && Double.isNaN(maxAccelerationMps2)
            && Double.isNaN(maxDecelerationMps2) && Double.isNaN(maxAngularVelocityRadS)
            && Double.isNaN(maxAngularAccelerationRadS2) && Double.isNaN(lagS)
            && Double.isNaN(steeringLagS) && Double.isNaN(wheelRadiusM) && acceleration.isEmpty() && turning.isEmpty();
    }

    /**
     * the route config's {@code measured} block.
     *
     * @return the measured values as JSON, unset values left out
     */
    public JsonObject toJson() {
        JsonObject out = new JsonObject();
        put(out, "maxVelocityMps", maxVelocityMps);
        put(out, "maxAccelerationMps2", maxAccelerationMps2);
        put(out, "maxDecelerationMps2", maxDecelerationMps2);
        put(out, "maxAngularVelocityRadS", maxAngularVelocityRadS);
        put(out, "maxAngularAccelerationRadS2", maxAngularAccelerationRadS2);
        put(out, "lagS", lagS);
        put(out, "steeringLagS", steeringLagS);
        put(out, "wheelRadiusM", wheelRadiusM);
        if (!acceleration.isEmpty()) {
            JsonArray points = new JsonArray();
            for (double[] p : acceleration) {
                JsonArray point = new JsonArray();
                for (double x : p) point.add(x);
                points.add(point);
            }
            out.add("acceleration", points);
        }
        if (!turning.isEmpty()) {
            JsonArray points = new JsonArray();
            for (double[] p : turning) {
                JsonArray point = new JsonArray();
                for (double x : p) point.add(x);
                points.add(point);
            }
            out.add("turning", points);
        }
        return out;
    }

    private static void put(JsonObject out, String key, double value) {
        if (!Double.isNaN(value)) out.addProperty(key, value);
    }

    @Override public String toString() {
        return "MeasuredConfigs" + toJson();
    }
}
