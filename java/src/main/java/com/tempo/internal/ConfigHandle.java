package com.tempo.internal;

import com.google.gson.JsonArray;
import com.google.gson.JsonNull;
import com.google.gson.JsonObject;
import com.sun.jna.Pointer;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.TempoConfig;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;

import java.lang.ref.Cleaner;
import java.lang.ref.Reference;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;

/**
 * a robot configuration as the core holds it for routes ({@code tempo_config_new_v1},
 * {@code tempo.route-config/v1}): the route settings every runtime starts from, each speed
 * level's limits and the angular caps routes run under. A config is immutable, so each one is
 * written to the core once and every runtime built under it shares the handle; a config whose
 * blob matches an earlier one's shares that one's handle. Runtimes built from it keep what
 * they need, so the handle is released once nothing in Java holds it.
 */
public final class ConfigHandle {

    /** releases the core handles of configs and routes nothing reaches any more. */
    static final Cleaner CLEANER = Cleaner.create(runnable -> {
        Thread thread = new Thread(runnable, "Tempo handle cleaner");
        thread.setDaemon(true);
        return thread;
    });

    private static final int CACHED_CONFIGS = 4;

    // the configs asked about most recently, newest first, with their handles.
    private static final List<Entry> ENTRIES = new ArrayList<>();
    private static volatile Entry newest;

    private record Entry(TempoConfig config, ConfigHandle handle) {}

    private final Pointer pointer;
    private final String blob;
    private final String coreRefusal;
    // why the angular caps cannot be read, where the core refuses even the config's robot radius,
    // which only they read; null otherwise.
    private final String angularRefusal;
    // each speed level's limits, read once; null for a level not read yet or that refuses.
    private final TrajectoryConstraints[] levels = new TrajectoryConstraints[4];
    private volatile double[] angular;
    private volatile double[] angularCeilings;

    private ConfigHandle(Pointer pointer, String blob, String coreRefusal) {
        this(pointer, blob, coreRefusal, null);
    }

    private ConfigHandle(Pointer pointer, String blob, String coreRefusal,
            String angularRefusal) {
        this.pointer = pointer;
        this.blob = blob;
        this.coreRefusal = coreRefusal;
        this.angularRefusal = angularRefusal;
        if (pointer != null) {
            CLEANER.register(this, new Free(pointer));
        }
    }

    private record Free(Pointer pointer) implements Runnable {
        @Override public void run() {
            TempoNative.INSTANCE.tempo_config_free_v1(pointer);
        }
    }

    /** the core's reading of {@code config}. */
    public static ConfigHandle of(TempoConfig config) {
        java.util.Objects.requireNonNull(config, "config");
        config = ConfigAccess.frozen(config);
        Entry held = newest;
        if (held != null && held.config == config) return held.handle;
        synchronized (ENTRIES) {
            for (Entry entry : ENTRIES) {
                if (entry.config == config) {
                    newest = entry;
                    return entry.handle;
                }
            }
        }
        String blob = blob(config);
        ConfigHandle handle = null;
        synchronized (ENTRIES) {
            for (Entry entry : ENTRIES) {
                if (entry.config == config) {
                    newest = entry;
                    return entry.handle;
                }
                if (handle == null && entry.handle.blob.equals(blob)) handle = entry.handle;
            }
        }
        // the core reads a new config outside the lock, so a loop asking about another config
        // never waits on a helper's read.
        ConfigHandle fresh = handle != null ? handle : read(blob);
        synchronized (ENTRIES) {
            for (Entry entry : ENTRIES) {
                if (entry.config == config) {
                    newest = entry;
                    return entry.handle;
                }
                if (entry.handle.blob.equals(blob)) fresh = entry.handle;
            }
            Entry entry = new Entry(config, fresh);
            ENTRIES.add(0, entry);
            if (ENTRIES.size() > CACHED_CONFIGS) ENTRIES.remove(ENTRIES.size() - 1);
            newest = entry;
            return fresh;
        }
    }

    private static ConfigHandle read(String blob) {
        Pointer pointer = create(blob);
        warnMeasured(pointer, blob);
        if (pointer != null) return new ConfigHandle(pointer, blob, null);
        String refusal = lastError();
        // the core refuses the route settings: every route built under the config reports it
        // as the core rejecting the route, while the speed levels and angular caps, which the
        // settings give only the robot radius and a mecanum turn radius, still resolve
        JsonObject fallback = com.google.gson.JsonParser.parseString(blob).getAsJsonObject();
        JsonObject plain = plainSettings(fallback.getAsJsonObject("route"));
        fallback.add("route", plain);
        Pointer plainPointer = create(fallback.toString());
        if (plainPointer != null) return new ConfigHandle(plainPointer, blob, refusal);
        // the robot radius itself is refused (a footprint that is not a finite size): the
        // speed levels never read it, so they still resolve, and neither do a differential
        // drive's angular caps; any other drive's angular caps refuse
        String radiusRefusal = lastError();
        plain.addProperty("robotRadiusM", 1.0);
        boolean differential = "differential".equals(fallback.get("drivetrain").getAsString());
        return new ConfigHandle(create(fallback.toString()), blob, refusal,
            differential ? null : radiusRefusal);
    }

    private static Pointer create(String blob) {
        byte[] bytes = blob.getBytes(StandardCharsets.UTF_8);
        return TempoNative.INSTANCE.tempo_config_new_v1(bytes, bytes.length);
    }

    private static String lastError() {
        String why = TempoNative.INSTANCE.tempo_last_error();
        return why == null ? "" : why;
    }

    /** route settings that hold only what the speed levels and angular caps read. */
    private static JsonObject plainSettings(JsonObject settings) {
        JsonObject out = new JsonObject();
        out.add("robotRadiusM", settings.get("robotRadiusM"));
        out.add("gains", AuthoringQuery.numbers(0, 0, 0, 0, 0, 0));
        JsonObject replan = new JsonObject();
        replan.addProperty("enabled", false);
        replan.addProperty("trackingErrorThresholdM", 0.0);
        replan.addProperty("minIntervalS", 0.0);
        replan.addProperty("blendDurationS", 0.0);
        out.add("replan", replan);
        out.addProperty("translationTolM", 0.0);
        out.addProperty("rotationTolRad", 0.0);
        if (settings.has("mecanum")) {
            JsonObject mecanum = new JsonObject();
            mecanum.addProperty("strafeEfficiency", 1.0);
            JsonObject stated = settings.getAsJsonObject("mecanum");
            if (stated.has("turnRadiusM")) mecanum.add("turnRadiusM", stated.get("turnRadiusM"));
            out.add("mecanum", mecanum);
        }
        return out;
    }

    /** the native handle, null where the core refused even the plain settings. */
    public Pointer pointer() {
        return pointer;
    }

    /** the blob the handle was read from. */
    public String blob() {
        return blob;
    }

    /**
     * why the core refuses the config's route settings, which a route built under it reports as
     * the core rejecting the route; null where it reads them.
     */
    public String coreRefusal() {
        return coreRefusal;
    }

    /**
     * speed level {@code level}'s limits ({@code 0} FULL to {@code 3} CRAWL).
     *
     * @throws IllegalArgumentException where the drive cannot give the level, with the core's text
     */
    public TrajectoryConstraints speed(int level) {
        TrajectoryConstraints held = levels[level];
        if (held != null) return held;
        double[] out = new double[8];
        int status = pointer == null ? -1
            : TempoNative.INSTANCE.tempo_config_speed_v1(pointer, (byte) level, out);
        Reference.reachabilityFence(this);
        check(status);
        requireFinite(out);
        TrajectoryConstraints limits = new TrajectoryConstraints(
            out[0], out[1], out[2], out[3], out[4], out[5], out[6], out[7]);
        levels[level] = limits;
        return limits;
    }

    /**
     * the {@code {velocity, acceleration}} angular caps routes run under, 0 for none.
     *
     * @throws IllegalArgumentException where the default caps need a {@code Speed.FULL} the drive
     *     cannot give, with the core's text
     */
    public double[] angular() {
        double[] held = angular;
        if (held != null) return held;
        if (angularRefusal != null) throw new IllegalStateException(angularRefusal);
        double[] out = new double[2];
        int status = pointer == null ? -1
            : TempoNative.INSTANCE.tempo_config_angular_v1(pointer, out);
        Reference.reachabilityFence(this);
        check(status);
        requireFinite(out);
        angular = out;
        return out;
    }

    /**
     * the drivetrain's {@code {turn rate, angular acceleration}} ceilings as the core reads them
     * ({@code ResolvedConfig::angular_ceilings}): measured ones, else simple physics; infinite
     * where unknown.
     */
    public double[] angularCeilings() {
        double[] held = angularCeilings;
        if (held != null) return held;
        JsonObject request = new JsonObject();
        request.addProperty("op", "angularCeilings");
        request.addProperty("config", blob);
        JsonArray answer = AuthoringQuery.call(request, null).getAsJsonArray();
        double[] out = new double[2];
        for (int i = 0; i < 2; i++) {
            out[i] = answer.get(i).isJsonNull() ? Double.POSITIVE_INFINITY
                : answer.get(i).getAsDouble();
        }
        angularCeilings = out;
        return out;
    }

    /**
     * the {@code {velocity, acceleration, centripetal acceleration, turn rate, angular
     * acceleration}} every command a route sends is bounded by
     * ({@code ResolvedConfig::command_ceilings}): the drivetrain's simple-physics ceilings,
     * which measured limits do not lower; infinite where unknown. Null with no drive model,
     * where each leg's limits bound its commands.
     */
    public double[] commandCeilings() {
        JsonObject request = new JsonObject();
        request.addProperty("op", "commandCeilings");
        request.addProperty("config", blob);
        com.google.gson.JsonElement answer = AuthoringQuery.call(request, null);
        if (answer.isJsonNull()) return null;
        JsonArray values = answer.getAsJsonArray();
        double[] out = new double[5];
        for (int i = 0; i < out.length; i++) {
            out[i] = values.get(i).isJsonNull() ? Double.POSITIVE_INFINITY
                : values.get(i).getAsDouble();
        }
        return out;
    }

    /**
     * {@code config}'s limits as routes plan them: the velocity, acceleration and centripetal
     * acceleration within {@code Speed.FULL}'s, and a finite angular limit within the
     * drivetrain's angular ceilings. A value within them stays as it is, and a config whose
     * drive model gives no FULL keeps its values. Mirrors Python
     * {@code _route_config.within_drivetrain}.
     */
    public static TrajectoryConstraints withinDrivetrain(TempoConfig config) {
        TrajectoryConstraints c = config.constraints();
        TrajectoryConstraints full;
        double[] ceilings;
        try {
            ConfigHandle handle = of(config);
            full = handle.speed(0);
            ceilings = handle.angularCeilings();
        } catch (RuntimeException refused) {
            return c;
        }
        return new TrajectoryConstraints(
            Math.min(c.maxVelocityMps(), full.maxVelocityMps()),
            Math.min(c.maxAccelerationMps2(), full.maxAccelerationMps2()),
            Math.min(c.maxCentripetalMps2(), full.maxCentripetalMps2()),
            c.startVelocityMps(), c.endVelocityMps(), c.maxSteerRateRadps(),
            withinFinite(c.maxAngularVelocityRadS(), ceilings[0]),
            withinFinite(c.maxAngularAccelerationRadS2(), ceilings[1]));
    }

    /**
     * {@code config}'s robot-wide {@code {turn rate, angular acceleration}} caps within the
     * drivetrain's angular ceilings: zero (unstated) stays zero, and an infinite cap takes the
     * ceiling where one is known.
     */
    public static double[] robotAngularWithinDrivetrain(TempoConfig config) {
        double[] stated = {config.maxAngularVelocityRadps(), config.maxAngularAccelerationRadps2()};
        double[] ceilings;
        try {
            ceilings = of(config).angularCeilings();
        } catch (RuntimeException refused) {
            return stated;
        }
        return new double[] {stated[0] > ceilings[0] ? ceilings[0] : stated[0],
            stated[1] > ceilings[1] ? ceilings[1] : stated[1]};
    }

    private static double withinFinite(double limit, double ceiling) {
        return Double.isFinite(limit) && limit > ceiling ? ceiling : limit;
    }

    private void check(int status) {
        if (status == 0) return;
        String why = pointer == null ? coreRefusal : lastError();
        if (status == 1) throw new IllegalArgumentException(why);
        throw new IllegalStateException(why);
    }

    /**
     * a limit that is not a finite number: the authoring queries these readings replace answered
     * it as JSON null, which reading as a number threw.
     */
    private static void requireFinite(double[] values) {
        for (double value : values) {
            if (!Double.isFinite(value)) throw new UnsupportedOperationException("JsonNull");
        }
    }

    /** whether every route resolves the same under this config and {@code other}. */
    public boolean sameRoute(ConfigHandle other) {
        if (this == other) return true;
        if (pointer == null || other.pointer == null || coreRefusal != null
                || other.coreRefusal != null) {
            return blob.equals(other.blob);
        }
        int same = TempoNative.INSTANCE.tempo_config_same_route_v1(pointer, other.pointer);
        Reference.reachabilityFence(this);
        Reference.reachabilityFence(other);
        return same == 1;
    }

    /** forget the configs asked about. A test seam. */
    public static void forgetForTesting() {
        synchronized (ENTRIES) {
            ENTRIES.clear();
            newest = null;
        }
    }

    /**
     * the {@code tempo.route-config/v1} blob for {@code config}: its route settings, and what
     * the speed levels, angular caps, track width and terrain caps resolve from.
     */
    public static String blob(TempoConfig config) {
        JsonObject out = new JsonObject();
        out.addProperty("schema", "tempo.route-config/v1");
        out.add("route", settingsBlock(config));
        TrajectoryConstraints c = config.constraints();
        out.add("constraints", AuthoringQuery.numbers(c.maxVelocityMps(), c.maxAccelerationMps2(),
            c.maxCentripetalMps2(), c.startVelocityMps(), c.endVelocityMps(),
            c.maxSteerRateRadps(), c.maxAngularVelocityRadS(), c.maxAngularAccelerationRadS2()));
        out.add("angular", AuthoringQuery.numbers(config.maxAngularVelocityRadps(),
            config.maxAngularAccelerationRadps2()));
        boolean mecanum = config.drivetrainType() == TempoConfig.DrivetrainType.MECANUM;
        out.addProperty("drivetrain", config.isDifferential() ? "differential"
            : mecanum ? "mecanum" : "swerve");
        out.add("physics", physics(config));
        // a mecanum drive's lever arm is its wheels', a swerve drive's its modules'
        TempoConfig.Mecanum stated = config.mecanum();
        out.add("wheelOffsets", points(mecanum
            ? stated == null || stated.wheelOffsets() == null ? List.of() : stated.wheelOffsets()
            : config.moduleOffsets() == null ? List.of() : List.of(config.moduleOffsets())));
        out.add("outline", points(config.footprint().vertices()));
        double[] frame = FrameAccess.frameAndBumpersM(config.footprint());
        if (frame != null) {
            out.add("frame", AuthoringQuery.numbers(frame[0], frame[1]));
            if (frame.length >= 6) {
                out.add("bumpers", AuthoringQuery.numbers(frame[2], frame[3], frame[4], frame[5]));
            }
        }
        out.add("trackWidthM", AuthoringQuery.numbers(config.trackWidthM()).get(0));
        // a terrain's own entry wins over the default; one that is not a finite positive cap
        // leaves the terrain uncapped, which null says
        JsonObject caps = new JsonObject();
        for (Map.Entry<String, Double> entry
                : new TreeMap<>(config.terrain().perIdCapMps()).entrySet()) {
            double cap = entry.getValue();
            caps.add(entry.getKey(), Double.isFinite(cap) && cap > 0.0
                ? AuthoringQuery.numbers(cap).get(0) : JsonNull.INSTANCE);
        }
        out.add("terrainCaps", caps);
        out.add("terrainDefaultCapMps",
            AuthoringQuery.numbers(config.terrain().defaultCapMps()).get(0));
        com.tempo.config.MeasuredConfigs measured = config.measuredLimits();
        if (measured != null && !measured.isEmpty()) {
            out.add("measured", measured.toJson());
        }
        return out.toString();
    }

    /**
     * the blob for {@code config} without its measured limits: the drive model's own reading,
     * which a calibration compares with what it measures.
     */
    public static String unmeasuredBlob(TempoConfig config) {
        JsonObject out = com.google.gson.JsonParser.parseString(blob(config)).getAsJsonObject();
        out.remove("measured");
        return out.toString();
    }

    /** the core's reading of {@code blob}, not cached. */
    public static ConfigHandle ofBlob(String blob) {
        return read(blob);
    }

    // the measured-limit warnings already printed, so each prints once
    private static final java.util.Set<String> WARNED =
        java.util.Collections.synchronizedSet(new java.util.HashSet<>());

    /** print the core's warning where the measured limits differ from the drive model, once. */
    private static void warnMeasured(Pointer pointer, String blob) {
        if (pointer == null || !blob.contains("\"measured\"")) return;
        byte[] buf = new byte[1024];
        int length = TempoNative.INSTANCE.tempo_config_measured_warning_v1(pointer, buf, buf.length);
        if (length > buf.length) {
            buf = new byte[length];
            length = TempoNative.INSTANCE.tempo_config_measured_warning_v1(pointer, buf, buf.length);
        }
        if (length <= 0) return;
        String warning = new String(buf, 0, length, StandardCharsets.UTF_8);
        if (WARNED.add(warning) && !TempoConsole.quiet()) System.err.println(warning);
    }

    // the drive model Speed has always taken: four modules' hardware when the config keeps it,
    // else a differential drive's two sides, each side's force its net wheel torque over its
    // wheel radius.
    private static com.google.gson.JsonElement physics(TempoConfig config) {
        JsonObject out = new JsonObject();
        JsonArray groups = new JsonArray();
        if (config.hasModulePhysics()) {
            var module = config.moduleConfig();
            out.add("speedMps", AuthoringQuery.numbers(module.maxDriveSpeedMps()).get(0));
            out.add("wheelCof", AuthoringQuery.numbers(module.wheelCof()).get(0));
            JsonObject group = group(module.driveMotor(), module.driveCurrentLimitA(),
                module.driveMotorCount(), module.wheelRadiusM(), config.moduleOffsets().length);
            module.supplyCurrentLimitA().ifPresent(
                amps -> group.add("supplyCurrent", AuthoringQuery.numbers(amps).get(0)));
            groups.add(group);
        } else if (config.differentialConfig() != null) {
            var drive = config.differentialConfig();
            out.add("speedMps", AuthoringQuery.numbers(drive.maxDriveSpeedMps()).get(0));
            out.add("wheelCof", AuthoringQuery.numbers(drive.wheelCof()).get(0));
            for (var side : List.of(drive.left(), drive.right())) {
                groups.add(group(side.driveMotor(), side.driveCurrentLimitA(), side.motorCount(),
                    side.wheelRadiusM(), 1));
            }
        } else {
            return JsonNull.INSTANCE;
        }
        out.add("massKg", AuthoringQuery.numbers(config.robotMassKg()).get(0));
        out.add("groups", groups);
        return out;
    }

    private static JsonObject group(DCMotor motor, double currentA, int count, double radiusM,
            int wheels) {
        JsonObject out = new JsonObject();
        out.add("radius", AuthoringQuery.numbers(radiusM).get(0));
        out.addProperty("wheels", wheels);
        out.add("current", AuthoringQuery.numbers(currentA).get(0));
        out.addProperty("count", count);
        JsonObject constants = new JsonObject();
        constants.add("nominalVoltage", AuthoringQuery.numbers(motor.nominalVoltageVolts).get(0));
        constants.add("stallTorque", AuthoringQuery.numbers(motor.stallTorqueNewtonMeters).get(0));
        constants.add("stallCurrent", AuthoringQuery.numbers(motor.stallCurrentAmps).get(0));
        constants.add("freeCurrent", AuthoringQuery.numbers(motor.freeCurrentAmps).get(0));
        constants.add("freeSpeed", AuthoringQuery.numbers(motor.freeSpeedRadPerSec).get(0));
        out.add("motor", constants);
        return out;
    }

    private static JsonArray points(List<Translation2d> translations) {
        JsonArray out = new JsonArray();
        for (Translation2d t : translations) out.add(AuthoringQuery.numbers(t.getX(), t.getY()));
        return out;
    }

    /**
     * a serialized route's {@code config} block for {@code config} without the keys a route or
     * a runtime owns ({@code preplanAhead}, {@code planningMode}, {@code planWaitS}) and the
     * angular caps routes run under ({@code maxAngularVelocityRadS},
     * {@code outputAngularAccelerationRadS2}).
     */
    public static JsonObject settingsBlock(TempoConfig cfg) {
        JsonObject config = new JsonObject();
        config.addProperty("robotRadiusM", cfg.robotRadiusM());
        config.addProperty("obstacleMarginM", cfg.obstacleMarginM());
        FollowerGains g = cfg.gains();
        config.add("gains", nums(
            g.translation().kP(), g.translation().kI(), g.translation().kD(),
            g.rotation().kP(), g.rotation().kI(), g.rotation().kD()));
        config.add("replan", replanJson(cfg.replanSettings()));
        config.addProperty("translationTolM", cfg.defaultTranslationToleranceM());
        config.addProperty("rotationTolRad", cfg.defaultRotationToleranceRad());
        if (Double.isFinite(cfg.maxAngularAccelerationRadps2())
                && cfg.maxAngularAccelerationRadps2() > 0.0) {
            config.addProperty("maxAngularAccelerationRadS2", cfg.maxAngularAccelerationRadps2());
        }
        config.addProperty("followerLatencyS", cfg.followerLatencyS());
        if (cfg.followerLatencyEstimated()) {
            config.addProperty("followerLatencyEstimated", true);
        }
        if (cfg.followerLatencyCalibrated()) {
            config.addProperty("followerLatencyCalibrated", true);
        }
        List<Point2d> footprint = Point2d.ofAll(cfg.footprint().vertices());
        if (!footprint.isEmpty()) {
            JsonArray vertices = new JsonArray();
            for (Point2d v : footprint) {
                vertices.add(nums(v.xM(), v.yM()));
            }
            config.add("footprint", vertices);
            config.addProperty("footprintPlainCircle",
                isPlainCircularFootprint(footprint, cfg.robotRadiusM()));
        }
        TempoConfig.Mecanum mecanum = cfg.mecanum();
        if (mecanum != null) {
            config.add("mecanum", mecanumJson(mecanum));
        }
        return config;
    }

    /**
     * a mecanum robot's {@code config.mecanum}: the strafe efficiency, and the turning radius
     * when wheel offsets were given. Without them the core takes the radius from the footprint.
     */
    private static JsonObject mecanumJson(TempoConfig.Mecanum mecanum) {
        JsonObject out = new JsonObject();
        out.addProperty("strafeEfficiency", mecanum.strafeEfficiency());
        out.addProperty("mecanumMargin", mecanum.mecanumMargin());
        if (mecanum.wheelOffsets() != null) {
            out.addProperty("turnRadiusM", mecanum.turnRadiusM());
        }
        return out;
    }

    /** a route's {@code replan} settings, robot-wide or a leg's own. */
    public static JsonObject replanJson(ReplanSettings rs) {
        JsonObject replan = new JsonObject();
        replan.addProperty("enabled", rs.enabled());
        replan.addProperty("trackingErrorThresholdM", rs.trackingErrorThresholdM());
        replan.addProperty("minIntervalS", rs.minIntervalS());
        replan.addProperty("blendDurationS", rs.blendDurationS());
        replan.addProperty("asyncReplan", rs.asyncReplan());
        // the core reads a missing mode as REJOIN_PATH; leaving the default
        // out keeps the recorded routes in tests/fixtures/sequencing byte for byte
        if (rs.mode() != com.tempo.ReplanMode.REJOIN_PATH) {
            replan.addProperty("mode", rs.mode().name());
        }
        return replan;
    }

    /** whether {@code footprint} is the 32-vertex circle of radius {@code radiusM}. */
    public static boolean isPlainCircularFootprint(List<Point2d> footprint, double radiusM) {
        if (footprint.size() != 32 || !Double.isFinite(radiusM) || radiusM <= 0.0) {
            return false;
        }
        for (Point2d p : footprint) {
            double r = Math.hypot(p.xM(), p.yM());
            if (Math.abs(r - radiusM) > 1e-9) {
                return false;
            }
        }
        return true;
    }

    private static JsonArray nums(double... values) {
        JsonArray out = new JsonArray();
        for (double v : values) {
            out.add(v);
        }
        return out;
    }
}
