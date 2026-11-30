package com.tempo;

import com.tempo.internal.AuthoredRoute;
import com.tempo.internal.ConfigHandle;
import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import com.google.gson.Gson;
import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import java.util.List;

/**
 * Writes a lowered route as authored ({@code tempo.authored-route/v1}), the form the core
 * resolves against each config ({@code tempo_route_new_v1}). Command objects never
 * cross: hooks are carried as placeholder labels and fire back as
 * {@code (segment, kind, index)} references the host resolves against its own
 * {@link Composer.SegmentSpec} lists.
 *
 * <p>there is no second sequencer to fall back to, so a route this cannot
 * express is a route that cannot run: every refusal throws, and the only
 * {@code null} means "ask again later" (see {@link #serialize}).
 */
final class RouteSerializer {

    private static final Gson GSON = new Gson();

    private RouteSerializer() {}

    /**
     * Serialize a lowered route, or return {@code null} when {@link Tempo#configure}
     * has not run yet.
     *
     * <p>the caller retries a null result on first use after configuration. Invalid
     * routes throw; execution requires a route the core can represent.
     *
     * @param preplanAhead how many upcoming planning units the core pre-generates for
     *     this route: its {@code Composer.preplanAhead(n)} override, or the config default.
     *     the caller resolves the override before serialization.
     */
    static String serialize(
            CorePose startPose,
            Alliance originAlliance,
            List<Composer.SegmentSpec> segments,
            long avoidZoneMask,
            List<AvoidZone> customAvoidZones,
            int preplanAhead) {
        return serialize(startPose, null, originAlliance, segments, avoidZoneMask,
            customAvoidZones, preplanAhead);
    }

    /**
     * {@link #serialize(CorePose, Alliance, List, long, List, int)} with the bias on the start
     * pose, written as {@code startBias} when not null. The route is written as authored and
     * the core resolves it under the active config ({@code tempo_route_json_v1}).
     */
    static String serialize(
            CorePose startPose,
            Bias startBias,
            Alliance originAlliance,
            List<Composer.SegmentSpec> segments,
            long avoidZoneMask,
            List<AvoidZone> customAvoidZones,
            int preplanAhead) {
        if (!Tempo.isReady()) {
            return null;
        }
        requireCrossingsInPack(segments);
        AuthoredRoute route = AuthoredRoute.read(authored(startPose, startBias, originAlliance,
            segments, null, avoidZoneMask, customAvoidZones, preplanAhead,
            Tempo.config().isDifferential()));
        return route.text(ConfigHandle.of(Tempo.config()), Tempo.pack().nativeHandle());
    }

    /**
     * the {@code tempo.authored-route/v1} text of a lowered route: the serialized form without
     * its config, which the core resolves against each config it is built under. A leg with a
     * {@code levels} entry carries that {@link Speed} as a level, a differential leg with no
     * track width of its own takes the configured one, and a crossing takes the configured cap
     * for its terrain. {@code differentialDrive} is the drivetrain a standard control resolves
     * against.
     */
    static String authored(
            CorePose startPose,
            Bias startBias,
            Alliance originAlliance,
            List<Composer.SegmentSpec> segments,
            List<Speed> levels,
            long avoidZoneMask,
            List<AvoidZone> customAvoidZones,
            int preplanAhead,
            boolean differentialDrive) {
        return authored(startPose, startBias, originAlliance, segments, levels, avoidZoneMask,
            customAvoidZones, preplanAhead, differentialDrive, false);
    }

    /**
     * {@link #authored(CorePose, Bias, Alliance, List, List, long, List, int, boolean)}, marked
     * {@code startFromLive} where {@code startFromLive} is set: a route with no start pose of
     * its own, started from the robot's pose. The core holds back the advice on the first
     * plan's corner, which reads that start, until the route's first tick.
     */
    static String authored(
            CorePose startPose,
            Bias startBias,
            Alliance originAlliance,
            List<Composer.SegmentSpec> segments,
            List<Speed> levels,
            long avoidZoneMask,
            List<AvoidZone> customAvoidZones,
            int preplanAhead,
            boolean differentialDrive,
            boolean startFromLive) {
        JsonObject out = new JsonObject();
        out.addProperty("schema", "tempo.authored-route/v1");
        head(out, startPose, startBias, originAlliance);
        if (startFromLive) {
            out.addProperty("startFromLive", true);
        }
        out.addProperty("preplanAhead", Math.max(0, preplanAhead));
        out.addProperty("language", "java");
        zones(out, avoidZoneMask, customAvoidZones);
        JsonArray segs = new JsonArray();
        List<java.util.function.BooleanSupplier> slots = new java.util.ArrayList<>();
        for (int i = 0; i < segments.size(); i++) {
            Speed level = levels != null && i < levels.size() ? levels.get(i) : null;
            segs.add(segment(segments.get(i), slots, differentialDrive, level));
        }
        out.add("segments", segs);
        return GSON.toJson(out);
    }

    /**
     * the backstop for a crossing whose terrain is not in the loaded game pack. Unreachable
     * through Composer.cross(), which resolves the id against the loaded pack while the route
     * is being authored, and again at freeze for a route authored before Tempo.configure(...)
     * ran. Kept for a SegmentSpec built by other means, which would otherwise reach the core
     * with an id nothing can resolve.
     */
    static void requireCrossingsInPack(List<Composer.SegmentSpec> segments) {
        for (Composer.SegmentSpec spec : segments) {
            for (Composer.Crossing crossing : spec.crossings()) {
                if (Tempo.pack().terrainIndex(crossing.id()) < 0) {
                    throw new TempoException(
                        "crossing terrain '" + crossing.id() + "' is not in the loaded game pack;"
                            + " check the id against the pack's [[terrain]] entries");
                }
            }
        }
    }

    /**
     * the backstop for a leg following a differential base with no track width of its own
     * under {@code cfg}, which configures none either. Unreachable for a leg a Composer froze,
     * which made the check against the configured drivetrain.
     */
    static void requireTrackWidth(Composer.SegmentSpec spec, com.tempo.config.TempoConfig cfg) {
        if (spec.followMode().resolvedBase(cfg.isDifferential()) == Control.Base.DIFFERENTIAL
                && spec.followMode().trackM() <= 0.0 && cfg.trackWidthM() <= 0.0) {
            throw new IllegalStateException(
                "Control.standard() needs a differential drivetrain configured with "
                    + "TempoConfig.withTank(...), or an explicit track width");
        }
    }

    /**
     * a Setlist's drive to a route's start as a serialized route
     * ({@code tempo.sequencing-route/v1}): {@code drive}, the start pose and one leg the
     * core's {@code connector} query wrote, in the route's origin alliance, zones and
     * look-ahead, under {@code cfg}'s route settings and angular caps. Numbers that are not
     * finite are written as Gson spells them, which the core does not read as JSON.
     */
    static String connector(com.tempo.config.TempoConfig cfg, Alliance originAlliance,
            long avoidZoneMask, List<AvoidZone> customAvoidZones, int preplanAhead,
            JsonObject drive) {
        JsonObject route = new JsonObject();
        route.addProperty("schema", "tempo.sequencing-route/v1");
        route.addProperty("route", "runtime");
        route.addProperty("originAlliance", originAlliance.name());
        JsonObject config = new JsonObject();
        for (var entry : ConfigHandle.settingsBlock(cfg).entrySet()) {
            config.add(entry.getKey(), entry.getValue());
        }
        config.addProperty("preplanAhead", Math.max(0, preplanAhead));
        double[] caps = ConfigHandle.of(cfg).angular();
        // the robot's turn-rate cap, or the default its drive radius gives (AngularDefaults)
        config.addProperty("maxAngularVelocityRadS", caps[0]);
        // the angular acceleration the commands obey, where one applies
        if (caps[1] > 0.0) {
            config.addProperty("outputAngularAccelerationRadS2", caps[1]);
        }
        route.add("config", config);
        zones(route, avoidZoneMask, customAvoidZones);
        String head = GSON.toJson(route);
        return head.substring(0, head.length() - 1) + "," + drive.toString().substring(1);
    }

    private static void head(JsonObject out, CorePose startPose, Bias startBias,
            Alliance originAlliance) {
        out.addProperty("route", "runtime");
        out.add("startPose", nums(startPose.xM(), startPose.yM(), startPose.headingRad()));
        if (startBias != null) {
            double[] v = startBias.vector();
            out.add("startBias", nums(v[0], v[1]));
        }
        out.addProperty("originAlliance", originAlliance.name());
    }

    private static void zones(JsonObject out, long avoidZoneMask,
            List<AvoidZone> customAvoidZones) {
        out.addProperty("avoidZoneMask", Long.toUnsignedString(avoidZoneMask));
        if (!customAvoidZones.isEmpty()) {
            // Rectangles (squares folded in) first, then circles, the
            // wrapper's packing order, so custom-obstacle ids line up.
            JsonArray rects = new JsonArray();
            JsonArray circles = new JsonArray();
            for (AvoidZone zone : customAvoidZones) {
                if (zone instanceof AvoidZone.Rectangle r) {
                    rects.add(rect(r.minXM(), r.minYM(), r.maxXM(), r.maxYM()));
                } else if (zone instanceof AvoidZone.Square sq) {
                    double half = sq.sideLengthM() / 2.0;
                    rects.add(rect(
                        sq.centerXM() - half, sq.centerYM() - half,
                        sq.centerXM() + half, sq.centerYM() + half));
                } else {
                    AvoidZone.Circle circle = (AvoidZone.Circle) zone;
                    JsonObject c = new JsonObject();
                    c.addProperty("centerX", circle.centerXM());
                    c.addProperty("centerY", circle.centerYM());
                    c.addProperty("radiusM", circle.radiusM());
                    circles.add(c);
                }
            }
            if (!rects.isEmpty()) {
                out.add("customAvoidRects", rects);
            }
            if (!circles.isEmpty()) {
                out.add("customAvoidCircles", circles);
            }
        }
    }

    /**
     * a lowered leg as authored, taking {@code level}'s limits, the configured track width and
     * terrain caps from the config it is resolved under. {@code differentialDrive} is the
     * drivetrain a standard control resolves against.
     */
    private static JsonObject segment(Composer.SegmentSpec spec,
            List<java.util.function.BooleanSupplier> slots, boolean differentialDrive,
            Speed level) {
        // standard control resolves against the configured drivetrain. A leg with no track
        // width of its own leaves the check to the core, which makes it against the config
        // the route is resolved under.
        Control.Base base = spec.followMode().resolvedBase(differentialDrive);
        double trackM = spec.followMode().trackM();

        JsonObject seg = new JsonObject();
        if (spec.targetSupplier() != null) {
            throw new IllegalStateException(
                "[Tempo] a target a supplier names is read as the route's command starts;"
                    + " this route was serialized before then, which is a Tempo bug");
        }
        seg.add("target", nums(spec.target().xM(), spec.target().yM()));
        if (level != null) {
            JsonObject leveled = new JsonObject();
            leveled.addProperty("level", level.ordinal());
            seg.add("constraints", leveled);
        } else {
            TrajectoryConstraints c = spec.constraints();
            JsonArray constraints = nums(
                c.maxVelocityMps(), c.maxAccelerationMps2(), c.maxCentripetalMps2(),
                c.startVelocityMps(), c.endVelocityMps(), c.maxSteerRateRadps());
            if (c.maxAngularVelocityRadS() != 0.0 || c.maxAngularAccelerationRadS2() != 0.0) {
                constraints.add(c.maxAngularVelocityRadS());
                constraints.add(c.maxAngularAccelerationRadS2());
            }
            seg.add("constraints", constraints);
        }
        com.tempo.internal.HeadingSpec r = spec.rotation();
        JsonObject rot = new JsonObject();
        rot.addProperty("startHeadingRad", r.startHeadingRad);
        rot.addProperty("faceTravel", r.faceTravel);
        if (r.freeHeading) {
            rot.addProperty("freeHeading", true);
        }
        JsonArray kfs = new JsonArray();
        for (com.tempo.internal.HeadingSpec.Keyframe k : r.keyframes) {
            JsonArray kf = new JsonArray();
            kf.add(k.atFraction());
            kf.add(k.angleRad());
            kf.add(k.maxTurnRateRadS()); // null when uncapped
            kfs.add(kf);
        }
        rot.add("keyframes", kfs);
        seg.add("rotation", rot);
        if (!r.rotationLocks.isEmpty()) {
            JsonArray locks = new JsonArray();
            for (com.tempo.internal.HeadingSpec.LockMarker marker : r.rotationLocks) {
                JsonObject entry = new JsonObject();
                entry.addProperty("at", marker.atFraction());
                entry.addProperty("kind", marker.key() ? "key" : "lock");
                locks.add(entry);
            }
            seg.add("rotationLocks", locks);
        }
        if (spec.bias() != null) {
            double[] v = spec.bias().vector();
            seg.add("bias", nums(v[0], v[1]));
        }
        if (spec.timeoutS() != null) {
            seg.addProperty("timeoutS", spec.timeoutS());
        }
        if (spec.failCaseTimeoutS() != null) {
            seg.addProperty("failCaseTimeoutS", spec.failCaseTimeoutS());
        }
        if (spec.failCaseFallback() != null) {
            seg.addProperty("failCaseLabel", "failCase");
        }
        if (spec.translationToleranceM() != null) {
            seg.addProperty("translationToleranceM", spec.translationToleranceM());
        }
        if (spec.rotationToleranceRad() != null) {
            seg.addProperty("rotationToleranceRad", spec.rotationToleranceRad());
        }
        if (spec.arriveWith() != null) {
            JsonObject handoff = new JsonObject();
            if (spec.arriveWithFraction() != null) {
                handoff.addProperty("atFraction", spec.arriveWithFraction());
            }
            seg.add("arriveWith", handoff);
        }
        seg.add("runBefore", placeholders("b", spec.runBefore().size()));
        seg.add("runDuring", placeholders("d", spec.runDuring().size()));
        seg.add("runAfter", placeholders("a", spec.runAfter().size()));
        JsonArray triggers = new JsonArray();
        for (int i = 0; i < spec.timedTriggers().size(); i++) {
            TimedTrigger t = spec.timedTriggers().get(i);
            JsonObject tr = new JsonObject();
            tr.addProperty("label", "t" + i);
            tr.addProperty("value", t.value());
            tr.addProperty("mode", t.mode().name());
            tr.addProperty("declarationId", t.declarationId());
            if (t.endFraction() != null) tr.addProperty("endFraction", t.endFraction());
            if (t.condition() != null && t.condition().isTree()) {
                tr.addProperty("conditionKind", "TREE");
                tr.add("tree", t.condition().tree(slots));
                tr.addProperty("routeWide", t.condition().routeWideTree());
                tr.addProperty("level", t.condition().isWhile());
                if (t.condition().resumes()) {
                    tr.addProperty("resume", true);
                    tr.addProperty("resumeSlot", t.condition().resumeSlot(slots));
                }
            } else if (t.condition() != null) {
                tr.addProperty("conditionKind", t.condition().wireKind());
                if (t.condition().eventName() != null) {
                    tr.addProperty("conditionName", t.condition().eventName());
                }
            }
            triggers.add(tr);
        }
        seg.add("triggers", triggers);
        if (spec.junctionFromPrevious() != null) {
            JsonObject j = new JsonObject();
            if (spec.junctionFromPrevious() instanceof Junction.Smooth sm) {
                j.addProperty("type", "smooth");
                j.addProperty("fraction", sm.velocityFraction());
            } else if (spec.junctionFromPrevious() instanceof Junction.Wait w) {
                j.addProperty("type", "wait");
                j.addProperty("durationS", w.durationS());
            } else {
                j.addProperty("type", "stop");
            }
            seg.add("junction", j);
        }
        if (!spec.keepIn().isEmpty()) {
            JsonArray keepIn = new JsonArray();
            for (KeepIn k : spec.keepIn()) {
                JsonObject region = new JsonObject();
                if (k instanceof KeepIn.Rectangle rect) {
                    region.addProperty("type", "rect");
                    region.addProperty("minX", rect.minXM());
                    region.addProperty("minY", rect.minYM());
                    region.addProperty("maxX", rect.maxXM());
                    region.addProperty("maxY", rect.maxYM());
                } else {
                    KeepIn.Circle circle = (KeepIn.Circle) k;
                    region.addProperty("type", "circle");
                    region.addProperty("centerX", circle.centerXM());
                    region.addProperty("centerY", circle.centerYM());
                    region.addProperty("radiusM", circle.radiusM());
                }
                keepIn.add(region);
            }
            seg.add("keepIn", keepIn);
        }
        if (spec.followerGains() != null) {
            FollowerGains sg = spec.followerGains();
            seg.add("gains", nums(
                sg.translation().kP(), sg.translation().kI(), sg.translation().kD(),
                sg.rotation().kP(), sg.rotation().kI(), sg.rotation().kD()));
        }
        if (spec.replanSettings() != null) {
            seg.add("replan", ConfigHandle.replanJson(spec.replanSettings()));
        }
        if (!spec.extension().isNone()) {
            RobotExtension e = spec.extension();
            seg.add("extension", nums(e.frontM(), e.backM(), e.leftM(), e.rightM()));
        }
        if (!spec.crossings().isEmpty()) {
            JsonArray crossings = new JsonArray();
            for (Composer.Crossing crossing : spec.crossings()) {
                JsonObject cr = new JsonObject();
                cr.addProperty("id", crossing.id());
                cr.addProperty("allowanceM", crossing.allowanceM());
                if (crossing.target() != null) {
                    JsonObject target = new JsonObject();
                    target.addProperty("xM", crossing.target().xM());
                    target.addProperty("yM", crossing.target().yM());
                    if (crossing.headingRad() != null) {
                        target.addProperty("headingRad", crossing.headingRad());
                    }
                    cr.add("target", target);
                }
                crossings.add(cr);
            }
            seg.add("crossings", crossings);
        }
        if (!spec.aims().isEmpty()) {
            seg.add("aims", aims(spec.aims(), slots));
        }
        if (spec.followMode().hasHook()) {
            // Hook pacing may differ from the planned trajectory: the core
            // skips clock completion and never merges hook-paced legs. The
            // hook itself runs host-side on the core's suggested command.
            seg.addProperty("hookPaced", true);
        }
        seg.addProperty("hasUntil", spec.until() != null);
        seg.addProperty("followBase", base.name());
        seg.addProperty("followScalar", spec.followMode().scalar());
        // an authored leg with no width of its own takes the configured one
        if (base == Control.Base.DIFFERENTIAL && trackM > 0.0) {
            seg.addProperty("followTrackM", trackM);
        }
        seg.addProperty("curveStyle", spec.curveStyle().name());
        return seg;
    }

    /** Aims lowered to their serializable half: fixed targets in the authored
     * frame (the core mirrors them when the route flips); supplier-backed
     * kinds carry only their kind; values arrive per tick. Fixed poses fold
     * to points (only the translation matters for aiming). */
    private static JsonArray aims(List<Aim> aims, List<java.util.function.BooleanSupplier> slots) {
        JsonArray out = new JsonArray();
        for (Aim a : aims) {
            JsonObject j = new JsonObject();
            switch (a.kind()) {
                case HEADING -> {
                    j.addProperty("kind", "HEADING");
                    j.addProperty("angleRad", a.headingRad());
                }
                case SUPPLIED_HEADING -> j.addProperty("kind", "SUPPLIED_HEADING");
                case TOWARD_POINT -> {
                    j.addProperty("kind", "TOWARD_POINT");
                    j.addProperty("x", a.point().xM());
                    j.addProperty("y", a.point().yM());
                }
                case TOWARD_POSE -> {
                    j.addProperty("kind", "TOWARD_POINT");
                    j.addProperty("x", a.pose().xM());
                    j.addProperty("y", a.pose().yM());
                }
                case TOWARD_SUPPLIER -> j.addProperty("kind", "TOWARD_SUPPLIER");
            }
            if (a.atFraction() != null) {
                j.addProperty("atFraction", a.atFraction());
            }
            if (a.untilFraction() != null) {
                j.addProperty("untilFraction", a.untilFraction());
            }
            if (a.condition() != null) {
                j.addProperty("conditionKind", a.condition().wireKind());
                if (a.condition().isTree()) j.add("tree", a.condition().tree(slots));
                if (a.condition().eventName() != null) {
                    j.addProperty("conditionName", a.condition().eventName());
                }
            }
            if (a.turnRateRadS() != null) {
                j.addProperty("turnRateRadS", a.turnRateRadS());
            }
            out.add(j);
        }
        return out;
    }

    /**
     * where a route {@link #serialize} wrote closes its {@code config} object: the first
     * {@code avoidZoneMask} member follows it. Nothing written before that point can spell
     * it, since {@code config} holds numbers, booleans, arrays and an object of numbers alone,
     * and the members before it are fixed text and numbers.
     */
    private static final String CONFIG_CLOSE = "},\"avoidZoneMask\":";

    /**
     * {@code routeJson} with the core's replay planning mode: each plan made in the tick that
     * needs it ({@code config.planningMode}). The route's text is kept byte for byte.
     */
    static String replaying(String routeJson) {
        return planning(routeJson, "replay", Double.NaN);
    }

    /**
     * {@code routeJson}, which {@link #serialize} wrote, naming the core planning mode
     * {@code mode} ({@code config.planningMode}), and, where {@code planWaitS} is a number, how
     * long a robot runtime's tick waits on a worker for a plan ({@code config.planWaitS}). The
     * keys are written into the text where {@code config} closes, so the route is never parsed
     * again and its text is kept byte for byte.
     */
    static String planning(String routeJson, String mode, double planWaitS) {
        return planning(routeJson, mode, planWaitS, false);
    }

    /**
     * {@link #planning(String, String, double)} for a route that may be a binding's warm-up
     * ({@code config.warmup}); a null {@code mode} names none.
     */
    static String planning(String routeJson, String mode, double planWaitS, boolean warmup) {
        StringBuilder keys = new StringBuilder(64);
        if (mode != null) {
            keys.append(",\"planningMode\":\"").append(mode).append('"');
        }
        if (!Double.isNaN(planWaitS)) {
            keys.append(",\"planWaitS\":").append(planWaitS);
        }
        if (warmup) {
            keys.append(",\"warmup\":true");
        }
        int close = routeJson.indexOf(CONFIG_CLOSE);
        if (close >= 0) {
            return new StringBuilder(routeJson.length() + keys.length())
                .append(routeJson, 0, close).append(keys)
                .append(routeJson, close, routeJson.length()).toString();
        }
        int open = coreConfigOpen(routeJson);
        if (open < 0) {
            throw new IllegalArgumentException(
                "planning keys go into a route RouteSerializer.serialize wrote, whose config"
                    + " is followed by avoidZoneMask or opens after it");
        }
        if (keys.length() == 0) {
            return routeJson;
        }
        // the config block is never empty, so the keys go first and take its separator
        return new StringBuilder(routeJson.length() + keys.length())
            .append(routeJson, 0, open).append(keys, 1, keys.length()).append(',')
            .append(routeJson, open, routeJson.length()).toString();
    }

    /**
     * where the first member of the config of a route the core wrote
     * ({@code tempo_route_json_v1}) starts, or -1: the core writes a route's members in name
     * order, so its text opens with {@code avoidZoneMask}, a string of digits, and then
     * {@code config}.
     */
    private static int coreConfigOpen(String routeJson) {
        String head = "{\"avoidZoneMask\":\"";
        if (!routeJson.startsWith(head)) return -1;
        int at = head.length();
        while (at < routeJson.length() && Character.isDigit(routeJson.charAt(at))) at++;
        String config = "\",\"config\":{";
        return routeJson.startsWith(config, at) ? at + config.length() : -1;
    }

    private static JsonObject rect(double minX, double minY, double maxX, double maxY) {
        JsonObject r = new JsonObject();
        r.addProperty("minX", minX);
        r.addProperty("minY", minY);
        r.addProperty("maxX", maxX);
        r.addProperty("maxY", maxY);
        return r;
    }

    static boolean isPlainCircularFootprint(List<Point2d> footprint, double radiusM) {
        return ConfigHandle.isPlainCircularFootprint(footprint, radiusM);
    }

    private static JsonArray placeholders(String prefix, int count) {
        JsonArray out = new JsonArray();
        for (int i = 0; i < count; i++) {
            out.add(prefix + i);
        }
        return out;
    }

    private static JsonArray nums(double... values) {
        JsonArray out = new JsonArray();
        for (double v : values) {
            out.add(v);
        }
        return out;
    }
}
