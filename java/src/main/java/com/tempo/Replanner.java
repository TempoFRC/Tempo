package com.tempo;

import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import com.sun.jna.Memory;
import com.sun.jna.Pointer;
import com.sun.jna.Structure;
import com.tempo.config.TempoConfig;
import com.tempo.internal.*;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.List;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.Objects;
import com.tempo.internal.HeadingSpec;

/**
 * runs a planned trajectory to completion. Wraps the native replanner and
 * translates Java types to/from the FFI layer each tick.
 *
 * <p>typical usage:
 * <pre>{@code
 * Replanner replanner = Replanner.build(
 *     pack, config, Alliance.BLUE, rotation, startPose, endPoint, 0.0);
 *
 * // Every 20ms:
 * while (!replanner.isComplete(now)) {
 *     ChassisSpeeds cmd = replanner.tick(robotPose, now);
 *     drivetrain.drive(cmd);
 * }
 *
 * replanner.close();
 * }</pre>
 *
 * <p>Implements {@link AutoCloseable}: teams wiring Tempo directly can use
 * try-with-resources. The {@code TempoAuto} and command integrations manage
 * the lifecycle themselves.
 *
 * <h2>Rotation</h2>
 * each segment carries a {@link HeadingSpec}, a deterministic heading
 * profile (start heading + keyframes, or face-travel) that is baked into the
 * trajectory by the Rust core. There is no per-tick heading override for static
 * headings; the per-tick override plumbing ({@link #computeHeadingOverride})
 * returns {@link Double#NaN} and is reserved for the reactive aim modes.
 */
public final class Replanner implements AutoCloseable {

    // matches the native pose sampler's maximum output count.
    private static final int POSE_SAMPLE_CAP = 65_536;

    private Pointer handle;
    // the per-tick marshaling buffers, one set per replanner: the pose crosses by
    // value from this object each tick, the command comes back into this array,
    // and the reference state is read back into this struct. All are written
    // fresh on every call, so nothing carries over, and all belong to the one
    // thread that drives the replanner.
    private final CPose2d.ByValue tickPose = new CPose2d.ByValue();
    private final double[] tickSpeeds = new double[3];
    private final double[] controlReference = new double[7];
    private final CTargetState targetState = new CTargetState();
    // the pose and the reference state move through views of those two structs' memory
    // (x_m, y_m, heading_rad lead both, one f64 each): a JNI call per double costs more.
    private final ByteBuffer tickPoseBytes = memory(tickPose);
    private final ByteBuffer targetStateBytes = memory(targetState);
    private final ControlSession controlSession = new ControlSession();
    private final HeadingSpec rotation;
    private final Control followMode;
    // Per-tick reactive heading evaluator. Null when the segment has no reactive
    // rotation targets (the common case) -> override is always NaN (baked heading).
    private final AimEvaluator reactiveEval;

    private Replanner(Pointer handle, HeadingSpec rotation, Control followMode) {
        this(handle, rotation, followMode, null);
    }

    private Replanner(Pointer handle, HeadingSpec rotation, Control followMode,
                      AimEvaluator reactiveEval) {
        this.handle = handle;
        this.rotation = rotation;
        this.followMode = followMode;
        this.reactiveEval = (reactiveEval != null && !reactiveEval.isEmpty()) ? reactiveEval : null;
        if (this.reactiveEval != null) {
            this.reactiveEval.progressFrom(this::legDistanceFraction);
            this.reactiveEval.plannedFrom(this::plannedHeadingRad);
        }
        // tickPose(...) puts the pose in the struct's memory itself; JNA's own write of the
        // by-value argument would copy the unused Java fields over it by reflection.
        tickPose.setAutoWrite(false);
    }


    /**
     * construct a replanner. Uses the pack's default avoid mask and no
     * custom avoid zones.
     *
     * @throws TempoException if the native replanner can't be built
     */
    static Replanner build(
        GamePack pack,
        TempoConfig config,
        Alliance alliance,
        HeadingSpec rotation,
        CorePose startPose,
        Point2d endPosition,
        double startTimeS
    ) {
        return build(pack, config, alliance, rotation, startPose, endPosition,
                     startTimeS, pack.defaultAvoidMask(), List.of(), List.of());
    }

    /**
     * Construct a replanner driving to {@code endPosition} and arriving facing
     * {@code endHeading}. Pass {@code null} to hold the start heading.
     *
     * @throws TempoException if the native replanner can't be built
     */
    public static Replanner build(
        GamePack pack,
        TempoConfig config,
        Alliance alliance,
        Rotation2d endHeading,
        Pose2d startPose,
        edu.wpi.first.math.geometry.Translation2d endPosition,
        double startTimeS
    ) {
        return build(pack, config, alliance, endHeading,
            CorePose.of(Objects.requireNonNull(startPose, "startPose")), Point2d.of(endPosition),
            startTimeS);
    }

    /** internal twin of the public end-heading overload, in internal coordinates. */
    static Replanner build(
        GamePack pack,
        TempoConfig config,
        Alliance alliance,
        Rotation2d endHeading,
        CorePose startPose,
        Point2d endPosition,
        double startTimeS
    ) {
        return build(pack, config, alliance,
                     HeadingSpec.ending(
                         endHeading == null ? null : endHeading.getRadians(), startPose.headingRad()),
                     startPose, endPosition, startTimeS);
    }

    /**
     * construct a replanner targeting a specific end point. Does the initial
     * path planning immediately; throws if no path exists between
     * {@code startPose} and {@code endPosition}.
     *
     * @param avoidZoneMask   bitmask of active pack avoid zones (bit i = include
     *                        zone i). Start with {@link GamePack#defaultAvoidMask()}
     *                        and clear bits to disable specific zones.
     * @param customAvoidZones user-defined avoid regions not in the game pack
     * @throws TempoException if the native replanner can't be built
     */
    static Replanner build(
        GamePack pack,
        TempoConfig config,
        Alliance alliance,
        HeadingSpec rotation,
        CorePose startPose,
        Point2d endPosition,
        double startTimeS,
        long avoidZoneMask,
        List<AvoidZone> customAvoidZones,
        List<KeepIn> keepIn
    ) {
        return build(pack, config, alliance, rotation, startPose, endPosition, startTimeS,
                     avoidZoneMask, customAvoidZones, keepIn, List.of(), null);
    }

    /**
     * Overload adding per-segment terrain crossing: {@code crossings}, an ordered,
     * stackable list of terrain crossings (the Composer's {@code .cross(Terrain)}).
     * the planner threads the path through each named terrain in order; terrain not
     * named here is a hard obstacle (routed around). Unknown ids are rejected.
     * {@code terrainCrossSpeed} is a per-terrain speed-cap array (m/s), indexed like
     * the pack's {@code terrain[]} (null / a non-finite / {@code <= 0} entry => no cap).
     * uses the default {@link Control#trajectory()} follower.
     */
    static Replanner build(
        GamePack pack,
        TempoConfig config,
        Alliance alliance,
        HeadingSpec rotation,
        CorePose startPose,
        Point2d endPosition,
        double startTimeS,
        long avoidZoneMask,
        List<AvoidZone> customAvoidZones,
        List<KeepIn> keepIn,
        List<Composer.Crossing> crossings,
        double[] terrainCrossSpeed
    ) {
        return build(pack, config, alliance, rotation, startPose, endPosition, startTimeS,
                     avoidZoneMask, customAvoidZones, keepIn, crossings,
                     terrainCrossSpeed, Control.standard(), CurveStyle.SMOOTH);
    }

    /**
     * full overload adding the per-segment {@link Control follower}. Standard
     * control resolves in the Rust core; a custom controller uses its planned reference and is driven
     * by the host-side controller session.
     */
    static Replanner build(
        GamePack pack,
        TempoConfig config,
        Alliance alliance,
        HeadingSpec rotation,
        CorePose startPose,
        Point2d endPosition,
        double startTimeS,
        long avoidZoneMask,
        List<AvoidZone> customAvoidZones,
        List<KeepIn> keepIn,
        List<Composer.Crossing> crossings,
        double[] terrainCrossSpeed,
        Control followMode,
        CurveStyle curveStyle
    ) {
        return build(pack, config, alliance, rotation, startPose, endPosition, startTimeS,
                     avoidZoneMask, customAvoidZones, keepIn, crossings,
                     terrainCrossSpeed, followMode, curveStyle, List.of());
    }

    /**
     * full overload with via-points. The route flows through every point in
     * {@code viaPoints} (interior waypoints) in order before reaching
     * {@code endPosition}. The robot does not come to rest at any via; a
     * single spline + profile is planned across the whole chain. Pass an empty
     * list (or call the overload without this parameter) for the standard
     * point-to-point behaviour.
     */
    static Replanner build(
        GamePack pack,
        TempoConfig config,
        Alliance alliance,
        HeadingSpec rotation,
        CorePose startPose,
        Point2d endPosition,
        double startTimeS,
        long avoidZoneMask,
        List<AvoidZone> customAvoidZones,
        List<KeepIn> keepIn,
        List<Composer.Crossing> crossings,
        double[] terrainCrossSpeed,
        Control followMode,
        CurveStyle curveStyle,
        List<Point2d> viaPoints
    ) {
        return build(pack, config, alliance, rotation, startPose, endPosition, startTimeS,
                     avoidZoneMask, customAvoidZones, keepIn, crossings,
                     terrainCrossSpeed, followMode, curveStyle, viaPoints,
                     List.of(), null);
    }

    /**
     * full overload adding the per-segment reactive {@link Aim}s.
     * Fixed mecanum aims are part of the native heading profile. Reactive aims
     * are evaluated each tick and fed through the native follower's
     * {@code heading_override_rad} channel. The override is NaN while the
     * planned heading steers.
     * the reactive list (and the segment endpoints used for progress) must already
     * be in the runtime (mirrored) frame.
     *
     * @param reactiveFlipCenter field center used to mirror reactive pack queries
     *     (zone/element triggers) back to the authored frame; pass {@code null}
     *     when the auto is not mirrored (same alliance as authored).
     */
    static Replanner build(
        GamePack pack,
        TempoConfig config,
        Alliance alliance,
        HeadingSpec rotation,
        CorePose startPose,
        Point2d endPosition,
        double startTimeS,
        long avoidZoneMask,
        List<AvoidZone> customAvoidZones,
        List<KeepIn> keepIn,
        List<Composer.Crossing> crossings,
        double[] terrainCrossSpeed,
        Control followMode,
        CurveStyle curveStyle,
        List<Point2d> viaPoints,
        List<Aim> aims,
        Point2d reactiveFlipCenter
    ) {
        return build(pack, config, alliance, rotation, startPose, endPosition, startTimeS,
                     avoidZoneMask, customAvoidZones, keepIn, crossings,
                     terrainCrossSpeed, followMode, curveStyle, viaPoints,
                     aims, reactiveFlipCenter, RobotExtension.none());
    }

    /**
     * full overload adding the directional robot extension used for this plan.
     */
    static Replanner build(
        GamePack pack,
        TempoConfig config,
        Alliance alliance,
        HeadingSpec rotation,
        CorePose startPose,
        Point2d endPosition,
        double startTimeS,
        long avoidZoneMask,
        List<AvoidZone> customAvoidZones,
        List<KeepIn> keepIn,
        List<Composer.Crossing> crossings,
        double[] terrainCrossSpeed,
        Control followMode,
        CurveStyle curveStyle,
        List<Point2d> viaPoints,
        List<Aim> aims,
        Point2d reactiveFlipCenter,
        RobotExtension extension
    ) {
        return build(pack, config, alliance, rotation, startPose, endPosition, startTimeS,
                     avoidZoneMask, customAvoidZones, keepIn, crossings,
                     terrainCrossSpeed, followMode, curveStyle, viaPoints,
                     aims, reactiveFlipCenter, extension, null);
    }

    /**
     * full overload adding per-via speed caps (m/s), parallel to {@code viaPoints}.
     * a merged flow-through group has one spline and velocity profile. Each interior
     * {@code Arrival.through(f)} cap is {@code f x min(maxV of the two legs)} and limits
     * speed at that waypoint. {@code null} or a non-finite entry means no cap;
     * {@code f = 1.0} produces an uncapped entry.
     */
    static Replanner build(
        GamePack pack,
        TempoConfig config,
        Alliance alliance,
        HeadingSpec rotation,
        CorePose startPose,
        Point2d endPosition,
        double startTimeS,
        long avoidZoneMask,
        List<AvoidZone> customAvoidZones,
        List<KeepIn> keepIn,
        List<Composer.Crossing> crossings,
        double[] terrainCrossSpeed,
        Control followMode,
        CurveStyle curveStyle,
        List<Point2d> viaPoints,
        List<Aim> aims,
        Point2d reactiveFlipCenter,
        RobotExtension extension,
        double[] viaSpeedCaps
    ) {
        CReplannerConfig cfg = new CReplannerConfig();

        cfg.pack = pack.handle();
        cfg.alliance = alliance.code();
        cfg.robot_radius_m = config.robotRadiusM();
        RobotExtension planExtension = extension == null ? RobotExtension.none() : extension;
        cfg.extension.front_m = planExtension.frontM();
        cfg.extension.back_m = planExtension.backM();
        cfg.extension.left_m = planExtension.leftM();
        cfg.extension.right_m = planExtension.rightM();

        Memory footprintMem = null;
        List<Point2d> footprint = Point2d.ofAll(config.footprint().vertices());
        if (aims != null && !aims.isEmpty() && !footprint.isEmpty()
            && footprint.stream().allMatch(p -> Double.isFinite(p.xM()) && Double.isFinite(p.yM()))) {
            // Host-evaluated aims can choose any yaw. Bound the core's extension
            // slabs by the outline's cross-axis extent, then sweep their disk.
            double minX = Double.POSITIVE_INFINITY, maxX = Double.NEGATIVE_INFINITY;
            double minY = Double.POSITIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY;
            for (Point2d point : footprint) {
                minX = Math.min(minX, point.xM()); maxX = Math.max(maxX, point.xM());
                minY = Math.min(minY, point.yM()); maxY = Math.max(maxY, point.yM());
                cfg.robot_radius_m = Math.max(cfg.robot_radius_m, CoreMath.hypot(point.xM(), point.yM()));
            }
            double reachX = Math.max(Math.abs(minX), Math.abs(maxX));
            double reachY = Math.max(Math.abs(minY), Math.abs(maxY));
            if (planExtension.frontM() > 0) cfg.robot_radius_m = Math.max(cfg.robot_radius_m,
                CoreMath.hypot(maxX + planExtension.frontM(), reachY));
            if (planExtension.backM() > 0) cfg.robot_radius_m = Math.max(cfg.robot_radius_m,
                CoreMath.hypot(minX - planExtension.backM(), reachY));
            if (planExtension.leftM() > 0) cfg.robot_radius_m = Math.max(cfg.robot_radius_m,
                CoreMath.hypot(maxY + planExtension.leftM(), reachX));
            if (planExtension.rightM() > 0) cfg.robot_radius_m = Math.max(cfg.robot_radius_m,
                CoreMath.hypot(minY - planExtension.rightM(), reachX));
        } else if (!footprint.isEmpty()
            && (!planExtension.isNone()
                || !RouteSerializer.isPlainCircularFootprint(footprint, config.robotRadiusM()))) {
            footprintMem = new Memory(16L * footprint.size());
            for (int i = 0; i < footprint.size(); i++) {
                Point2d p = footprint.get(i);
                long base = 16L * i;
                footprintMem.setDouble(base, p.xM());
                footprintMem.setDouble(base + 8, p.yM());
            }
            cfg.footprint_vertices_ptr = footprintMem;
            cfg.footprint_vertex_count = footprint.size();
        }

        // the limits a route's plan takes, within the drivetrain's ceilings
        TrajectoryConstraints limits = com.tempo.internal.ConfigHandle.withinDrivetrain(config);
        double[] robotAngular = com.tempo.internal.ConfigHandle.robotAngularWithinDrivetrain(config);
        cfg.constraints.max_velocity_mps = limits.maxVelocityMps();
        cfg.constraints.max_acceleration_mps2 = limits.maxAccelerationMps2();
        cfg.constraints.max_centripetal_mps2 = limits.maxCentripetalMps2();
        cfg.constraints.start_velocity_mps = limits.startVelocityMps();
        cfg.constraints.end_velocity_mps = limits.endVelocityMps();
        cfg.constraints.max_steer_rate_radps = limits.maxSteerRateRadps();

        cfg.gains.kp_xy = config.gains().kpXy();
        cfg.gains.ki_xy = config.gains().kiXy();
        cfg.gains.kd_xy = config.gains().kdXy();
        cfg.gains.kp_theta = config.gains().kpTheta();
        cfg.gains.ki_theta = config.gains().kiTheta();
        cfg.gains.kd_theta = config.gains().kdTheta();

        // Rotation: bake the HeadingSpec's heading profile into the config.
        // start_heading_rad + face_travel are scalars; the keyframes are
        // marshalled into a contiguous CRotationKeyframe array below (kept alive
        // for the native call's lifetime, like extra_rects).
        cfg.start_heading_rad = rotation.startHeadingRad;
        cfg.face_travel = (byte) (rotation.faceTravel ? 1 : 0);

        Memory rotationKfsMem = null;
        if (!rotation.keyframes.isEmpty()) {
            rotationKfsMem = new Memory(CRotationKeyframe.SIZE * rotation.keyframes.size());
            for (int i = 0; i < rotation.keyframes.size(); i++) {
                HeadingSpec.Keyframe kf = rotation.keyframes.get(i);
                long base = CRotationKeyframe.SIZE * i;
                rotationKfsMem.setDouble(base,      kf.atFraction());
                rotationKfsMem.setDouble(base + 8,  kf.angleRad());
                // null cap -> NaN sentinel on the wire.
                rotationKfsMem.setDouble(base + 16,
                    kf.maxTurnRateRadS() == null ? Double.NaN : kf.maxTurnRateRadS());
            }
            cfg.rotation_keyframes_ptr = rotationKfsMem;
            cfg.rotation_keyframe_count = rotation.keyframes.size();
        }

        cfg.end_position.x_m = endPosition.xM();
        cfg.end_position.y_m = endPosition.yM();

        cfg.settings.enabled = (byte) (config.replanSettings().enabled() ? 1 : 0);
        cfg.settings.tracking_error_threshold_m = config.replanSettings().trackingErrorThresholdM();
        cfg.settings.min_interval_s = config.replanSettings().minIntervalS();
        cfg.settings.blend_duration_s = config.replanSettings().blendDurationS();
        cfg.settings.async_replan = (byte) (config.replanSettings().asyncReplan() ? 1 : 0);
        cfg.settings.mode = config.replanSettings().mode().code();

        cfg.start_pose.x_m = startPose.xM();
        cfg.start_pose.y_m = startPose.yM();
        cfg.start_pose.heading_rad = startPose.headingRad();

        cfg.start_time_s = startTimeS;
        cfg.avoid_zone_mask = avoidZoneMask;
        cfg.follower_kind = followMode.kindCode();
        cfg.lookahead_m = followMode.scalar();
        // Differential track width: an explicit one wins; otherwise (Control.standard() with
        // no arg) read it from the configured differential drivetrain.
        double track = followMode.trackM();
        if (followMode.kindCode() == (byte) 2 && track <= 0.0) { // 2 = Base.DIFFERENTIAL
            track = config.trackWidthM();
            if (track <= 0.0) {
                throw new IllegalStateException(
                    "Control.standard() needs a differential drivetrain configured with "
                        + "TempoConfig.withTank(...), or an explicit track width");
            }
        }
        cfg.track_m = track;
        cfg.curve_mode = (curveStyle == null ? CurveStyle.SMOOTH : curveStyle).code();
        // Authored angular limits can lower the robot-wide caps. Zero inherits.
        double pathOmega = limits.maxAngularVelocityRadS();
        double pathAlpha = limits.maxAngularAccelerationRadS2();
        // the planned profile and the reactive aims' changes of steering share this limit.
        double angularLimit = pathOmega > 0.0
            ? Math.min(pathOmega, robotAngular[0] > 0.0
                ? robotAngular[0] : Double.POSITIVE_INFINITY)
            : robotAngular[0];
        cfg.max_angular_velocity_rad_s = angularLimit;
        double angularAcceleration = pathAlpha > 0.0
            ? Math.min(pathAlpha, robotAngular[1] > 0.0
                ? robotAngular[1] : Double.POSITIVE_INFINITY)
            : robotAngular[1];
        // Robot-wide follower latency lead (s); 0 = none. Leads the time-controlled
        // follower's feedforward so the robot sits on the commanded position.
        cfg.follower_latency_s = config.followerLatencyS();

        // the zone arrays below are filled with manual JNA offset writes, not a
        // typed Structure twin; the offsets are pinned by the C++ static_asserts
        // on sizeof(CExtraRect)/sizeof(CExtraCircle). Adding a field to either
        // struct on the Rust side means updating this writer (and its keep-in
        // twin below) in lockstep, or it silently writes the wrong bytes.
        //
        // separate custom zones into rectangles (including squares) and circles.
        // CExtraRect is 32 bytes (4 x f64). CExtraCircle is 24 bytes (3 x f64).
        List<AvoidZone.Rectangle> rectZones = new java.util.ArrayList<>();
        List<AvoidZone.Circle> circleZones = new java.util.ArrayList<>();
        for (AvoidZone zone : customAvoidZones) {
            if (zone instanceof AvoidZone.Rectangle r) {
                rectZones.add(r);
            } else if (zone instanceof AvoidZone.Square s) {
                double half = s.sideLengthM() / 2.0;
                rectZones.add(new AvoidZone.Rectangle(
                    s.centerXM() - half, s.centerYM() - half,
                    s.centerXM() + half, s.centerYM() + half));
            } else if (zone instanceof AvoidZone.Circle c) {
                circleZones.add(c);
            }
        }

        Memory extraRectsMem = null;
        if (!rectZones.isEmpty()) {
            extraRectsMem = new Memory(32L * rectZones.size());
            for (int i = 0; i < rectZones.size(); i++) {
                AvoidZone.Rectangle r = rectZones.get(i);
                long base = 32L * i;
                extraRectsMem.setDouble(base,      r.minXM());
                extraRectsMem.setDouble(base + 8,  r.minYM());
                extraRectsMem.setDouble(base + 16, r.maxXM());
                extraRectsMem.setDouble(base + 24, r.maxYM());
            }
            cfg.extra_rects_ptr = extraRectsMem;
            cfg.extra_rect_count = rectZones.size();
        }

        Memory extraCirclesMem = null;
        if (!circleZones.isEmpty()) {
            extraCirclesMem = new Memory(24L * circleZones.size());
            for (int i = 0; i < circleZones.size(); i++) {
                AvoidZone.Circle c = circleZones.get(i);
                long base = 24L * i;
                extraCirclesMem.setDouble(base,      c.centerXM());
                extraCirclesMem.setDouble(base + 8,  c.centerYM());
                extraCirclesMem.setDouble(base + 16, c.radiusM());
            }
            cfg.extra_circles_ptr = extraCirclesMem;
            cfg.extra_circle_count = circleZones.size();
        }

        // Keep-in regions (stayWithin): the route must stay inside all of them.
        // same on-wire layout as avoid rects/circles (CExtraRect / CExtraCircle).
        Memory keepInRectsMem = null;
        Memory keepInCirclesMem = null;
        if (keepIn != null && !keepIn.isEmpty()) {
            List<KeepIn.Rectangle> kRects = new java.util.ArrayList<>();
            List<KeepIn.Circle> kCircles = new java.util.ArrayList<>();
            for (KeepIn region : keepIn) {
                if (region instanceof KeepIn.Rectangle r) {
                    kRects.add(r);
                } else if (region instanceof KeepIn.Circle c) {
                    kCircles.add(c);
                }
            }
            if (!kRects.isEmpty()) {
                keepInRectsMem = new Memory(32L * kRects.size());
                for (int i = 0; i < kRects.size(); i++) {
                    KeepIn.Rectangle r = kRects.get(i);
                    long base = 32L * i;
                    keepInRectsMem.setDouble(base,      r.minXM());
                    keepInRectsMem.setDouble(base + 8,  r.minYM());
                    keepInRectsMem.setDouble(base + 16, r.maxXM());
                    keepInRectsMem.setDouble(base + 24, r.maxYM());
                }
                cfg.keep_in_rects_ptr = keepInRectsMem;
                cfg.keep_in_rect_count = kRects.size();
            }
            if (!kCircles.isEmpty()) {
                keepInCirclesMem = new Memory(24L * kCircles.size());
                for (int i = 0; i < kCircles.size(); i++) {
                    KeepIn.Circle c = kCircles.get(i);
                    long base = 24L * i;
                    keepInCirclesMem.setDouble(base,      c.centerXM());
                    keepInCirclesMem.setDouble(base + 8,  c.centerYM());
                    keepInCirclesMem.setDouble(base + 16, c.radiusM());
                }
                cfg.keep_in_circles_ptr = keepInCirclesMem;
                cfg.keep_in_circle_count = kCircles.size();
            }
        }

        // ordered, per-segment terrain crossings from Composer.cross(Terrain):
        // resolve each id to a pack terrain index and pack into a native CCrossing[]
        // (16 bytes each: u32 terrain_index + 4 bytes padding + f64 allowance_m).
        // the Rust side copies the data during the build call, so the Memory stays alive until
        // tempo_replanner_new returns (held below).
        Memory crossOrderMem = null;
        Memory crossTargetsMem = null;
        int crossTargetCount = 0;
        if (crossings != null && !crossings.isEmpty()) {
            crossOrderMem = new Memory(16L * crossings.size());
            int n = 0;
            for (Composer.Crossing c : crossings) {
                byte[] idBytes = c.id().getBytes(StandardCharsets.UTF_8);
                int idx = TempoNative.INSTANCE.tempo_pack_terrain_index_by_id(
                    pack.handle(), idBytes, idBytes.length);
                if (idx < 0) {
                    // Backstop: Composer.cross() resolves the id at authoring time.
                    throw new TempoException(
                        "crossing terrain '" + c.id() + "' is not in the loaded game pack;"
                            + " check the id against the pack's [[terrain]] entries");
                }
                if (idx >= 64) {
                    throw new TempoException(
                        "crossing terrain '" + c.id() + "' is beyond the 64-terrain crossable"
                            + " mask cap");
                }
                long base = 16L * n;
                crossOrderMem.setInt(base, idx);
                crossOrderMem.setDouble(base + 8, c.allowanceM());
                if (c.target() != null) {
                    if (crossTargetsMem == null) {
                        crossTargetsMem = new Memory(32L * crossings.size());
                    }
                    long targetBase = 32L * crossTargetCount;
                    crossTargetsMem.setInt(targetBase, n);
                    crossTargetsMem.setDouble(targetBase + 8, c.target().xM());
                    crossTargetsMem.setDouble(targetBase + 16, c.target().yM());
                    crossTargetsMem.setDouble(targetBase + 24,
                        c.headingRad() == null ? Double.NaN : c.headingRad());
                    crossTargetCount++;
                }
                n++;
            }
            if (n > 0) {
                cfg.cross_order_ptr = crossOrderMem;
                cfg.cross_order_count = n;
            }
        }

        // Per-terrain cross-speed caps (m/s), indexed like the pack's terrain[].
        // a non-finite / <= 0 entry means "no cap"; a null/empty array means no caps
        // at all. The Rust side copies the data during the build call, so the Memory
        // only needs to stay alive until tempo_replanner_new returns (held below).
        Memory terrainSpeedMem = null;
        if (terrainCrossSpeed != null && terrainCrossSpeed.length > 0) {
            terrainSpeedMem = new Memory(8L * terrainCrossSpeed.length);
            for (int i = 0; i < terrainCrossSpeed.length; i++) {
                terrainSpeedMem.setDouble(8L * i, terrainCrossSpeed[i]);
            }
            cfg.terrain_cross_speed_ptr = terrainSpeedMem;
            cfg.terrain_cross_speed_count = terrainCrossSpeed.length;
        }

        cfg.write();

        Pointer handle;
        Memory viasMem = null;
        Memory capsMem = null;
        int viaCount = viaPoints == null ? 0 : viaPoints.size();
        if (viaPoints != null && !viaPoints.isEmpty()) {
            // build a packed array of CPoint2d (16 bytes each: x_m f64, y_m f64).
            // the Rust side copies the data immediately; the Memory is only needed
            // for the duration of this call.
            viasMem = new Memory(16L * viaPoints.size());
            for (int i = 0; i < viaPoints.size(); i++) {
                Point2d vp = viaPoints.get(i);
                viasMem.setDouble(16L * i,     vp.xM());
                viasMem.setDouble(16L * i + 8, vp.yM());
            }
            if (viaSpeedCaps != null) {
                for (int i = 0; i < viaPoints.size() && i < viaSpeedCaps.length; i++) {
                    if (!Double.isFinite(viaSpeedCaps[i])) {
                        continue;
                    }
                    if (capsMem == null) {
                        capsMem = new Memory(8L * viaPoints.size());
                        // everything not explicitly capped stays uncapped.
                        for (int j = 0; j < viaPoints.size(); j++) {
                            capsMem.setDouble(8L * j, Double.POSITIVE_INFINITY);
                        }
                    }
                    capsMem.setDouble(8L * i, viaSpeedCaps[i]);
                }
            }
        }
        TempoConfig.Mecanum mecanum = config.mecanum();
        List<Aim> plannedAims = mecanum == null || aims == null ? List.of()
            : aims.stream().filter(AimEvaluator::isPlanned).toList();
        Memory aimMemory = plannedAims.isEmpty() ? null : new Memory(48L * plannedAims.size());
        for (int i = 0; i < plannedAims.size(); i++) {
            Aim aim = plannedAims.get(i);
            Point2d point = aim.kind() == Aim.Kind.TOWARD_POINT ? aim.point()
                : aim.kind() == Aim.Kind.TOWARD_POSE ? new Point2d(aim.pose().xM(), aim.pose().yM()) : null;
            double[] values = {point == null ? Double.NaN : point.xM(), point == null ? Double.NaN : point.yM(),
                aim.kind() == Aim.Kind.HEADING ? aim.headingRad() : 0.0,
                aim.atFraction() == null ? 0.0 : aim.atFraction(),
                aim.untilFraction() == null ? Double.NaN : aim.untilFraction(),
                aim.turnRateRadS() == null ? Double.NaN : aim.turnRateRadS()};
            aimMemory.write(48L * i, values, 0, 6);
        }
        if (mecanum != null) {
            // Reactive aims require a swept footprint while the robot turns.
            Double turnRadius = mecanum.turnRadiusM();
            byte freeHeading = (byte) (aims != null && !aims.isEmpty() ? 1 : 0);
            handle = TempoNative.INSTANCE.tempo_replanner_new_mecanum_v2(
                cfg.getPointer(), viasMem, capsMem, viaCount, crossTargetsMem, crossTargetCount,
                angularAcceleration, config.obstacleMarginM(), mecanum.strafeEfficiency(),
                turnRadius == null ? Double.NaN : turnRadius, freeHeading, mecanum.mecanumMargin(), aimMemory, plannedAims.size());
        } else {
            handle = TempoNative.INSTANCE.tempo_replanner_new_with_margin_v1(
                cfg.getPointer(), viasMem, capsMem, viaCount, crossTargetsMem, crossTargetCount,
                angularAcceleration, config.obstacleMarginM());
        }
        // the core copies the config while the call runs, and the call receives only
        // cfg's address. A JNA Structure does not retain the referents of its Pointer
        // fields, so once cfg.write() has stored their addresses the buffers behind the
        // footprint, keyframe, zone, keep-in, crossing and terrain-cap pointers are
        // reachable from these locals alone, and nothing after the call reads them. A
        // compiled frame is free to drop a reference that is never read again, and
        // JNA frees a Memory as soon as it is unreachable, so the fences hold every
        // buffer (and cfg itself) alive until the core has finished reading them.
        java.lang.ref.Reference.reachabilityFence(aimMemory);
        java.lang.ref.Reference.reachabilityFence(cfg);
        java.lang.ref.Reference.reachabilityFence(footprintMem);
        java.lang.ref.Reference.reachabilityFence(rotationKfsMem);
        java.lang.ref.Reference.reachabilityFence(extraRectsMem);
        java.lang.ref.Reference.reachabilityFence(extraCirclesMem);
        java.lang.ref.Reference.reachabilityFence(keepInRectsMem);
        java.lang.ref.Reference.reachabilityFence(keepInCirclesMem);
        java.lang.ref.Reference.reachabilityFence(crossOrderMem);
        java.lang.ref.Reference.reachabilityFence(crossTargetsMem);
        java.lang.ref.Reference.reachabilityFence(viasMem);
        java.lang.ref.Reference.reachabilityFence(capsMem);
        java.lang.ref.Reference.reachabilityFence(terrainSpeedMem);
        if (handle == null) {
            String err = TempoNative.INSTANCE.tempo_last_error();
            throw new TempoException("failed to build replanner: " + err);
        }

        AimEvaluator eval = null;
        if (aims != null && !aims.isEmpty()) {
            Point2d segStart = new Point2d(startPose.xM(), startPose.yM());
            eval = new AimEvaluator(
                List.copyOf(aims), pack, segStart, endPosition,
                reactiveFlipCenter, config.defaultTranslationToleranceM(), angularLimit);
        }
        Replanner replanner = new Replanner(handle, rotation, followMode, eval);
        if (mecanum != null && replanner.reactiveEval != null) {
            // the wheels bound a mecanum robot's turn, so its aims steer under that bound.
            replanner.reactiveEval.planFixedAims(!rotation.faceTravel);
            replanner.reactiveEval.rejoinFrom(
                nowS -> TempoNativeFast.tempo_replanner_target_angular_velocity_v1(handle, nowS),
                config.defaultRotationToleranceRad());
            replanner.reactiveEval.turnLimitFrom(replanner::aimTurnLimit);
        }
        return replanner;
    }

    /**
     * how many via-points the active plan has crossed so far (planned-time
     * based, monotonic across replans). Returns 0 for a non-via replanner.
     * safe to call every tick inside a merged group.
     */
    public int viaPointsPassed(double nowS) {
        checkNotClosed();
        return TempoNativeFast.tempo_replanner_vias_passed(handle, nowS);
    }

    /**
     * compute the chassis command for this tick. Call every 20ms with the
     * robot's current pose and the current wall-clock time (seconds,
     * typically from {@code Timer.getTimestamp()}, the clock a log replay controls).
     *
     * <p>heading is baked into the trajectory from the segment's
     * {@link HeadingSpec}, so no per-tick override is sent (NaN sentinel) and
     * the native side resolves heading internally. The override plumbing is kept
     * for the reactive aim modes.
     */
    public ChassisSpeeds tick(Pose2d currentPose, double nowS) {
        return tick(CorePose.of(Objects.requireNonNull(currentPose, "currentPose")), nowS).toWpi();
    }

    /** {@link #tick(Pose2d, double)} on the internal pose, returning the internal speeds. */
    CoreSpeeds tick(CorePose currentPose, double nowS) {
        checkNotClosed();
        double overrideRad = computeHeadingOverride(currentPose, nowS);

        int rc = TempoNativeFast.tempo_replanner_tick_into(
            handle, tickPose(currentPose), nowS, overrideRad, tickSpeeds);
        if (rc != 0) {
            throw nativeTickFailed("tick");
        }
        return new CoreSpeeds(tickSpeeds[0], tickSpeeds[1], tickSpeeds[2]);
    }

    /**
     * the failure of a per-tick native call, carrying the core's reason. The core
     * names the cause in its per-thread error slot, read here before any other
     * native call on this thread can overwrite it.
     */
    private static TempoException nativeTickFailed(String call) {
        String err = TempoNative.INSTANCE.tempo_last_error();
        return new TempoException("replanner " + call + " failed: "
            + (err == null || err.isEmpty() ? "no reason given" : err));
    }

    /** True if this segment has a Java-side follower hook (custom or filter). */
    boolean hasHook() {
        return followMode.hasHook();
    }

    /** the follow mode this replanner was built with. */
    public Control followMode() {
        return followMode;
    }

    /**
     * Drive one tick through a {@link Control} hook (a custom follower or an
     * output filter): compute the built-in command and the planned reference,
     * hand both to the hook, and return the command to send to the drivetrain.
     *
     * @throws IllegalStateException if this replanner has no hook
     */
    CoreSpeeds tickHooked(CorePose currentPose, double nowS, double segmentElapsedS) {
        checkNotClosed();
        if (!followMode.hasHook()) {
            throw new IllegalStateException("tickHooked called on a Replanner without a hook");
        }

        double overrideRad = computeHeadingOverride(currentPose, nowS);

        // the command Tempo's built-in follower would issue.
        int rc = TempoNativeFast.tempo_replanner_compute_into(
            handle, tickPose(currentPose), nowS, overrideRad, tickSpeeds);
        if (rc != 0) {
            throw nativeTickFailed("compute");
        }
        CoreSpeeds tempoCommand = new CoreSpeeds(tickSpeeds[0], tickSpeeds[1], tickSpeeds[2]);

        int status = TempoNativeFast.tempo_replanner_control_reference(handle, nowS, controlReference);
        try {
            return controlSession.compute(followMode, 0, currentPose, nowS, segmentElapsedS,
                tempoCommand, controlReference, status);
        } catch (RuntimeException error) {
            try { close(); }
            catch (RuntimeException cleanup) { error.addSuppressed(cleanup); }
            throw error;
        }
    }

    /**
     * resolve the heading override for the current tick.
     *
     * <p>{@link Double#NaN} when the segment has no active reactive rotation
     * target: the deterministic heading baked into the trajectory from the
     * segment's {@link HeadingSpec} applies. When a reactive target
     * ({@code .once(trigger)}, a dynamic {@code Supplier<Rotation2d>}, or a
     * {@code facing(...)} aim) is armed, returns its per-tick resolved heading,
     * which the native follower applies as a hard override.
     */
    double computeHeadingOverride(CorePose currentPose, double nowS) {
        if (reactiveEval == null) {
            return Double.NaN;
        }
        return reactiveEval.overrideRad(currentPose, nowS);
    }

    /**
     * The fraction of this drive's path distance the robot at {@code pose} has covered,
     * 0 leaving the previous waypoint and 1 arriving, measured along the active plan
     * from the robot's foot point. After a replan it reads against the new plan and
     * keeps the distance already covered. NaN when the core cannot read it.
     */
    double legDistanceFraction(CorePose pose, double nowS) {
        checkNotClosed();
        return TempoNativeFast.tempo_replanner_leg_distance_fraction_v1(
            handle, pose.xM(), pose.yM(), nowS);
    }

    /**
     * the planned heading at {@code nowS}: the plan's own reference heading, without the
     * reactive override. NaN when the core cannot read it.
     */
    private double plannedHeadingRad(double nowS) {
        checkNotClosed();
        if (TempoNativeFast.tempo_replanner_target_state(handle, nowS, targetState.getPointer()) != 0) {
            return targetStateBytes.getDouble(16);
        }
        return Double.NaN;
    }

    /**
     * The angular request limits before joint wheel desaturation, written to
     * {@code out} as [rate rad/s, acceleration rad/s^2]; false
     * when the core gives none.
     */
    boolean aimTurnLimit(double nowS, double[] out) {
        checkNotClosed();
        return TempoNativeFast.tempo_replanner_aim_turn_limit_v1(handle, nowS, out) != 0;
    }

    /** load the by-value pose into the struct's memory, which is what crosses. */
    private CPose2d.ByValue tickPose(CorePose pose) {
        tickPoseBytes.putDouble(0, pose.xM());
        tickPoseBytes.putDouble(8, pose.yM());
        tickPoseBytes.putDouble(16, pose.headingRad());
        return tickPose;
    }

    private static ByteBuffer memory(Structure struct) {
        return struct.getPointer().getByteBuffer(0, struct.size()).order(ByteOrder.nativeOrder());
    }

    /** Package-private (tests): true if this replanner carries reactive rotation targets. */
    boolean hasReactiveRotation() {
        return reactiveEval != null;
    }

    /**
     * Rebase this replanner's wall-clock time origin to {@code nowS}.
     *
     * <p>Call at activation for a cached replanner so its follower starts at
     * {@code t_into = 0}. Otherwise, time spent cached advances the follower
     * along the path before the first tick. Preserves the route, follower
     * strategy, and via progress.
     */
    public void rebase(double nowS) {
        checkNotClosed();
        TempoNative.INSTANCE.tempo_replanner_rebase_time(handle, nowS);
    }

    /** True once the trajectory has fully elapsed. */
    public boolean isComplete(double nowS) {
        checkNotClosed();
        return TempoNativeFast.tempo_replanner_is_complete(handle, nowS) != 0;
    }

    /**
     * True once the robot has been commanded to move but stopped making forward
     * progress: i.e. it's wedged against something. Latches until a new segment
     * (new Replanner) is built or this one's clock is rebased as a pre-planned
     * segment starts. Treat this as a segment failure (run the
     * fail-case) rather than waiting out the
     * time-based {@link #isComplete(double)} clock, which never fires while the
     * replanner re-routes in place.
     */
    public boolean isStalled() {
        checkNotClosed();
        return TempoNativeFast.tempo_replanner_is_stalled(handle) != 0;
    }

    /**
     * True when the robot has entered a copy of every terrain named by this leg's
     * crossings. True for legs without crossings.
     *
     * <p>an untraversed {@code .cross(id)} keeps its leg in DRIVING until completed
     * or terminated by a failure condition.
     */
    public boolean crossingsTraversed() {
        checkNotClosed();
        return TempoNativeFast.tempo_replanner_crossings_traversed(handle) != 0;
    }

    /** replace the follower gains live; survives replans. Package-private: TempoAuto's hook. */
    void setGains(FollowerGains gains) {
        checkNotClosed();
        com.tempo.internal.CFollowerGains c = new com.tempo.internal.CFollowerGains();
        c.kp_xy = gains.kpXy();
        c.ki_xy = gains.kiXy();
        c.kd_xy = gains.kdXy();
        c.kp_theta = gains.kpTheta();
        c.ki_theta = gains.kiTheta();
        c.kd_theta = gains.kdTheta();
        TempoNative.INSTANCE.tempo_replanner_set_gains(handle, c);
    }

    /** current tracking error in meters. */
    public double trackingErrorM(Pose2d currentPose, double nowS) {
        return trackingErrorM(CorePose.of(Objects.requireNonNull(currentPose, "currentPose")), nowS);
    }

    double trackingErrorM(CorePose currentPose, double nowS) {
        checkNotClosed();
        return TempoNativeFast.tempo_replanner_tracking_error(handle, tickPose(currentPose), nowS);
    }

    /**
     * The reference pose at {@code nowS} along the planned trajectory. Cross-track error is
     * measured against this time-indexed setpoint, not the nearest path point.
     * Useful for expected-vs-actual plots. Returns {@code null} if the native call fails.
     *
     * <p>the reference comes back through one record this replanner keeps, so call this from
     * the thread that ticks the replanner, like every other call on it.
     */
    public Pose2d targetPose(double nowS) {
        CorePose target = coreTargetPose(nowS);
        return target == null ? null : target.toWpi();
    }

    CorePose coreTargetPose(double nowS) {
        checkNotClosed();
        if (TempoNativeFast.tempo_replanner_target_state(handle, nowS, targetState.getPointer())
            != 0) {
            return new CorePose(targetStateBytes.getDouble(0), targetStateBytes.getDouble(8),
                targetStateBytes.getDouble(16));
        }
        return null;
    }

    /**
     * sample the currently-active planned trajectory at {@code count}
     * evenly-spaced points, for visualization (e.g., publishing to
     * NetworkTables for an AdvantageScope path overlay). Each pose's
     * heading is the trajectory tangent direction.
     *
     * <p>{@code count} is clamped to [2, 65,536]. Default callers use
     * something like 50.
     */
    public Pose2d[] plannedPoses(int count) {
        return CorePose.toWpi(corePlannedPoses(count));
    }

    CorePose[] corePlannedPoses(int count) {
        checkNotClosed();
        int n = Math.max(2, Math.min(POSE_SAMPLE_CAP, count));
        double[] buf = new double[n * 3];
        int actual = TempoNative.INSTANCE.tempo_replanner_planned_poses(handle, n, buf);
        CorePose[] out = new CorePose[actual];
        for (int i = 0; i < actual; i++) {
            out[i] = new CorePose(buf[i * 3], buf[i * 3 + 1], buf[i * 3 + 2]);
        }
        return out;
    }

    /**
     * sample the baked rotation heading profile (target_heading_rad, not the
     * path tangent) at {@code count} evenly-spaced time points across the
     * trajectory. Used by conformance tests to check that rotation keyframes
     * reach the Rust core through the JNA ABI.
     *
     * <p>Package-private: conformance and rotation tests only.
     */
    double[] sampledRotationHeadings(int count) {
        checkNotClosed();
        int n = Math.max(2, count);
        double[] out = new double[n];
        int actual = TempoNative.INSTANCE.tempo_replanner_sample_headings(handle, n, out);
        if (actual != n) {
            throw new TempoException(
                "tempo_replanner_sample_headings returned " + actual + ", expected " + n);
        }
        return out;
    }

    /** the rotation profile this replanner was built with. */
    HeadingSpec rotation() {
        return rotation;
    }

    /** free the native replanner. Safe to call multiple times. */
    @Override
    public void close() {
        if (handle != null) {
            TempoNative.INSTANCE.tempo_replanner_free(handle);
            handle = null;
        }
        controlSession.end(true);
    }

    private void checkNotClosed() {
        if (handle == null) {
            throw new IllegalStateException("Replanner has been closed");
        }
    }

}
