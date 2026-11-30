package com.tempo.internal;

import com.sun.jna.Pointer;
import com.sun.jna.Structure;

import java.util.Arrays;
import java.util.List;

/**
 * JNA mirror of the Rust {@code CReplannerConfig} struct. This is the big
 * one: pack handle, alliance code, robot radius, and several embedded
 * sub-structs carrying constraints, gains, rotation profile, and settings.
 *
 * <p>Embedded structs (as opposed to pointers-to-structs) are declared as
 * fields whose type extends {@link Structure}. JNA lays them out inline,
 * matching {@code #[repr(C)]}'s behavior on the Rust side.
 *
 * <h2>Field order matches the Rust struct exactly</h2>
 * if Rust ever reorders the fields in {@code CReplannerConfig}, this class
 * must be updated to match. The compiler won't catch the mismatch; it's
 * a binary ABI contract, not a type-system contract.
 *
 * <h2>Avoid zone fields</h2>
 * {@code avoid_zone_mask} is a bitmask: bit i set -> include pack avoid zone i
 * in pathfinding. Obtain the pack default via
 * {@link TempoNative#tempo_pack_default_avoid_mask}.
 * {@code extra_rects_ptr} points to a native {@code CExtraRect[]} array (32
 * bytes each: four {@code f64} bounds) allocated by the caller; null when no
 * custom zones are added.
 */
@Structure.FieldOrder({
    "pack",
    "alliance",
    "robot_radius_m",
    "footprint_vertices_ptr",
    "footprint_vertex_count",
    "extension",
    "constraints",
    "gains",
    "start_heading_rad",
    "face_travel",
    "rotation_keyframes_ptr",
    "rotation_keyframe_count",
    "end_position",
    "settings",
    "start_pose",
    "start_time_s",
    "avoid_zone_mask",
    "extra_rects_ptr",
    "extra_rect_count",
    "extra_circles_ptr",
    "extra_circle_count",
    "keep_in_rects_ptr",
    "keep_in_rect_count",
    "keep_in_circles_ptr",
    "keep_in_circle_count",
    "cross_order_ptr",
    "cross_order_count",
    "terrain_cross_speed_ptr",
    "terrain_cross_speed_count",
    "follower_kind",
    "lookahead_m",
    "track_m",
    "curve_mode",
    "max_angular_velocity_rad_s",
    "follower_latency_s"
})
public class CReplannerConfig extends Structure {
    /** opaque handle from {@code tempo_load_pack}. */
    public Pointer pack;
    /** 0 = Blue, 1 = Red, 2 = Neutral. */
    public byte alliance;
    public double robot_radius_m;
    /** pointer to CPoint2d[] robot-frame footprint vertices, or null to use radius fallback. */
    public Pointer footprint_vertices_ptr;
    /** number of robot-frame footprint vertices. 0 when the pointer is null. */
    public int footprint_vertex_count;
    /** Directional mechanism extension applied to this plan. */
    public CRobotExtension extension;
    public CTrajectoryConstraints constraints;
    public CFollowerGains gains;
    /** initial robot heading (radians); the HeadingSpec start heading. */
    public double start_heading_rad;
    /** Differential drive: face travel direction; rotation keyframes ignored. Rust bool (1 byte). */
    public byte face_travel;
    /** pointer to a CRotationKeyframe array, or NULL when there are none. */
    public Pointer rotation_keyframes_ptr;
    /** number of keyframes at the pointer (Rust u32). */
    public int rotation_keyframe_count;
    public CPoint2d end_position;
    public CReplanSettings settings;
    public CPose2d start_pose;
    public double start_time_s;
    /**
     * bitmask controlling which pack avoid zones participate in pathfinding.
     * bit i = 1 -> include avoid zone i. Use
     * {@link TempoNative#tempo_pack_default_avoid_mask} to get the pack default.
     */
    public long avoid_zone_mask;
    /**
     * pointer to a native array of {@code CExtraRect} (32 bytes each), or null.
     * the caller must keep the backing memory alive until after
     * {@code tempo_replanner_new} returns.
     */
    public Pointer extra_rects_ptr;
    /** number of elements at {@code extra_rects_ptr}. Must be 0 when null. */
    public int extra_rect_count;
    /**
     * pointer to a native array of {@code CExtraCircle} (24 bytes each), or null.
     * the caller must keep the backing memory alive until after
     * {@code tempo_replanner_new} returns.
     */
    public Pointer extra_circles_ptr;
    /** number of elements at {@code extra_circles_ptr}. Must be 0 when null. */
    public int extra_circle_count;
    /**
     * pointer to a native array of {@code CExtraRect} (32 bytes each) the route
     * must stay inside (keep-in regions), or null.
     */
    public Pointer keep_in_rects_ptr;
    /** number of elements at {@code keep_in_rects_ptr}. Must be 0 when null. */
    public int keep_in_rect_count;
    /**
     * pointer to a native array of {@code CExtraCircle} (24 bytes each) the
     * route must stay inside (keep-in regions), or null.
     */
    public Pointer keep_in_circles_ptr;
    /** number of elements at {@code keep_in_circles_ptr}. Must be 0 when null. */
    public int keep_in_circle_count;
    /**
     * pointer to a native array of {@link CCrossing} (ordered terrain crossings
     * this segment drives <em>through</em>, the Composer's ordered, stackable
     * {@code .cross(Terrain)}), or null. Terrain not named here is a hard
     * obstacle (routed around); terrain named here is free space, threaded in
     * call order with each entry's crossing depth. The native allowance is twice
     * that depth. Resolve ids to terrain
     * indices via {@link TempoNative#tempo_pack_terrain_index_by_id}.
     */
    public Pointer cross_order_ptr;
    /** number of {@link CCrossing} at {@code cross_order_ptr}. 0 when null. */
    public int cross_order_count;
    /**
     * pointer to a native array of per-terrain speed caps (m/s), indexed like the
     * pack's {@code terrain[]}, or null. Each entry caps the robot's speed while
     * inside that terrain zone <em>when it is crossed</em>; a non-finite value
     * (e.g. {@code Double.POSITIVE_INFINITY}) or {@code <= 0} means "no cap".
     * sourced from the robot-side {@code TerrainConfigs}. Null / a shorter
     * array => no cap for the missing tail.
     */
    public Pointer terrain_cross_speed_ptr;
    /** number of elements at {@code terrain_cross_speed_ptr}. 0 when the pointer is null. */
    public int terrain_cross_speed_count;
    /** standard control: 0 = holonomic feedforward + PID, 2 = tank RAMSETE. */
    public byte follower_kind;
    /** Reserved scalar retained for C layout compatibility; ignored by standard control. */
    public double lookahead_m;
    /**
     * Robot track width (m) for Differential (follower_kind == 2). Used to build a
     * tank-feasible trajectory (the wheel-speed-vs-curvature cap). Ignored otherwise.
     */
    public double track_m;
    /** Curve style: 0 = Smooth (Catmull-Rom, default), 1 = Straight (chord polyline). */
    public byte curve_mode;
    /**
     * Chassis max angular velocity (rad/s); 0 = unset (no cap). Holonomic drives
     * slew-limit the reference heading to it so a face-travel reversal at a sharp
     * node, or an uncapped keyframe, ramps instead of stepping. Appended after
     * {@code curve_mode} to match the Rust struct's ABI-stable field order.
     */
    public double max_angular_velocity_rad_s;
    /**
     * sensor + actuation latency (s) the time-controlled follower leads its feedforward
     * by, to cancel the residual along-track lag (~v·latency). 0 = none. The last field,
     * matching the Rust struct's ABI-stable order.
     */
    public double follower_latency_s;

    public CReplannerConfig() {
        super();
        // JNA needs the embedded struct fields pre-allocated or it allocates
        // them lazily: setting them explicitly makes the memory layout
        // predictable and keeps the fields non-null.
        this.constraints = new CTrajectoryConstraints();
        this.footprint_vertices_ptr = null;
        this.footprint_vertex_count = 0;
        this.extension = new CRobotExtension();
        this.gains = new CFollowerGains();
        this.start_heading_rad = 0.0;
        this.face_travel = 0;
        this.rotation_keyframes_ptr = Pointer.NULL;
        this.rotation_keyframe_count = 0;
        this.end_position = new CPoint2d();
        this.settings = new CReplanSettings();
        this.start_pose = new CPose2d();
        this.extra_rects_ptr = null;
        this.extra_circles_ptr = null;
        this.keep_in_rects_ptr = null;
        this.keep_in_circles_ptr = null;
        this.cross_order_ptr = null;
        this.cross_order_count = 0;
        this.terrain_cross_speed_ptr = null;
        this.terrain_cross_speed_count = 0;
    }

    @Override
    protected List<String> getFieldOrder() {
        return Arrays.asList(
            "pack",
            "alliance",
            "robot_radius_m",
            "footprint_vertices_ptr",
            "footprint_vertex_count",
            "extension",
            "constraints",
            "gains",
            "start_heading_rad",
            "face_travel",
            "rotation_keyframes_ptr",
            "rotation_keyframe_count",
            "end_position",
            "settings",
            "start_pose",
            "start_time_s",
            "avoid_zone_mask",
            "extra_rects_ptr",
            "extra_rect_count",
            "extra_circles_ptr",
            "extra_circle_count",
            "keep_in_rects_ptr",
            "keep_in_rect_count",
            "keep_in_circles_ptr",
            "keep_in_circle_count",
            "cross_order_ptr",
            "cross_order_count",
            "terrain_cross_speed_ptr",
            "terrain_cross_speed_count",
            "follower_kind",
            "lookahead_m",
            "track_m",
            "curve_mode",
            "max_angular_velocity_rad_s",
            "follower_latency_s"
        );
    }
}
