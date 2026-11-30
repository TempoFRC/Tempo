package com.tempo.internal;

import com.sun.jna.Library;
import com.sun.jna.Native;
import com.sun.jna.Pointer;

/**
 * JNA interface mapping the pure C ABI exported by the {@code tempo_core}
 * Rust library. This is the single point of contact between Java and Rust;
 * no other code in the project should call native methods directly.
 *
 * <h2>JNA conventions used here</h2>
 * A C {@code void*} crosses as a {@link Pointer} and a {@code const char*} return comes
 * back as an auto-decoded {@link String}. A {@code u32} crosses as an {@code int}: the
 * fixed-width types are used in place of {@code size_t}/{@code usize} to keep a 64-bit
 * argument off the 32-bit roboRIO's register pairs, which {@link #tempo_load_pack}
 * explains. A byte buffer crosses as a {@code byte[]} with a separate {@code int}
 * length, a C {@code bool} as a {@code byte} (see below), a by-value
 * {@code #[repr(C)]} struct as a Structure with a nested {@code ByValue} subclass, and
 * a pointer to one as the Structure's own {@link com.sun.jna.Structure#getPointer()}
 * after {@link com.sun.jna.Structure#write()}.
 *
 * <h2>The bool hazard</h2>
 * JNA's default {@code boolean} marshaling uses 4 bytes (to match Windows'
 * {@code BOOL} which is an int). Rust {@code bool} is 1 byte. Mixing them
 * silently gives wrong answers. Every Rust-side {@code bool} return or
 * struct field is declared as {@code byte} here and converted at the
 * higher-level Java API.
 */
public interface TempoNative extends Library {

    /**
     * the one loaded copy of tempo_core, opened through {@link NativeLoader}
     * rather than {@link Native#load} directly. That indirection puts the
     * native packaged in this JAR ahead of whatever {@code LD_LIBRARY_PATH}
     * and {@code ld.so.cache} resolve to, and it applies however this field is
     * first reached; {@link NativeLoader} documents the full search order.
     */
    TempoNative INSTANCE = NativeLoader.loadTempoNative();

    // error retrieval

    /** Thread-local last-error message, or null if no error. */
    String tempo_last_error();

    Pointer tempo_authoring_query_v1(Pointer pack, byte[] request, int length);

    void tempo_authoring_free_v1(Pointer answer);

    // Game pack

    /**
     * Parse TOML bytes to a pack handle. Returns null on failure.
     *
     * <p>{@code tomlLen} is declared {@code int} because the Rust side takes a
     * {@code u32}. A Java {@code long} is a fixed 64-bit value in JNA, and on the
     * 32-bit roboRIO the ARM AAPCS puts a 64-bit argument in an even-aligned register
     * pair: that shifts every argument after it and corrupted the pointer that
     * follows. ({@link com.sun.jna.NativeLong} is the platform-sized type, and no
     * signature here uses one.)
     */
    Pointer tempo_load_pack(byte[] toml, int tomlLen);

    /** Release a pack handle. Safe to call with null. */
    void tempo_free_pack(Pointer pack);

    /**
     * write the pack's field-center coordinates (mirroring pivot for the
     * centerRotate alliance transform) into {@code outXY[0]} (x) and
     * {@code outXY[1]} (y). Returns 1 on success, 0 on error.
     *
     * <p>{@code outXY} must be a pre-allocated {@code double[2]}.
     */
    byte tempo_pack_field_center(Pointer pack, double[] outXY);

    /**
     * returns 1 if this pack uses the {@code fieldCenter} origin (WPILib 2027+
     * default), 0 if it uses the {@code alwaysBlue} origin (WPILib 2026 default).
     * returns 0 if {@code pack} is null.
     *
     * <p>declared as {@code byte} (not {@code boolean}) to avoid JNA's 4-byte
     * boolean marshaling hazard (Rust {@code bool} is 1 byte).
     */
    byte tempo_pack_is_field_center(Pointer pack);

    /** Pack symmetry code (C5): 0 rotational, 1 mirror, 2 none. */
    byte tempo_pack_symmetry(Pointer pack);

    /**
     * number of avoid zones defined in this pack (0-64).
     * returns 0 if {@code pack} is null.
     */
    int tempo_pack_avoid_zone_count(Pointer pack);

    /**
     * Index of the avoid zone with the given ID, or -1 if not found.
     *
     * <p>{@code idBytes} is the UTF-8 encoded zone ID; {@code idLen} is its
     * byte length. The index is the bit position in the avoid mask.
     *
     * <p>{@code idLen} is declared as Java {@code int} (32-bit) to match
     * Rust's {@code u32}.
     */
    int tempo_pack_avoid_zone_index(Pointer pack, byte[] idBytes, int idLen);

    /**
     * UTF-8 id of the avoid zone at {@code index}; writes up to {@code outCap}
     * bytes and returns the id's full byte length (0 = index out of range).
     */
    int tempo_pack_avoid_zone_id(Pointer pack, int index, byte[] out, int outCap);

    /**
     * Avoid-mask bits of every avoid zone with the given id (UTF-8 bytes +
     * length), or 0 if no avoid zone has it. A symmetric pack holds the
     * authored zone and its derived copy under one id at two bit positions.
     */
    long tempo_pack_avoid_zone_mask(Pointer pack, byte[] idBytes, int idLen);

    /** number of terrain features in the pack (incl. derived mirror copies). */
    int tempo_pack_terrain_count(Pointer pack);

    /**
     * Index of the terrain with the given id (UTF-8 bytes + length), or -1. This
     * is the {@code terrain_index} used in a {@link CCrossing} entry (pointed to
     * by {@link CReplannerConfig#cross_order_ptr}) and the array index into
     * {@link CReplannerConfig#terrain_cross_speed_ptr}.
     */
    int tempo_pack_terrain_index_by_id(Pointer pack, byte[] idBytes, int idLen);

    /**
     * default avoid mask for this pack: bit i is set when pack avoid zone i
     * has {@code enabled_by_default = true}. Pass as the starting value of
     * {@link CReplannerConfig#avoid_zone_mask} before clearing disabled bits.
     *
     * <p>returns 0 if {@code pack} is null.
     */
    long tempo_pack_default_avoid_mask(Pointer pack);

    /**
     * write the named element's axis-aligned bounding box into {@code outMinMax}
     * as {@code [minX, minY, maxX, maxY]}. Returns 1 if an obstacle, zone, or
     * avoid zone with that id exists in the pack, 0 otherwise.
     *
     * <p>{@code idBytes} is the UTF-8 element id; {@code idLen} its byte length
     * (32-bit to match Rust's {@code u32}). {@code outMinMax} must be a
     * pre-allocated {@code double[4]}.
     */
    byte tempo_pack_element_bounds(Pointer pack, byte[] idBytes, int idLen, double[] outMinMax);

    /**
     * which bucket of the pack owns the id: 1 obstacle, 2 terrain, 3 region,
     * 4 avoid zone, 0 nothing. Resolution order matches
     * {@link #tempo_pack_element_bounds}, so the two never disagree about which
     * entry an id names.
     */
    byte tempo_pack_element_kind(Pointer pack, byte[] idBytes, int idLen);

    /**
     * write the field dimensions into {@code outLengthWidth[0]} (length, +X) and
     * {@code [1]} (width, +Y), in meters. Returns 1 on success, 0 on error.
     * {@code outLengthWidth} must be a pre-allocated {@code double[2]}.
     */
    byte tempo_pack_field_dimensions(Pointer pack, double[] outLengthWidth);

    /**
     * 1 if {@code point} is inside any physical obstacle of the pack, else 0. Terrain is not
     * an obstacle here, and {@code alliance} (0 Blue, 1 Red, 2 Neutral) does not narrow the
     * check: the core only validates it, returning 0 for any other byte.
     */
    byte tempo_pack_point_in_obstacle(Pointer pack, CPoint2d.ByValue point, byte alliance);

    /** 1 if {@code point} is inside the zone with the given UTF-8 id, else 0 (incl. unknown id). */
    byte tempo_pack_point_in_zone(Pointer pack, CPoint2d.ByValue point, byte[] idBytes, int idLen);

    // Replanner lifecycle

    /**
     * build a replanner from a fully-populated config. The caller prepares
     * a {@link CReplannerConfig}, calls {@code write()} on it to sync Java
     * fields to native memory, and passes the struct's backing pointer.
     *
     * @return replanner handle on success, or null on failure.
     */
    Pointer tempo_replanner_new(Pointer configPtr);

    /**
     * Like {@link #tempo_replanner_new} but the route flows through interior
     * via-points (one spline + one profile; the robot does not rest at vias).
     *
     * <p>{@code viasPtr} points to a packed array of {@code viaCount} CPoint2d
     * values (each 16 bytes: two f64 fields x_m, y_m). The Rust side copies
     * the array immediately; the caller may free the memory after this returns.
     * {@code viaCount} is 32-bit to match Rust's {@code u32}.
     *
     * @return replanner handle on success, or null on failure.
     */
    Pointer tempo_replanner_new_via(Pointer configPtr, Pointer viasPtr, int viaCount);

    /**
     * Like {@link #tempo_replanner_new_via} but each via also carries a speed
     * cap (m/s) the profile must not exceed at that waypoint, representing the author's
     * flow-through fraction, which on a merged run has no segment boundary to
     * bind at.
     *
     * <p>{@code capsPtr} points to a packed array of {@code viaCount} f64s,
     * parallel to {@code viasPtr}. A non-finite entry means "no cap there".
     *
     * @return replanner handle on success, or null on failure.
     */
    Pointer tempo_replanner_new_via_capped(
        Pointer configPtr, Pointer viasPtr, Pointer capsPtr, int viaCount);

    /** build with required crossing targets and optional via points and speed caps. */
    Pointer tempo_replanner_new_targeted(
        Pointer configPtr, Pointer viasPtr, Pointer capsPtr, int viaCount,
        Pointer targetsPtr, int targetCount);

    /** build with chassis angular acceleration limits and optional route anchors. */
    Pointer tempo_replanner_new_with_angular_acceleration(
        Pointer configPtr, Pointer viasPtr, Pointer capsPtr, int viaCount,
        Pointer targetsPtr, int targetCount, double maxAngularAccelerationRadS2);

    /** Build with a preferred obstacle gap and all route anchors. */
    Pointer tempo_replanner_new_with_margin_v1(
        Pointer configPtr, Pointer viasPtr, Pointer capsPtr, int viaCount,
        Pointer targetsPtr, int targetCount, double maxAngularAccelerationRadS2,
        double obstacleMarginM);

    /**
     * {@link #tempo_replanner_new_with_margin_v1} for a mecanum robot. A NaN
     * {@code turnRadiusM} takes the radius from the footprint; {@code freeHeading}
     * is a C {@code u8}, nonzero when the host picks the heading while driving.
     */
    Pointer tempo_replanner_new_mecanum_v2(
        Pointer configPtr, Pointer viasPtr, Pointer capsPtr, int viaCount,
        Pointer targetsPtr, int targetCount, double maxAngularAccelerationRadS2,
        double obstacleMarginM, double strafeEfficiency, double turnRadiusM,
        byte freeHeading, double mecanumMargin, Pointer plannedAims, int plannedAimCount);

    byte tempo_mecanum_limit_command_v1(double efficiency, double radius, double margin,
        double maxSpeed, double maxAcceleration, double dt, double[] command, double[] previous, double[] out);

    /**
     * a mecanum replanner's bound on a host-evaluated aim's turn over the loop starting
     * at {@code nowS}: writes [rate rad/s, acceleration rad/s^2] to {@code out2} and
     * returns 1 (a C {@code u8}), or returns 0 for a replanner without mecanum limits.
     */
    byte tempo_replanner_aim_turn_limit_v1(Pointer replannerPtr, double nowS, double[] out2);

    /** Angular rate of the active plan at the follower clock. */
    double tempo_replanner_target_angular_velocity_v1(Pointer replannerPtr, double nowS);

    /**
     * one aim step under a turn limit: writes [heading rad, rate rad/s] to {@code out2}
     * and returns 1 (a C {@code u8}), or 0 for a null {@code out2}.
     */
    byte tempo_aim_limited_step_v1(
        double fromRad, double targetRad, double lastRateRadS, double dtS,
        double rateRadS, double accelerationRadS2, double[] out2);

    /**
     * how many via-points the active plan has crossed so far (planned-time
     * based, monotonic across replans). Returns 0 for a non-via replanner or
     * null pointer. {@code nowS} is the current wall-clock time (seconds).
     *
     * <p>return type is {@code int} (32-bit) to match Rust's {@code u32}.
     */
    int tempo_replanner_vias_passed(Pointer replannerPtr, double nowS);

    /** Release a replanner handle. Safe to call with null. */
    void tempo_replanner_free(Pointer replannerPtr);

    // Replanner operations: hot path

    /**
     * compute the chassis command for this tick. Takes the pose by value
     * (not as a pointer) because that's how the Rust signature is declared.
     *
     * <p>{@code headingOverrideRad} controls the per-tick reactive rotation override:
     * <ul>
     *   <li>{@code Double.NaN} -> no override; the replanner uses its stored
     *       rotation profile.</li>
     *   <li>finite value -> this angle is used as the target rotation for
     *       this tick only, overriding the stored profile.</li>
     * </ul>
     * the Java side uses NaN for deterministic profiles and computes the angle from
     * the cached point + current pose for reactive facing targets.
     *
     * @return commanded chassis speeds (robot frame) by value. On error,
     *         returns zero speeds and sets {@link #tempo_last_error()}.
     */
    CRobotSpeeds.ByValue tempo_replanner_tick(
        Pointer replannerPtr,
        CPose2d.ByValue pose,
        double now_s,
        double headingOverrideRad
    );

    /**
     * Rebase a replanner's wall-clock time origin to {@code now_s}. Call at activation
     * so time spent cached does not advance the follower beyond {@code t_into = 0}.
     * Clears transient blend/replan/stall state; preserves the planned route.
     */
    void tempo_replanner_rebase_time(Pointer replannerPtr, double now_s);

    /** True (1) once the trajectory has fully elapsed. */
    byte tempo_replanner_is_complete(Pointer replannerPtr, double now_s);

    /** True (1) once the robot is wedged: commanded to move but not making progress. */
    byte tempo_replanner_is_stalled(Pointer replannerPtr);

    /** True (1) when every crossing this leg authored has actually been driven through. */
    byte tempo_replanner_crossings_traversed(Pointer replannerPtr);

    void tempo_replanner_set_gains(Pointer replannerPtr, CFollowerGains gains);

    /**
     * one deterministic SimRun physics session (integrator + seeded realism
     * streams), shared by every binding so a seeded run is identical across
     * languages. Null on invalid parameters.
     */
    Pointer tempo_sim_physics_new(
        double xM, double yM, double headingRad,
        double tickS, double motorLagTauS, double accelLimitMps2,
        double odomSigmaXyM, double odomSigmaThetaRad, double loopJitterSigmaS,
        long seed);

    /** writes the current reported pose as [x, y, heading]. Returns 1 on success. */
    byte tempo_sim_physics_reported(Pointer simPtr, double[] out3);

    /**
     * advance one loop period under a robot-frame command. Writes
     * [true_x, true_y, true_h, reported_x, reported_y, reported_h, t_s, dt_s].
     */
    byte tempo_sim_physics_step(
        Pointer simPtr, double vxMps, double vyMps, double omegaRadPs, double[] out8);

    void tempo_sim_physics_free(Pointer simPtr);

    /**
     * The core auto sequencer: built from the
     * serialized route; commands stay host-side and fire back as
     * (segment, kind, index) references.
     */
    Pointer tempo_auto_new(Pointer packPtr, byte[] routeJson, int routeJsonLen, byte runtimeAlliance);

    /**
     * read a robot configuration resolved for routes ({@code tempo.route-config/v1}): an owned
     * handle for {@link #tempo_config_free_v1}, or null with the error slot set.
     */
    Pointer tempo_config_new_v1(byte[] json, int jsonLen);

    /** release a configuration handle; null is harmless. */
    void tempo_config_free_v1(Pointer config);

    /**
     * speed level {@code level}'s eight limits ({@code 0} FULL to {@code 3} CRAWL) into
     * {@code out}: 0; 1 with the refusal in the error slot where the drive cannot give the level;
     * -1 with the error slot set.
     */
    int tempo_config_speed_v1(Pointer config, byte level, double[] out);

    /**
     * the {@code [velocity, acceleration]} angular caps routes run under, 0 for none, into
     * {@code out}: 0; 1 with the refusal in the error slot; -1 with the error slot set.
     */
    int tempo_config_angular_v1(Pointer config, double[] out);

    /** 1 when every route resolves the same under both handles, 0 when one may not, -1 on error. */
    int tempo_config_same_route_v1(Pointer a, Pointer b);

    /**
     * the warning where the configuration's measured limits differ from its drive model, written
     * into {@code buf} when it fits {@code capacity}; its length (0 for none), or -1 with the
     * error slot set.
     */
    int tempo_config_measured_warning_v1(Pointer config, byte[] buf, int capacity);

    /**
     * a calibration made from {@code tempo.calibration-settings/v1}: an owned handle for
     * {@link #tempo_calibration_free_v1}, or null with the error slot set.
     */
    Pointer tempo_calibration_new_v1(byte[] json, int jsonLen);

    /** release a calibration; null is harmless. */
    void tempo_calibration_free_v1(Pointer calibration);

    /**
     * one loop: the pose {@code [x, y, heading]}, the measured robot-relative speeds or null, the
     * wheel positions (rad) or null; writes the robot-relative command to {@code out}. 0 running,
     * 1 finished, 2 stopped, -1 with the error slot set.
     */
    int tempo_calibration_tick_v1(Pointer calibration, double tS, double[] pose,
        double[] measured, double[] wheels, int wheelCount, double[] out);

    /** stop a running calibration with {@code reason} (UTF-8); 0, or -1 on error. */
    int tempo_calibration_stop_v1(Pointer calibration, byte[] reason, int reasonLen);

    /**
     * record whether the merged result was written to the saved file: {@code saved} nonzero
     * where it was, zero where it was not, with {@code why} (UTF-8) the reason; the report then
     * says which. 0, or -1 on error.
     */
    int tempo_calibration_saved_v1(Pointer calibration, byte saved, byte[] why, int whyLen);

    /**
     * the calibration's text written into {@code buf} when it fits {@code capacity}, its length
     * either way: {@code what} 0 the result JSON, 1 the report with its config line in
     * {@code language} (0 Java, 1 Python, 2 C++), 2 the running routine's name. -1 on error.
     */
    int tempo_calibration_text_v1(Pointer calibration, byte what, byte language, byte[] buf,
        int capacity);

    /**
     * the result to save, keeping the readings of {@code previous} (UTF-8 JSON, or null) this run
     * did not take, written into {@code buf} when it fits {@code capacity}; its length, or -1.
     */
    int tempo_calibration_merged_v1(Pointer calibration, byte[] previous, int previousLen,
        byte[] buf, int capacity);

    /**
     * read an authored route ({@code tempo.authored-route/v1}): an owned handle for
     * {@link #tempo_route_free_v1}, or null with the error slot set.
     */
    Pointer tempo_route_new_v1(byte[] json, int jsonLen);

    /** release a route handle; null is harmless. */
    void tempo_route_free_v1(Pointer route);

    /**
     * the core auto sequencer built from a configuration and an authored route, as
     * {@link #tempo_auto_new} builds it from the serialized route the pair resolves to.
     * {@code planningMode} is 0 for the default, 1 replay, 2 robot; a NaN {@code planWaitS}
     * takes the default wait. Null with the error slot set and {@code problemCode[0]} written:
     * 0 for a route the core rejects, else the authoring refusal's place in
     * {@code authoringRefusals.json} {@code types}, from 1.
     */
    Pointer tempo_auto_new_v2(Pointer packPtr, Pointer config, Pointer route,
        byte runtimeAlliance, byte planningMode, double planWaitS, byte[] problemCode);

    /**
     * the serialized route ({@code tempo.sequencing-route/v1}, UTF-8) {@code route} resolves to
     * under {@code config}, written into {@code buf} when it fits {@code capacity}; its length
     * either way, or -1 with the error slot set.
     */
    int tempo_route_json_v1(Pointer route, Pointer config, byte[] buf, int capacity);

    /** prepare the first trajectory without starting execution; -1 reports an error. */
    int tempo_auto_warm(Pointer autoPtr);

    /**
     * how the plans {@code tempo_auto_warm} and {@code tempo_auto_warm_later_legs_v1} asked for
     * stand: the count landed into {@code out[0]} and the count asked for into {@code out[1]}.
     * 0, or -1 with the error slot set.
     */
    int tempo_auto_warm_progress_v1(Pointer autoPtr, int[] out);

    /**
     * ask for the look-ahead plans of a route's later legs while disabled, with no plan of its
     * first leg: 1 once asked, 0 while a worker negotiates the route's junctions or once the
     * auto runs, -1 with the error slot set.
     */
    int tempo_auto_warm_later_legs_v1(Pointer autoPtr);

    /**
     * the planning groups whose warm-up plan found no route: the first and last leg of each,
     * two values a group, up to {@code cap} groups into {@code out}. Returns how many there
     * are, or -1 with the error slot set.
     */
    int tempo_auto_warm_no_route_v1(Pointer autoPtr, int[] out, int cap);

    /**
     * end a Setlist route moving into the next drive: route {@code next} built under
     * {@code config}, joined at the through {@code fraction}. {@code freeHeading} is 1 where
     * {@code next} names no start heading, {@code compareHeading} 1 where the join compares
     * headings; {@code translationM} and {@code rotationRad} are the join's tolerance, both NaN
     * to read them from the two routes. 1 moving, 0 at rest, -1 with the error slot set and
     * {@code problemCode[0]} written as {@link #tempo_auto_new_v2} writes it.
     */
    int tempo_auto_flow_into_v2(Pointer autoPtr, Pointer next, Pointer config, double fraction,
        byte freeHeading, byte compareHeading, double translationM, double rotationRad,
        byte[] problemCode);

    /**
     * the drive a Setlist runs from {@code start} (x, y, heading, in {@code next}'s frame) to
     * the start of route {@code next}, as a route handle for {@link #tempo_auto_new_v2} under
     * {@code config}: one leg at {@code config}'s Speed.FULL limits. With {@code pack} not null,
     * a start more than {@code radiusM} off the field refuses with {@code problemCode[0]} 7.
     * {@code leg}, when not null, receives the leg's target x, y, its eight limits, the heading
     * it starts on and the heading it arrives on (NaN for none). Null with the error slot set
     * and {@code problemCode[0]} written otherwise, as {@link #tempo_auto_new_v2} writes it.
     */
    Pointer tempo_route_connector_v1(Pointer next, Pointer config, Pointer pack, double[] start,
        double radiusM, byte freeHeading, double[] leg, byte[] problemCode);

    /**
     * start a route's first leg from the robot moving at the field-frame velocity and turn
     * rate the route before it left: 1 flowing in, 0 at rest, -1 with the error slot set.
     */
    int tempo_auto_flow_in_v1(Pointer autoPtr, double vxMps, double vyMps, double omegaRadS);

    /**
     * plan a route's first leg ahead from x, y, heading, vx, vy and turn rate in
     * {@code state}: 1 asked, 0 not, -1 with the error slot set.
     */
    int tempo_auto_expect_entry_v1(Pointer autoPtr, double[] state);

    /**
     * where a flowing route's last plan hands over, the six values {@code expect_entry}
     * reads, into {@code out}: 1 written, 0 none, -1 with the error slot set.
     */
    int tempo_auto_planned_exit_v1(Pointer autoPtr, double[] out);

    /**
     * vx, vy, turn rate and the moving handover distance a route that ended moving into the
     * next drive left, into {@code out}: 1 written, 0 none, -1 with the error slot set.
     */
    int tempo_auto_flowed_out_v1(Pointer autoPtr, double[] out);

    /**
     * ask the core for exactly the logging items in {@code mask}, a bit each in the order of
     * {@code tests/fixtures/api/logging.json}. 0, or -1 with the error slot set.
     */
    int tempo_auto_set_log_mask(Pointer autoPtr, int mask);

    /**
     * the logging frame at {@code nowS} (20 slots) and the queued events (8 slots each, their
     * text in {@code outText}), oldest first, taken off the queue as written. Returns the
     * events written, or -1 with the error slot set.
     */
    int tempo_auto_log_v1(Pointer autoPtr, double nowS, double[] outFrame, int frameCap,
        double[] outEvents, int eventCap, byte[] outText, int textCap);

    /**
     * the zones the current leg plans around: their f64 slots and name bytes into
     * {@code outSizes}, and, when both fit, each zone as {@code [kind, corners, x, y, ...]}
     * with its name and a newline in {@code outNames}. Returns the zone count, or -1 with the
     * error slot set.
     */
    int tempo_auto_log_zones_v1(Pointer autoPtr, double[] outPoints, int pointsCap,
        byte[] outNames, int namesCap, int[] outSizes);

    /**
     * anchor the auto clock matchTime counts from, in the tick time base, before the first
     * tick. 1 applied, 0 refused (already ticked or not finite), -1 reports an error.
     */
    int tempo_auto_set_auto_start(Pointer autoPtr, double autoStartS);

    /**
     * the host has just reset odometry to the runtime start, having read {@code before*} from
     * the pose getter just before it: the route rests until a tick's pose shows the reset, for
     * up to 0.5 s. 1 applied, 0 refused (already ticked), -1 reports an error.
     */
    int tempo_auto_await_start_reset_v1(Pointer autoPtr, double beforeXM, double beforeYM,
        double beforeHeadingRad);

    /**
     * one sequencer tick. until/whenBits answer the current segment's endWhen
     * and Condition.when predicates; aimWhenBits answers its aims'
     * Condition.when predicates, and aimSupplied carries two doubles per aim
     * (SUPPLIED_HEADING: [rad, _]; TOWARD_SUPPLIER: [x, y]; NaN first slot =
     * supplier null; may be null with length 0 when no supplier aims).
     * writes [vx, vy, omega] and up to firedCap [segment, kind, index]
     * triples; returns total fired (-1 error).
     */
    int tempo_auto_tick(
        Pointer autoPtr, double xM, double yM, double headingRad, double nowS,
        byte until, long whenBits, long aimWhenBits,
        double[] aimSupplied, int aimSuppliedLen,
        double[] outSpeeds3, int[] outFired, int firedCap);

    /**
     * {@link #tempo_auto_tick} then the status at {@code nowS} in {@code outStatus}, as
     * {@link #tempo_auto_status} writes it. The status is written on a return of 0 or
     * more and left alone on -2 and -1.
     */
    int tempo_auto_tick_status(
        Pointer autoPtr, double xM, double yM, double headingRad, double nowS,
        byte until, long whenBits, long aimWhenBits,
        double[] aimSupplied, int aimSuppliedLen,
        double[] outSpeeds3, int[] outFired, int firedCap,
        double[] outStatus, int statusCap);

    /**
     * the runtime's status at {@code nowS} in up to {@code cap} doubles, every slot the value
     * the matching single query returns at that moment (layout in
     * {@code NativeAutoRuntime.STATUS_*}). Returns the slot count, -1 on a null handle.
     */
    int tempo_auto_status(Pointer autoPtr, double nowS, double[] out, int cap);

    /**
     * put the calling thread below the loops it serves, as the core's background planning
     * workers run; each helper thread whose work nothing waits for calls it first. 1 when the
     * thread runs there, 0 when the OS refused part of it.
     */
    byte tempo_run_below_the_loop();

    /**
     * forget the drivetrain lag the routes measured and share. Called as a config is applied, so
     * the routes built after it start on that config's follower latency and read the drivetrain
     * again.
     */
    void tempo_measured_lag_forget_v1();

    /**
     * put the calling thread beside the loops it serves, under {@code SCHED_BATCH} at nice 0, as
     * the core's urgent planning worker runs; the helper thread that builds what a loop is about to
     * start calls it first. 1 when the thread runs there, 0 otherwise.
     */
    byte tempo_run_beside_the_loop();

    /**
     * 0 NOT_STARTED, 1 PRE_BLOCKING, 2 DRIVING, 3 POST_BLOCKING, 4 WAITING, 5 DONE, 6 CANCELLED,
     * 7 HANDED_OFF.
     */
    int tempo_auto_phase(Pointer autoPtr);

    int tempo_auto_current_segment(Pointer autoPtr);

    byte tempo_auto_is_complete(Pointer autoPtr);

    void tempo_auto_notify_blocking_done(Pointer autoPtr, double nowS);

    void tempo_auto_notify_arrived(Pointer autoPtr, double nowS);

    /** the leg's arriveWith command ended: HANDED_OFF -> POST_BLOCKING. */
    void tempo_auto_notify_handoff_done(Pointer autoPtr, double nowS);

    /**
     * the robot's measured robot-relative motion, which the route's first command, and the
     * first after an arriveWith hand-off, steps from within the leg's limits. 0, or -1 for a
     * null handle.
     */
    int tempo_auto_set_measured_motion_v1(Pointer autoPtr, double vxMps, double vyMps,
        double omegaRadS);

    /** Record a host controller's final robot-relative output at the latest tick. */
    int tempo_auto_record_output_v1(Pointer autoPtr, double nowS, double vxMps, double vyMps,
        double omegaRadS);

    /** Brake a pending route using three motion, five limit and ten history values. */
    int tempo_brake_output_v1(double nowS, double headingRad, double[] motion, double[] limits,
        double[] history, double[] out);

    /** the leg's arriveWith command could not start: HANDED_OFF -> DRIVING. */
    void tempo_auto_notify_handoff_refused(Pointer autoPtr, double nowS);

    /** Runtime-frame start pose (mirrored when flipped) as [x, y, heading]. */
    byte tempo_auto_runtime_start_pose(Pointer autoPtr, double[] out3);

    byte tempo_auto_wedged(Pointer autoPtr);

    /** Time-indexed reference pose as [x, y, heading]; 0 when not driving. */
    byte tempo_auto_expected_pose(Pointer autoPtr, double nowS, double[] out3);

    /** up to maxCount [x, y, heading] triples along the active plan; returns the count. */
    int tempo_auto_planned_poses(Pointer autoPtr, int maxCount, double[] out);

    /** writes [leg, of, elapsedS]. */
    byte tempo_auto_progress(Pointer autoPtr, double nowS, double[] out3);

    /** Runtime-frame target of the current segment as [x, y]. */
    byte tempo_auto_current_target(Pointer autoPtr, double[] out2);

    /**
     * the console lines for the route's passed triggers the leg's arrival may fire,
     * UTF-8, separated by {@code '\n'}. Writes at most {@code cap} bytes and returns the full
     * length; 0 when there are none.
     */
    int tempo_auto_passed_on_arrival_lines(Pointer autoPtr, byte[] out, int cap);

    /** runtime-frame end heading of the current segment; 0 for face-travel or none. */
    byte tempo_auto_current_target_heading(Pointer autoPtr, double[] out1);

    /** Replan observability: completed count, last-replan time (NaN = none), failed latch. */
    void tempo_auto_replan_stats(
        Pointer autoPtr,
        java.nio.IntBuffer outCompleted,
        java.nio.DoubleBuffer outLastReplanS,
        java.nio.ByteBuffer outFailed);

    /** Legs dropped for want of a route; writes up to cap indices, returns the total. */
    int tempo_auto_skipped_segments(Pointer autoPtr, int[] out, int cap);

    /** Legs that drove but ended out of tolerance; writes up to cap indices, returns the total. */
    int tempo_auto_missed_segments(Pointer autoPtr, int[] out, int cap);

    int tempo_auto_failed_segments_v1(Pointer autoPtr, int[] out, int cap);

    /** seconds since the current DRIVING phase began; NaN when not driving. */
    double tempo_auto_segment_elapsed(Pointer autoPtr, double nowS);

    /** planned reference for a hook follower as [x, y, heading, vx, vy]; 0 = no plan. */
    byte tempo_auto_target_state(Pointer autoPtr, double nowS, double[] out5);
    int tempo_auto_control_reference(Pointer autoPtr, double nowS, double[] out7);
    int tempo_replanner_control_reference(Pointer ptr, double nowS, double[] out7);

    /** Drain fired refs accumulated outside a tick (the notify seams fire too). */
    int tempo_auto_drain_fired(Pointer autoPtr, int[] outFired, int firedCap);

    /** live gains override (dashboard tuning): running leg now, later legs at install. */
    void tempo_auto_apply_gains(
        Pointer autoPtr, double kpXy, double kiXy, double kdXy,
        double kpTheta, double kiTheta, double kdTheta);

    /** Fail-case signal: unconditional DRIVING -> POST transition. */
    void tempo_auto_notify_failed(Pointer autoPtr, double nowS);

    /** Pre-generated look-ahead poses as [x, y, heading] triples; returns the count. */
    int tempo_auto_planned_poses_ahead(
        Pointer autoPtr, int countPerUnit, double[] out, int maxTotal);

    void tempo_auto_cancel(Pointer autoPtr);

    /**
     * Boot-time field prebake: bakes the pack's static plan-graph for one
     * alliance so the first auto's construction and first live plan find the
     * field already indexed. {@code footprintXy} is x/y pairs (the exact outline the route
     * serializer sends) and {@code footprintPlainCircle} mirrors its plain-circle rule, so the
     * baked key matches runtime keys.
     */
    int tempo_auto_prebake_field(
        Pointer pack, byte alliance, double robotRadiusM,
        double[] footprintXy, int footprintLen, byte footprintPlainCircle,
        long avoidMask);

    void tempo_auto_free(Pointer autoPtr);

    void tempo_replanner_replan_stats(
        Pointer replannerPtr,
        java.nio.IntBuffer outCompleted,
        java.nio.DoubleBuffer outLastReplanS,
        java.nio.ByteBuffer outFailed);

    /**
     * the fraction of the replanner's drive covered along its planned path. Returns
     * NaN on error, with the reason in {@code tempo_last_error}.
     */
    double tempo_replanner_leg_distance_fraction_v1(
        Pointer replannerPtr,
        double x_m,
        double y_m,
        double now_s
    );

    /** current Euclidean tracking error in meters. Returns -1.0 on error. */
    double tempo_replanner_tracking_error(
        Pointer replannerPtr,
        CPose2d.ByValue pose,
        double now_s
    );

    /**
     * sample the replanner's current planned trajectory at evenly-spaced
     * points. Writes (x_m, y_m, heading_rad) triples into {@code outXyh},
     * which must be a pre-allocated {@code double[]} of length
     * {@code 3 * maxCount}. Returns the actual number of poses written
     * (at most maxCount). Returns 0 on null inputs or panic.
     *
     * <p>{@code maxCount} is declared {@code int} for the same reason
     * {@link #tempo_load_pack}'s length is: the Rust side takes a {@code u32}, and a
     * 64-bit argument would take an even-aligned register pair on the 32-bit roboRIO
     * and shift the pointer after it.
     */
    int tempo_replanner_planned_poses(
        Pointer replannerPtr,
        int maxCount,
        double[] outXyh
    );

    // Custom-follower support (wrapper-side followers)

    /**
     * read the reference state the active follower is tracking (the planned
     * pose + velocity a wrapper-side custom follower should drive toward).
     * writes into the {@link CTargetState} backing {@code outTargetState}.
     * returns 1 on success, 0 on null inputs or panic.
     */
    byte tempo_replanner_target_state(
        Pointer replannerPtr,
        double now_s,
        Pointer outTargetState
    );

    /**
     * compute the built-in follower command for this tick (drift re-route check
     * + post-replan blend). The command Tempo would issue; a wrapper-side hook
     * reads it to edit or replace the final drivetrain command.
     * {@code headingOverrideRad} uses the same NaN-as-"no override" convention as
     * {@link #tempo_replanner_tick}.
     */
    CRobotSpeeds.ByValue tempo_replanner_compute(
        Pointer replannerPtr,
        CPose2d.ByValue pose,
        double now_s,
        double headingOverrideRad
    );

    /**
     * sample the baked rotation heading profile (target_heading_rad) at
     * {@code count} evenly-spaced time points across the trajectory duration,
     * writing into {@code outHeadings} (must be at least {@code count} doubles).
     * returns the number of headings written (== count on success, 0 on error).
     * <p>{@code count} is {@code int} (32-bit) to match Rust's {@code u32}.
     */
    int tempo_replanner_sample_headings(
        Pointer replannerPtr,
        int count,
        double[] outHeadings
    );

    /**
     * start the core's planning workers from the calling thread unless they run already, and
     * return how many run ({@code u32}). The workers take the calling thread's scheduling and
     * cannot raise it later, so {@code Tempo.configure} calls this on the robot program's main
     * thread.
     */
    int tempo_pool_start_v1();

    /**
     * the highest nice value among the core's live urgent planning workers, or
     * {@link Integer#MIN_VALUE} while none runs or where the core reads no nice value.
     */
    int tempo_pool_urgent_nice_v1();

    /** {@code sqrt(x^2 + y^2)}, correctly rounded: {@link CoreMath#hypot}. */
    double tempo_math_hypot_v1(double x, double y);

    /** {@code atan2(y, x)}, correctly rounded; {@link CoreMath#atan2} calls the direct-mapped twin. */
    double tempo_math_atan2_v1(double y, double x);

    /** {@code sin(x)}, correctly rounded: {@link CoreMath#sin}. */
    double tempo_math_sin_v1(double x);

    /** {@code cos(x)}, correctly rounded: {@link CoreMath#cos}. */
    double tempo_math_cos_v1(double x);
}
