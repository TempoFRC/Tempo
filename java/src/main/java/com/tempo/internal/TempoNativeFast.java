package com.tempo.internal;

import com.sun.jna.Native;
import com.sun.jna.NativeLibrary;
import com.sun.jna.Pointer;

/**
 * Direct-mapped ({@code Native.register}) bindings for the {@code tempo_auto_*}
 * calls that run every 20 ms control tick. Interface mapping routes each call
 * through a dynamic proxy, reflective {@code Function.invoke}, and per-argument
 * boxing: measurable overhead at ~19 calls per tick on the roboRIO. Direct
 * mapping compiles to a plain JNI stub.
 *
 * <p>only the per-tick surface lives here, and only signatures direct mapping
 * handles natively (primitives, primitive arrays, {@link Pointer}, NIO
 * buffers, and by-value {@link com.sun.jna.Structure}s). Everything else
 * (construction, pack loading, {@code String} returns) stays on
 * {@link TempoNative}, which remains the documentation of record for the
 * marshaling conventions (fixed-width lengths, the 1-byte bool hazard). Both
 * resolve the library through {@link NativeLoader}. JNA keeps a separate
 * {@link NativeLibrary} object for each, since it caches them by load options,
 * but both open the same file, so there is exactly one loaded copy of
 * {@code tempo_core}.
 *
 * <p>a by-value struct argument is written from a caller-owned Java object, so
 * a caller that keeps one per handle sends it without allocating. The per-tick
 * callers also turn the object's auto-write off and put the values in its memory
 * themselves, skipping JNA's reflective, boxed copy of the fields. A by-value
 * struct return is a fresh {@code Structure} from JNA on every call, so nothing
 * here returns one: per-tick results use caller-owned native storage or
 * primitive arrays.
 */
public final class TempoNativeFast {

    static {
        // through NativeLoader, not NativeLibrary.getInstance directly: this
        // class is reachable before anything touches TempoNative.INSTANCE, so
        // it has to apply the same search order (packaged native ahead of the
        // system loader) and give the same failure message.
        Native.register(TempoNativeFast.class, NativeLoader.nativeLibrary());
    }

    private TempoNativeFast() {}

    /**
     * force class initialization (and thus {@code Native.register}) now.
     * Registration costs 10-20 ms once per JVM; called at runtime
     * construction it lands in disabled-time warmup instead of inflating the
     * first enabled control tick.
     */
    public static void ensureRegistered() {
        // the static initializer ran when this method was invoked.
    }

    public static native int tempo_auto_tick(
        Pointer autoPtr, double xM, double yM, double headingRad, double nowS,
        byte until, long whenBits, long aimWhenBits,
        double[] aimSupplied, int aimSuppliedLen,
        double[] outSpeeds3, int[] outFired, int firedCap);

    public static native int tempo_auto_tick_status(
        Pointer autoPtr, double xM, double yM, double headingRad, double nowS,
        byte until, long whenBits, long aimWhenBits,
        double[] aimSupplied, int aimSuppliedLen,
        double[] outSpeeds3, int[] outFired, int firedCap,
        double[] outStatus, int statusCap);

    public static native int tempo_auto_status(
        Pointer autoPtr, double nowS, double[] out, int cap);

    /** Caller-owned native storage retains tick outputs without JNI array copies. */
    public static native int tempo_auto_tick_status(
        Pointer autoPtr, double xM, double yM, double headingRad, double nowS,
        byte until, long whenBits, long aimWhenBits,
        double[] aimSupplied, int aimSuppliedLen,
        Pointer outSpeeds3, Pointer outFired, int firedCap,
        Pointer outStatus, int statusCap);

    public static native int tempo_auto_tick(
        Pointer autoPtr, double xM, double yM, double headingRad, double nowS,
        byte until, long whenBits, long aimWhenBits,
        double[] aimSupplied, int aimSuppliedLen,
        Pointer outSpeeds3, Pointer outFired, int firedCap);

    public static native int tempo_auto_status(
        Pointer autoPtr, double nowS, Pointer out, int cap);

    public static native int tempo_auto_drain_fired(
        Pointer autoPtr, Pointer outFired, int firedCap);

    public static native int tempo_auto_warm_progress_v1(Pointer autoPtr, int[] out2);

    /**
     * {@code tempo_auto_warm} for a disabled robot that reports the pose given, in the frame
     * the tick takes, at {@code nowS}: bit 1 as {@code tempo_auto_warm} returns, bit 2 where
     * the call asked for a plan of the first leg from that pose, bit 4 where nothing is left
     * to plan for a robot that stays there; -1 with the error slot set.
     */
    public static native int tempo_auto_warm_from_v1(
        Pointer autoPtr, double xM, double yM, double headingRad, double nowS);

    public static native int tempo_auto_first_plan_source_v1(Pointer autoPtr);

    public static native int tempo_auto_log_v1(
        Pointer autoPtr, double nowS, double[] outFrame, int frameCap,
        double[] outEvents, int eventCap, byte[] outText, int textCap);

    public static native int tempo_auto_log_v1(
        Pointer autoPtr, double nowS, Pointer outFrame, int frameCap,
        Pointer outEvents, int eventCap, Pointer outText, int textCap);

    public static native int tempo_auto_phase(Pointer autoPtr);

    public static native int tempo_auto_current_segment(Pointer autoPtr);

    public static native byte tempo_auto_is_complete(Pointer autoPtr);

    public static native void tempo_auto_notify_blocking_done(Pointer autoPtr, double nowS);

    public static native void tempo_auto_notify_arrived(Pointer autoPtr, double nowS);

    public static native void tempo_auto_notify_handoff_done(Pointer autoPtr, double nowS);

    public static native int tempo_auto_set_measured_motion_v1(Pointer autoPtr, double vxMps,
        double vyMps, double omegaRadS);

    public static native int tempo_auto_record_output_v1(Pointer autoPtr, double nowS, double vxMps,
        double vyMps, double omegaRadS);

    public static native void tempo_auto_notify_handoff_refused(Pointer autoPtr, double nowS);

    public static native byte tempo_auto_wedged(Pointer autoPtr);

    public static native byte tempo_auto_expected_pose(Pointer autoPtr, double nowS, double[] out3);

    public static native int tempo_auto_planned_poses(Pointer autoPtr, int maxCount, double[] out);

    public static native byte tempo_auto_progress(Pointer autoPtr, double nowS, double[] out3);

    public static native byte tempo_auto_current_target(Pointer autoPtr, double[] out2);

    public static native byte tempo_auto_current_target_heading(Pointer autoPtr, double[] out1);

    public static native byte tempo_auto_runtime_start_pose(Pointer autoPtr, double[] out3);

    public static native void tempo_auto_replan_stats(
        Pointer autoPtr,
        java.nio.IntBuffer outCompleted,
        java.nio.DoubleBuffer outLastReplanS,
        java.nio.ByteBuffer outFailed);

    public static native int tempo_auto_skipped_segments(Pointer autoPtr, int[] out, int cap);

    public static native int tempo_auto_missed_segments(Pointer autoPtr, int[] out, int cap);

    public static native int tempo_auto_failed_segments_v1(Pointer autoPtr, int[] out, int cap);

    public static native double tempo_auto_segment_elapsed(Pointer autoPtr, double nowS);

    public static native byte tempo_auto_target_state(Pointer autoPtr, double nowS, double[] out5);
    public static native int tempo_auto_control_reference(Pointer autoPtr, double nowS, double[] out7);
    public static native int tempo_replanner_control_reference(Pointer ptr, double nowS, double[] out7);

    public static native int tempo_auto_drain_fired(Pointer autoPtr, int[] outFired, int firedCap);

    public static native void tempo_auto_notify_failed(Pointer autoPtr, double nowS);

    public static native int tempo_auto_planned_poses_ahead(
        Pointer autoPtr, int countPerUnit, double[] out, int maxTotal);

    // the standalone replanner's per-tick calls, on every loop it drives. The pose crosses by
    // value from a buffer the replanner owns, with the same NaN-as-no-override convention as the
    // by-value calls on TempoNative; the command comes back as [vx_mps, vy_mps, omega_rad_ps] in
    // outSpeeds3. Both return 0 on success and -1 with tempo_last_error set and outSpeeds3
    // zeroed on failure, and a failed call leaves the replanner where it was.

    public static native int tempo_replanner_tick_into(
        Pointer replannerPtr, CPose2d.ByValue pose, double nowS, double headingOverrideRad,
        double[] outSpeeds3);

    public static native int tempo_replanner_compute_into(
        Pointer replannerPtr, CPose2d.ByValue pose, double nowS, double headingOverrideRad,
        double[] outSpeeds3);

    public static native byte tempo_replanner_target_state(
        Pointer replannerPtr, double nowS, Pointer outTargetState);

    public static native byte tempo_replanner_is_complete(Pointer replannerPtr, double nowS);

    public static native byte tempo_replanner_is_stalled(Pointer replannerPtr);

    public static native byte tempo_replanner_crossings_traversed(Pointer replannerPtr);

    public static native int tempo_replanner_vias_passed(Pointer replannerPtr, double nowS);

    /** a SimRun loop period; the command crosses as three doubles, the state in out8. */
    public static native byte tempo_sim_physics_step(
        Pointer simPtr, double vxMps, double vyMps, double omegaRadPs, double[] out8);

    /** Whether the point is inside the named region. Takes caller-owned id bytes. */
    public static native byte tempo_pack_point_in_zone(
        Pointer pack, CPoint2d.ByValue point, byte[] idBytes, int idLen);

    public static native byte tempo_pack_point_in_obstacle(
        Pointer pack, CPoint2d.ByValue point, byte alliance);

    /**
     * The fraction of the replanner's drive covered along its planned path, NaN on
     * error with the reason in {@code tempo_last_error}.
     */
    public static native double tempo_replanner_leg_distance_fraction_v1(
        Pointer replannerPtr, double xM, double yM, double nowS);

    /**
     * a mecanum replanner's bound on a host-evaluated aim's turn over the loop starting
     * at {@code nowS}: [rate rad/s, acceleration rad/s^2] in {@code out2} and 1, or 0
     * for a replanner without mecanum limits.
     */
    public static native byte tempo_replanner_aim_turn_limit_v1(
        Pointer replannerPtr, double nowS, double[] out2);

    /** Angular rate of the active plan at the follower clock. */
    public static native double tempo_replanner_target_angular_velocity_v1(Pointer replannerPtr, double nowS);

    /** one aim step under a turn limit: [heading rad, rate rad/s] in {@code out2}. */
    public static native byte tempo_aim_limited_step_v1(
        double fromRad, double targetRad, double lastRateRadS, double dtS,
        double rateRadS, double accelerationRadS2, double[] out2);

    /** Euclidean tracking error in meters, -1.0 on error. Takes the tick's own pose. */
    public static native double tempo_replanner_tracking_error(
        Pointer replannerPtr, CPose2d.ByValue pose, double nowS);

    /** {@code atan2(y, x)}, correctly rounded; host-evaluated aims resolve through it every tick. */
    public static native double tempo_math_atan2_v1(double y, double x);

    /** {@code sqrt(x^2 + y^2)}, correctly rounded; arrival checks resolve through it every tick. */
    public static native double tempo_math_hypot_v1(double x, double y);
}
