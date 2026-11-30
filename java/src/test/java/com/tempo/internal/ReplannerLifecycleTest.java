package com.tempo.internal;

import com.sun.jna.Pointer;
import com.tempo.Alliance;
import org.junit.jupiter.api.Test;

import java.nio.charset.StandardCharsets;

import static org.junit.jupiter.api.Assertions.*;

/**
 * End-to-end integration test exercising the full C ABI: load a pack, build
 * a replanner with a populated {@link CReplannerConfig}, tick it, and
 * verify the returned {@link CRobotSpeeds} is finite and sensible.
 *
 * <p>the call chain covers struct-by-value, struct-by-pointer and
 * embedded-struct marshaling in one pass, so a layout or calling-convention
 * mismatch in any of the three surfaces here.
 */
class ReplannerLifecycleTest {

    private static final String MINIMAL_PACK = """
        [meta]
        name = "Test"
        year = 2026
        schemaVersion = 1
        tempoVersion = "^1.0"

        [field]
        lengthM = 20.0
        widthM = 20.0
        origin = "alwaysBlue"

        [mirroring.alliance]
        strategy = "centerRotate"
        fieldCenterM = [10.0, 10.0]

        [mirroring.naming]
        allianceSwaps = []
        symmetrySwaps = []
        """;

    @Test
    void fullLifecycleWorks() {
        NativeLoader.ensureLoaded();

        byte[] tomlBytes = MINIMAL_PACK.getBytes(StandardCharsets.UTF_8);
        Pointer pack = TempoNative.INSTANCE.tempo_load_pack(tomlBytes, tomlBytes.length);
        assertNotNull(pack, "pack should load");

        try {
            // build a config struct in Java memory, then ask Rust to read it.
            CReplannerConfig config = new CReplannerConfig();
            config.pack = pack;
            config.alliance = Alliance.NEUTRAL.code();
            config.robot_radius_m = 0.4;

            config.constraints.max_velocity_mps = 5.0;
            config.constraints.max_acceleration_mps2 = 2.0;
            config.constraints.max_centripetal_mps2 = 7.0;
            config.constraints.start_velocity_mps = 0.0;
            config.constraints.end_velocity_mps = 0.0;

            config.gains.kp_xy = 3.0;
            config.gains.ki_xy = 0.0;
            config.gains.kd_xy = 0.1;
            config.gains.kp_theta = 4.0;
            config.gains.ki_theta = 0.0;
            config.gains.kd_theta = 0.1;

            config.start_heading_rad = 0.0; // hold heading
            config.face_travel = 0;

            config.end_position.x_m = 10.0;
            config.end_position.y_m = 5.0;

            config.settings.enabled = 1;
            config.settings.tracking_error_threshold_m = 0.25;
            config.settings.min_interval_s = 0.1;
            config.settings.blend_duration_s = 0.25;

            config.start_pose.x_m = 2.0;
            config.start_pose.y_m = 5.0;
            config.start_pose.heading_rad = 0.0;

            config.start_time_s = 0.0;

            // Sync Java-side field values to the native struct memory.
            // without this call, Rust would read whatever was in native
            // memory when the Structure was allocated (garbage).
            config.write();

            Pointer replanner = TempoNative.INSTANCE.tempo_replanner_new(config.getPointer());

            if (replanner == null) {
                fail("replanner_new returned null: " + TempoNative.INSTANCE.tempo_last_error());
            }

            try {
                // the pose reported to Rust (robot at start).
                CPose2d.ByValue pose = new CPose2d.ByValue(2.0, 5.0, 0.0);

                // tick at t=0: should return near-zero speeds since robot
                // matches start pose exactly. Pass NaN as heading override
                // (no override; use stored mode).
                CRobotSpeeds.ByValue cmd = TempoNative.INSTANCE.tempo_replanner_tick(
                    replanner, pose, 0.0, Double.NaN);

                assertNotNull(cmd, "tick should return a non-null struct");
                assertTrue(Double.isFinite(cmd.vx_mps), "vx should be finite");
                assertTrue(Double.isFinite(cmd.vy_mps), "vy should be finite");
                assertTrue(Double.isFinite(cmd.omega_rad_ps), "omega should be finite");

                // at t=0 with zero start velocity, commanded speeds should be
                // roughly zero (within a small PID error tolerance).
                assertTrue(Math.abs(cmd.vx_mps) < 0.5,
                    "vx at t=0 should be near zero, got " + cmd.vx_mps);
                assertTrue(Math.abs(cmd.vy_mps) < 0.5,
                    "vy at t=0 should be near zero, got " + cmd.vy_mps);

                // is_complete should be false at t=0 for any non-trivial path.
                byte complete = TempoNative.INSTANCE.tempo_replanner_is_complete(replanner, 0.0);
                assertEquals(0, complete, "should not be complete at t=0");

                // completion is arrival-gated: parked at the start, an elapsed
                // clock alone is not completion.
                byte completeParked = TempoNative.INSTANCE.tempo_replanner_is_complete(replanner, 1000.0);
                assertEquals(0, completeParked, "parked at start must never complete");
                // tracking_error at start pose should be ~0.
                double error = TempoNative.INSTANCE.tempo_replanner_tracking_error(
                    replanner, pose, 0.0);
                assertTrue(error < 0.01,
                    "tracking error at start pose should be ~0, got " + error);

                // Offset 0.3 m along the +X path and 0.4 m across it. The replan
                // trigger is the CROSS-track distance, so the along-track 0.3 m is
                // ignored and only the 0.4 m perpendicular offset is reported.
                CPose2d.ByValue offsetPose = new CPose2d.ByValue(2.3, 5.4, 0.0);
                double offsetError = TempoNative.INSTANCE.tempo_replanner_tracking_error(
                    replanner, offsetPose, 0.0);
                assertEquals(0.4, offsetError, 0.01,
                    "cross-track of a (0.3 along, 0.4 across) offset should be 0.4m, got "
                        + offsetError);

                // kept last: this tick fires a temporal-drift replan from the
                // end pose, which re-anchors the route and invalidates the
                // start-pose error assertions above. Ticked at the target with
                // the clock elapsed -> complete.
                CPose2d.ByValue atEnd = new CPose2d.ByValue(10.0, 5.0, 0.0);
                TempoNative.INSTANCE.tempo_replanner_tick(replanner, atEnd, 0.1, Double.NaN);
                byte completeLater = TempoNative.INSTANCE.tempo_replanner_is_complete(replanner, 1000.0);
                assertEquals(1, completeLater, "should be complete after a long time");
            } finally {
                TempoNative.INSTANCE.tempo_replanner_free(replanner);
            }
        } finally {
            TempoNative.INSTANCE.tempo_free_pack(pack);
        }
    }

    @Test
    void replannerNewWithNullPackReturnsNull() {
        NativeLoader.ensureLoaded();

        CReplannerConfig config = new CReplannerConfig();
        config.pack = Pointer.NULL;
        config.alliance = Alliance.NEUTRAL.code();
        config.robot_radius_m = 0.4;
        config.constraints.max_velocity_mps = 5.0;
        config.constraints.max_acceleration_mps2 = 2.0;
        config.constraints.max_centripetal_mps2 = 7.0;
        config.gains.kp_xy = 3.0;
        config.start_heading_rad = 0.0;
        config.end_position.x_m = 1.0;
        config.end_position.y_m = 1.0;
        config.settings.enabled = 1;
        config.settings.tracking_error_threshold_m = 0.25;
        config.settings.min_interval_s = 0.1;
        config.settings.blend_duration_s = 0.25;
        config.write();

        Pointer result = TempoNative.INSTANCE.tempo_replanner_new(config.getPointer());
        assertNull(result, "replanner_new with null pack should return null");

        String err = TempoNative.INSTANCE.tempo_last_error();
        assertNotNull(err);
    }
}
