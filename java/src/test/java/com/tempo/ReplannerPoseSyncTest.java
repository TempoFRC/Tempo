package com.tempo;

import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import com.sun.jna.Pointer;
import com.tempo.internal.CPose2d;
import com.tempo.internal.CReplannerConfig;
import com.tempo.internal.HeadingSpec;
import com.tempo.internal.TempoNative;
import com.tempo.internal.TempoNativeFast;
import java.lang.reflect.Constructor;
import java.lang.reflect.Field;
import java.nio.charset.StandardCharsets;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class ReplannerPoseSyncTest {
    private static final String PACK = """
        [meta]
        name = "PoseSync"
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
    void changingTickPoseMatchesExplicitNativeInput() throws Exception {
        compare(false);
    }

    @Test
    void changingHookedComputePoseMatchesExplicitNativeInput() throws Exception {
        compare(true);
    }

    private static void compare(boolean hooked) throws Exception {
        TempoNativeFast.ensureRegistered();
        byte[] bytes = PACK.getBytes(StandardCharsets.UTF_8);
        Pointer pack = TempoNative.INSTANCE.tempo_load_pack(bytes, bytes.length);
        assertNotNull(pack);
        Pointer reference = null;
        Pointer unownedHandle = null;
        Replanner wrapper = null;
        try {
            CReplannerConfig config = new CReplannerConfig();
            config.pack = pack;
            config.robot_radius_m = 0.3;
            config.constraints.max_velocity_mps = 5.0;
            config.constraints.max_acceleration_mps2 = 6.0;
            config.constraints.max_centripetal_mps2 = 8.1;
            config.gains.kp_xy = 3.0;
            config.gains.kp_theta = 4.0;
            config.start_pose.x_m = 2.0;
            config.start_pose.y_m = 4.0;
            config.start_pose.heading_rad = 0.37;
            config.start_heading_rad = 0.37;
            config.end_position.x_m = 7.0;
            config.end_position.y_m = 4.0;
            config.settings.enabled = 0;
            config.track_m = 0.6;
            config.write();
            reference = TempoNative.INSTANCE.tempo_replanner_new(config.getPointer());
            assertNotNull(reference, TempoNative.INSTANCE.tempo_last_error());
            unownedHandle = TempoNative.INSTANCE.tempo_replanner_new(config.getPointer());
            assertNotNull(unownedHandle, TempoNative.INSTANCE.tempo_last_error());
            Constructor<Replanner> constructor = Replanner.class.getDeclaredConstructor(
                Pointer.class, HeadingSpec.class, Control.class);
            constructor.setAccessible(true);
            wrapper = constructor.newInstance(unownedHandle, HeadingSpec.hold(0.37),
                hooked ? Control.custom(context -> context.suggested()) : Control.standard());
            unownedHandle = null;
            Field slot = Replanner.class.getDeclaredField("tickPose");
            slot.setAccessible(true);
            CPose2d.ByValue tickPose = (CPose2d.ByValue) slot.get(wrapper);
            // the tick puts the pose into this struct's memory itself. JNA's reflective write
            // stays off: it would copy the struct's Java fields, never set, over that pose.
            assertFalse(tickPose.getAutoWrite());
            CPose2d.ByValue expectedPose = new CPose2d.ByValue();
            double[] expected = new double[3];
            for (int i = 0; i < 24; i++) {
                CorePose pose = new CorePose(2.0 + i * 0.02, 4.0 + (i % 3) * 0.03,
                    i == 0 ? -0.0 : 0.37 - i * 0.01);
                double time = 0.02 * i;
                expectedPose.x_m = pose.xM();
                expectedPose.y_m = pose.yM();
                expectedPose.heading_rad = pose.headingRad();
                expectedPose.write();
                int result = hooked
                    ? TempoNativeFast.tempo_replanner_compute_into(reference, expectedPose, time, Double.NaN, expected)
                    : TempoNativeFast.tempo_replanner_tick_into(reference, expectedPose, time, Double.NaN, expected);
                assertEquals(0, result);
                CoreSpeeds actual = hooked ? wrapper.tickHooked(pose, time, time) : wrapper.tick(pose, time);
                Pointer sent = tickPose.getPointer();
                assertEquals(Double.doubleToRawLongBits(pose.xM()), Double.doubleToRawLongBits(sent.getDouble(0)));
                assertEquals(Double.doubleToRawLongBits(pose.yM()), Double.doubleToRawLongBits(sent.getDouble(8)));
                assertEquals(Double.doubleToRawLongBits(pose.headingRad()), Double.doubleToRawLongBits(sent.getDouble(16)));
                assertEquals(Double.doubleToRawLongBits(expected[0]), Double.doubleToRawLongBits(actual.vxMps()));
                assertEquals(Double.doubleToRawLongBits(expected[1]), Double.doubleToRawLongBits(actual.vyMps()));
                assertEquals(Double.doubleToRawLongBits(expected[2]), Double.doubleToRawLongBits(actual.omegaRadPs()));
            }
            Replanner owner = wrapper;
            Field output = Replanner.class.getDeclaredField("tickSpeeds");
            output.setAccessible(true);
            Object savedOutput = output.get(wrapper);
            output.set(wrapper, null);
            CorePose nextPose = new CorePose(2.5, 4.1, -0.2);
            try {
                TempoException failure = assertThrows(TempoException.class, () -> {
                    if (hooked) owner.tickHooked(nextPose, 0.5, 0.5);
                    else owner.tick(nextPose, 0.5);
                });
                assertTrue(failure.getMessage().contains("out_speeds is null"));
            } finally {
                output.set(wrapper, savedOutput);
            }
            expectedPose.x_m = nextPose.xM();
            expectedPose.y_m = nextPose.yM();
            expectedPose.heading_rad = nextPose.headingRad();
            expectedPose.write();
            assertEquals(0, hooked
                ? TempoNativeFast.tempo_replanner_compute_into(reference, expectedPose, 0.5, Double.NaN, expected)
                : TempoNativeFast.tempo_replanner_tick_into(reference, expectedPose, 0.5, Double.NaN, expected));
            CoreSpeeds recovered = hooked ? wrapper.tickHooked(nextPose, 0.5, 0.5) : wrapper.tick(nextPose, 0.5);
            assertEquals(Double.doubleToRawLongBits(expected[0]), Double.doubleToRawLongBits(recovered.vxMps()));
            assertEquals(Double.doubleToRawLongBits(expected[1]), Double.doubleToRawLongBits(recovered.vyMps()));
            assertEquals(Double.doubleToRawLongBits(expected[2]), Double.doubleToRawLongBits(recovered.omegaRadPs()));
            java.lang.ref.Reference.reachabilityFence(config);
        } finally {
            if (wrapper != null) wrapper.close();
            if (unownedHandle != null) TempoNative.INSTANCE.tempo_replanner_free(unownedHandle);
            if (reference != null) TempoNative.INSTANCE.tempo_replanner_free(reference);
            TempoNative.INSTANCE.tempo_free_pack(pack);
        }
    }
}
