package com.tempo;

import com.sun.jna.Native;
import com.sun.jna.NativeLibrary;
import com.sun.jna.Structure;
import com.tempo.internal.CRobotSpeeds;
import com.tempo.internal.CCrossing;
import com.tempo.internal.CFollowerGains;
import com.tempo.internal.CPoint2d;
import com.tempo.internal.CPose2d;
import com.tempo.internal.CReplanSettings;
import com.tempo.internal.CReplannerConfig;
import com.tempo.internal.CRobotExtension;
import com.tempo.internal.CRotationKeyframe;
import com.tempo.internal.CTargetState;
import com.tempo.internal.CTrajectoryConstraints;
import com.tempo.internal.TempoNative;

import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;

import java.lang.reflect.Method;
import java.util.Arrays;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * FFI struct-layout parity pins.
 *
 * <p>JNA {@link Structure} sizes are checked at runtime against the byte counts
 * pinned by C++ {@code static_assert}s in {@code cpp/include/tempo/detail/Native.h}.
 * Field order must match the {@code #[repr(C)]} layouts in {@code rust/core/src/ffi.rs}.
 * layout drift can compile successfully while corrupting trajectory inputs.
 *
 * <p>{@code CExtraRect} (32 bytes) and {@code CExtraCircle} (24 bytes) have no typed
 * {@link Structure} twin in Java; the manual-offset fill site in
 * {@code Replanner.java} carries the disposition.
 */
class FfiLayoutParityTest {

    @Test
    void replannerOutPointerTwinsAreExported() {
        NativeLibrary library = NativeLibrary.getInstance("tempo_core");
        assertNotNull(library.getFunction("tempo_replanner_tick"));
        assertNotNull(library.getFunction("tempo_replanner_tick_into"));
        assertNotNull(library.getFunction("tempo_replanner_compute"));
        assertNotNull(library.getFunction("tempo_replanner_compute_into"));
    }

    @Test
    void cPose2dSizeMatchesNativeHeader() {
        assertEquals(24, new CPose2d().size());
    }

    @Test
    void cPoint2dSizeMatchesNativeHeader() {
        assertEquals(16, new CPoint2d().size());
    }

    @Test
    void cRobotSpeedsSizeMatchesNativeHeader() {
        assertEquals(24, new CRobotSpeeds().size());
    }

    @Test
    void cTrajectoryConstraintsSizeMatchesNativeHeader() {
        assertEquals(48, new CTrajectoryConstraints().size());
    }

    @Test
    void cFollowerGainsSizeMatchesNativeHeader() {
        assertEquals(48, new CFollowerGains().size());
    }

    @Test
    void cReplanSettingsSizeMatchesNativeHeader() {
        assertEquals(40, new CReplanSettings().size());
    }

    @Test
    void cRotationKeyframeSizeMatchesNativeHeader() {
        assertEquals(24, new CRotationKeyframe().size());
    }

    @Test
    void cRobotExtensionSizeMatchesNativeHeader() {
        assertEquals(32, new CRobotExtension().size());
    }

    @Test
    void cCrossingSizeMatchesNativeHeader() {
        assertEquals(16, new CCrossing().size());
    }

    @Test
    void cTargetStateSizeMatchesNativeHeader() {
        assertEquals(48, new CTargetState().size());
    }

    // 64-bit total-size pin: CReplannerConfig
    //
    // CReplannerConfig holds pointers, so its size is pointer-width-dependent and
    // Native.h's platform-independent static_assert block above omits it. A
    // field-name-order pin alone leaves a field-type mistake undetected: declaring
    // footprint_vertex_count as long instead of int keeps the name list identical
    // while shifting every subsequent field's offset. The 432-byte 64-bit count comes
    // from the Rust-side layout test (rust/core/src/ffi.rs, layout_tests), which
    // all four languages cite; Native.h and the Python suite carry the same 64-bit pin.

    @Test
    void cReplannerConfigSizeMatchesRustOn64BitTargets() {
        Assumptions.assumeTrue(
            Native.POINTER_SIZE == 8,
            "CReplannerConfig total-size pin applies to 64-bit targets only (pointer fields)");
        assertEquals(432, new CReplannerConfig().size());
    }

    // Field-order pin: CReplannerConfig against the Rust field order

    /**
     * the full Rust field order for {@code CReplannerConfig}
     * ({@code #[repr(C)] struct CReplannerConfig} in ffi.rs), matching the C header
     * (cpp/src/Native.h)
     * and the Python ctypes mirror (python/tempo/_structs.py) field for field. Java's
     * JNA field order is pinned against this list; JNA derives struct offsets from
     * declared field order, so a reordering misaligns every field after the swap.
     */
    private static final List<String> RUST_REPLANNER_CONFIG_FIELD_ORDER = Arrays.asList(
        "pack", "alliance", "robot_radius_m", "footprint_vertices_ptr",
        "footprint_vertex_count", "extension", "constraints", "gains",
        "start_heading_rad", "face_travel", "rotation_keyframes_ptr",
        "rotation_keyframe_count", "end_position", "settings", "start_pose",
        "start_time_s", "avoid_zone_mask", "extra_rects_ptr", "extra_rect_count",
        "extra_circles_ptr", "extra_circle_count", "keep_in_rects_ptr",
        "keep_in_rect_count", "keep_in_circles_ptr", "keep_in_circle_count",
        "cross_order_ptr", "cross_order_count", "terrain_cross_speed_ptr",
        "terrain_cross_speed_count", "follower_kind", "lookahead_m", "track_m",
        "curve_mode", "max_angular_velocity_rad_s", "follower_latency_s");

    @Test
    void cReplannerConfigFieldOrderMatchesRust() throws Exception {
        assertEquals(RUST_REPLANNER_CONFIG_FIELD_ORDER, getFieldOrder(new CReplannerConfig()));
    }

    // Annotation-vs-getFieldOrder textual equality (redundant-declaration drift)
    //
    // some C* Structure twins in java/src/main/java/com/tempo/internal/ declare their
    // field order twice: on the class-level @Structure.FieldOrder annotation, and
    // again on an overridden getFieldOrder() method. JNA reads whichever the subclass
    // overrides at runtime, so where both exist the annotation carries no effect of
    // its own. Once the two drift, an edit that keeps only the annotation (dropping
    // the override as redundant) drops or reorders fields.

    @Test
    void everyTwinThatDeclaresItsFieldOrderTwiceDeclaresItTheSameWay() throws Exception {
        List<Class<? extends Structure>> twins = internalStructures();
        assertTrue(twins.size() >= 15,
            "the walk must reach the binding package, found " + twins.size() + " twins");
        List<Class<? extends Structure>> checked = new java.util.ArrayList<>();
        for (Class<? extends Structure> twin : twins) {
            if (declaresGetFieldOrder(twin) == null
                || twin.getAnnotation(Structure.FieldOrder.class) == null) {
                continue;
            }
            checked.add(twin);
            assertEquals(
                fieldOrderAnnotation(twin),
                getFieldOrder(twin.getDeclaredConstructor().newInstance()),
                twin.getName() + " declares its field order on @Structure.FieldOrder and "
                    + "again on getFieldOrder(); the two have drifted");
        }
        assertFalse(checked.isEmpty(), "no twin carries both declarations");
    }

    /** The overriding method, or null when the twin defines field order only by annotation. */
    private static Method declaresGetFieldOrder(Class<?> twin) {
        try {
            return twin.getDeclaredMethod("getFieldOrder");
        } catch (NoSuchMethodException absent) {
            return null;
        }
    }

    /**
     * every {@link Structure} the binding package compiles to, read off the classpath so
     * a twin added later is covered without being listed here.
     */
    @SuppressWarnings("unchecked")
    private static List<Class<? extends Structure>> internalStructures() throws Exception {
        String packagePath = "com/tempo/internal";
        ClassLoader loader = FfiLayoutParityTest.class.getClassLoader();
        List<String> names = new java.util.ArrayList<>();
        // the package has classes in both source sets, so every classpath root that
        // carries it contributes; getResource alone answers with the first one.
        for (java.net.URL root : java.util.Collections.list(loader.getResources(packagePath))) {
            java.io.File directory = new java.io.File(root.toURI());
            java.io.File[] files = directory.listFiles((unused, name) -> name.endsWith(".class"));
            if (files == null) {
                continue;
            }
            for (java.io.File file : files) {
                names.add(packagePath.replace('/', '.') + '.'
                    + file.getName().substring(0, file.getName().length() - ".class".length()));
            }
        }
        java.util.Collections.sort(names);
        List<Class<? extends Structure>> found = new java.util.ArrayList<>();
        for (String name : names) {
            Class<?> loaded = Class.forName(name, false, loader);
            if (Structure.class.isAssignableFrom(loaded)
                    && !java.lang.reflect.Modifier.isAbstract(loaded.getModifiers())) {
                found.add((Class<? extends Structure>) loaded);
            }
        }
        assertFalse(found.isEmpty(), "no Structure twins found under " + packagePath);
        return found;
    }

    // Reflection helpers

    /**
     * reads the field order off a Structure's protected, overridden getFieldOrder()
     * method through reflection: the list JNA computes field offsets from at runtime.
     */
    @SuppressWarnings("unchecked")
    private static List<String> getFieldOrder(Structure s) throws Exception {
        Method m = Structure.class.getDeclaredMethod("getFieldOrder");
        m.setAccessible(true);
        return (List<String>) m.invoke(s);
    }

    /** reads the class-level {@code @Structure.FieldOrder} annotation's declared list. */
    private static List<String> fieldOrderAnnotation(Class<? extends Structure> clazz) {
        Structure.FieldOrder ann = clazz.getAnnotation(Structure.FieldOrder.class);
        assertNotNull(ann, clazz.getSimpleName() + " must carry @Structure.FieldOrder");
        return Arrays.asList(ann.value());
    }
}
