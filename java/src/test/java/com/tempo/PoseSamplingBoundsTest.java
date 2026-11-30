package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;

import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertThrows;

import com.sun.jna.Pointer;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.HeadingSpec;
import com.tempo.internal.Point2d;
import com.tempo.internal.TempoNative;
import com.tempo.internal.TempoNativeFast;
import java.io.IOException;
import java.net.URL;
import java.net.URLClassLoader;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import javax.tools.ToolProvider;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

class PoseSamplingBoundsTest {
    private static final int CAP = 65_536;
    private static final String PACK = """
        [meta]
        name = "Sampling"
        year = 2026
        version = 1
        [field]
        lengthM = 20.0
        widthM = 20.0
        origin = "alwaysBlue"
        symmetry = "none"
        """;

    @Test
    void extremeCountsAdvertiseOnlyAllocatedCapacity(@TempDir Path directory) throws Exception {
        Path capture = directory.resolve("SampleCapture.java");
        Path replanner = directory.resolve("TempoNative.java");
        Path auto = directory.resolve("TempoNativeFast.java");
        Files.writeString(capture, """
            package com.tempo.internal;
            public class SampleCapture {
                public static int count;
                public static int capacity;
                public static int sample(int requested, double[] output) {
                    count = requested;
                    capacity = output.length;
                    return 0;
                }
            }
            """);
        Files.writeString(replanner, """
            package com.tempo.internal;
            import com.sun.jna.Pointer;
            public interface TempoNative {
                TempoNative INSTANCE = (handle, count, output) -> SampleCapture.sample(count, output);
                int tempo_replanner_planned_poses(Pointer handle, int count, double[] output);
            }
            """);
        Files.writeString(auto, """
            package com.tempo.internal;
            import com.sun.jna.Pointer;
            public class TempoNativeFast {
                public static int tempo_auto_planned_poses(Pointer handle, int count, double[] output) {
                    return SampleCapture.sample(count, output);
                }
            }
            """);
        var compiler = ToolProvider.getSystemJavaCompiler();
        assertNotNull(compiler);
        String jna = Path.of(Pointer.class.getProtectionDomain().getCodeSource()
            .getLocation().toURI()).toString();
        assertEquals(0, compiler.run(null, null, null, "-classpath", jna,
            "-d", directory.toString(), capture.toString(), replanner.toString(), auto.toString()));
        // isolated boundary stubs return no samples and never call the native library.
        try (var loader = new SamplingLoader(directory.toUri().toURL())) {
            Class<?> captureType = loader.loadClass("com.tempo.internal.SampleCapture");
            Class<?> layoutType = loader.loadClass("com.tempo.TreeSlots$Layout");
            var layoutConstructor = layoutType.getDeclaredConstructor(List.class);
            layoutConstructor.setAccessible(true);
            Object layout = layoutConstructor.newInstance(List.of());
            for (String name : List.of("Replanner", "NativeAutoRuntime")) {
                Class<?> type = loader.loadClass("com.tempo." + name);
                boolean standalone = name.equals("Replanner");
                var constructor = standalone
                    ? type.getDeclaredConstructor(Pointer.class, HeadingSpec.class, Control.class)
                    : type.getDeclaredConstructor(Pointer.class, List.class, layoutType);
                constructor.setAccessible(true);
                Object sampler = standalone
                    ? constructor.newInstance(new Pointer(1), null, null)
                    : constructor.newInstance(new Pointer(1), List.of(), layout);
                var sample = type.getDeclaredMethod(standalone ? "corePlannedPoses" : "plannedPoses", int.class);
                sample.setAccessible(true);
                for (int count : new int[] {Integer.MIN_VALUE, -1, 0, 1, 2, 50, 250,
                        CAP, CAP + 1, 1_000_000, 1_431_655_766, Integer.MAX_VALUE}) {
                    int requested = Math.max(standalone ? 2 : 0, Math.min(CAP, count));
                    assertEquals(0, ((CorePose[]) sample.invoke(sampler, count)).length);
                    assertEquals(requested, captureType.getField("count").getInt(null), name);
                    assertEquals(3 * Math.max(1, requested),
                        captureType.getField("capacity").getInt(null), name);
                }
            }
        }
    }

    @Test
    void standaloneSamplesMatchNativeAndOwnTheirResults(@TempDir Path directory) throws Exception {
        configure(directory);
        try (Replanner replanner = Replanner.build(Tempo.pack(), Tempo.config(), Alliance.NEUTRAL,
                HeadingSpec.hold(0.3), new CorePose(2.0, 5.0, 0.3), new Point2d(10.0, 7.0), 0.0)) {
            var field = Replanner.class.getDeclaredField("handle");
            field.setAccessible(true);
            Pointer handle = (Pointer) field.get(replanner);
            CorePose[] first = replanner.corePlannedPoses(50);
            CorePose[] snapshot = first.clone();
            for (int count : new int[] {-1, 0, 1, 2, 50, 250, CAP, CAP + 1}) {
                int requested = Math.max(2, Math.min(CAP, count));
                double[] expected = new double[3 * requested];
                int actual = TempoNative.INSTANCE.tempo_replanner_planned_poses(handle, requested, expected);
                CorePose[] poses = replanner.corePlannedPoses(count);
                assertEquals(requested, actual);
                assertNativePoses(expected, actual, poses);
                assertNotSame(first, poses);
                poses[0] = CorePose.ORIGIN;
                assertArrayEquals(snapshot, first);
            }
            replanner.close();
            assertThrows(IllegalStateException.class, () -> replanner.plannedPoses(CAP + 1));
            assertArrayEquals(snapshot, first);
        } finally {
            Tempo.resetForTesting();
        }
    }

    @Test
    void autoSamplesMatchNativeAndOwnTheirResults(@TempDir Path directory) throws Exception {
        configure(directory);
        try (TempoAuto auto = Composer.startAt(wpiPose(2.0, 5.0, 0.3))
                .originAlliance(Alliance.NEUTRAL).to(new Point2d(10.0, 7.0)).build()) {
            assertEquals(0, auto.coordination().plannedPoses(50).length);
            auto.tick(new CorePose(2.0, 5.0, 0.3), 0.0);
            var runtimeField = TempoAuto.class.getDeclaredField("nativeRt");
            runtimeField.setAccessible(true);
            var pointerField = NativeAutoRuntime.class.getDeclaredField("ptr");
            pointerField.setAccessible(true);
            Pointer handle = (Pointer) pointerField.get(runtimeField.get(auto));
            CorePose[] first = auto.coordination().plannedPoses(50);
            CorePose[] snapshot = first.clone();
            for (int count : new int[] {-1, 0, 1, 2, 50, 250, CAP, CAP + 1}) {
                int requested = Math.max(0, Math.min(CAP, count));
                double[] expected = new double[3 * Math.max(1, requested)];
                int actual = TempoNativeFast.tempo_auto_planned_poses(handle, requested, expected);
                CorePose[] poses = auto.coordination().plannedPoses(count);
                assertEquals(requested, actual);
                assertNativePoses(expected, actual, poses);
                assertNotSame(first, poses);
                if (poses.length > 0) poses[0] = CorePose.ORIGIN;
                assertArrayEquals(snapshot, first);
            }
            auto.cancel();
            assertEquals(0, auto.coordination().plannedPoses(50).length);
            auto.close();
            assertEquals(0, auto.coordination().plannedPoses(CAP + 1).length);
            assertArrayEquals(snapshot, first);
        } finally {
            Tempo.resetForTesting();
        }
    }

    private static void configure(Path directory) throws IOException {
        Path pack = directory.resolve("sampling.toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            new TrajectoryConstraints(5.0, 6.0, 7.0, 0.0, 0.0), FollowerGains.defaults(),
            RobotFootprint.circle(0.3)), pack);
    }

    private static void assertNativePoses(double[] expected, int count, CorePose[] actual) {
        assertEquals(count, actual.length);
        for (int i = 0; i < count; i++) {
            assertEquals(Double.doubleToRawLongBits(expected[3 * i]),
                Double.doubleToRawLongBits(actual[i].xM()));
            assertEquals(Double.doubleToRawLongBits(expected[3 * i + 1]),
                Double.doubleToRawLongBits(actual[i].yM()));
            assertEquals(Double.doubleToRawLongBits(expected[3 * i + 2]),
                Double.doubleToRawLongBits(actual[i].headingRad()));
        }
    }

    private static final class SamplingLoader extends URLClassLoader {
        SamplingLoader(URL directory) {
            super(new URL[] {directory}, PoseSamplingBoundsTest.class.getClassLoader());
        }

        @Override
        protected Class<?> loadClass(String name, boolean resolve) throws ClassNotFoundException {
            synchronized (getClassLoadingLock(name)) {
                Class<?> loaded = findLoadedClass(name);
                if (loaded == null && (name.equals("com.tempo.Replanner")
                        || name.equals("com.tempo.ControlSession")
                        || name.equals("com.tempo.TreeSlots")
                        || name.startsWith("com.tempo.TreeSlots$")
                        || name.equals("com.tempo.NativeAutoRuntime"))) {
                    try (var input = getParent().getResourceAsStream(name.replace('.', '/') + ".class")) {
                        if (input == null) throw new ClassNotFoundException(name);
                        byte[] bytes = input.readAllBytes();
                        loaded = defineClass(name, bytes, 0, bytes.length);
                    } catch (IOException error) {
                        throw new ClassNotFoundException(name, error);
                    }
                }
                if (loaded == null && (name.equals("com.tempo.internal.TempoNative")
                        || name.equals("com.tempo.internal.TempoNativeFast")
                        || name.equals("com.tempo.internal.SampleCapture"))) {
                    loaded = findClass(name);
                }
                if (loaded == null) loaded = super.loadClass(name, false);
                if (resolve) resolveClass(loaded);
                return loaded;
            }
        }
    }
}
