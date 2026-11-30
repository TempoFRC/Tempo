package com.tempo.wpi;

import com.google.gson.Gson;
import com.google.gson.GsonBuilder;
import com.google.gson.JsonObject;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Filesystem;
import com.tempo.internal.commands.Lifecycle;
import com.tempo.internal.commands.Lifecycles;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.HashMap;
import java.util.Map;
import java.util.function.Supplier;

/**
 * a field pose with a fluent builder, unit helpers, and a named-pose registry that round-trips
 * through {@code src/main/deploy/tempo-poses.json}.
 *
 * <p>three workflows for getting a pose:
 *
 * <h2>1. Type it</h2>
 * <pre>{@code
 * Pose.at(3.3, 4.03).headingDeg(90)                             // meters + degrees
 * Pose.at(Units.inchesToMeters(130), Units.inchesToMeters(159)).heading(0)  // WPILib unit helpers
 * Pose.at(2.0, 6.5).heading(Math.toRadians(45))                 // radians from degrees
 * Pose.at(1.5, 5.5).toPose2d()                                  // heading 0, no chain
 * }</pre>
 *
 * <h2>2. Capture it from the robot</h2>
 * Drive the robot to the spot being named, then call {@link #capture(String, Pose2d)}:
 * <pre>{@code
 * controller.button(7).onTrue(Pose.captureCommand(drive::getPose, () -> "hubLeftScore"));
 * }</pre>
 * the pose is appended to {@code src/main/deploy/tempo-poses.json} (sim; file persists across
 * restarts; on RIO captures live for the current session only and don't survive redeploy).
 *
 * <h2>3. Reference a named pose</h2>
 * <pre>{@code
 * .startAt(Pose.named("startBlueCenter"))
 * .to(Pose.named("hubLeftScore"))
 * }</pre>
 * Names that don't exist throw {@link IllegalArgumentException} at lookup time.
 *
 * <p>On WPILib 2026 this type is a {@link Pose2d}. On WPILib 2027, whose
 * {@code Pose2d} is final, terminal methods return a WPILib pose; a bare
 * {@code Pose.at(x, y)} ends with {@code .toPose2d()} or {@code .heading(0)}.
 */
public final class Pose extends CommandResults.PoseCapture {

    // construction

    /**
     * pose at ({@code xMeters}, {@code yMeters}), heading 0 rad. Chain {@link #heading} or
     * {@link #headingDeg} to rotate.
     *
     * @param xMeters the x coordinate, in meters
     * @param yMeters the y coordinate, in meters
     * @return a new Pose with heading 0
     */
    public static Pose at(double xMeters, double yMeters) {
        com.tempo.internal.WpilibVersionGuard.require();
        return new Pose(xMeters, yMeters, 0.0);
    }

    /** Look up a pose by name from the deploy/tempo-poses.json registry. */
    static Pose2d lookupNamedPose(String name) {
        com.tempo.internal.WpilibVersionGuard.require();
        Pose2d p = PoseRegistry.get(name);
        if (p == null) {
            throw new IllegalArgumentException(
                    "no pose named '" + name + "' in " + PoseRegistry.fileLocation()
                            + " (known: " + PoseRegistry.knownNames() + ")");
        }
        return p;
    }

    // capture

    /**
     * save {@code pose} under {@code name} and persist to deploy/tempo-poses.json. Existing entries
     * with the same name are overwritten. Logs the capture to stdout. File writes take ~1 ms.
     *
     * @param name the name to save the pose under
     * @param pose the field-frame pose to save
     */
    public static void capture(String name, Pose2d pose) {
        com.tempo.internal.WpilibVersionGuard.require();
        PoseRegistry.put(name, pose);
        if (!com.tempo.internal.TempoConsole.quiet()) System.out.printf(
                "[Tempo] captured pose '%s' = (%.3f, %.3f, %.1f deg) -> %s%n",
                name,
                pose.getX(),
                pose.getY(),
                Math.toDegrees(pose.getRotation().getRadians()),
                PoseRegistry.fileLocation());
    }

    /**
     * the framework-neutral body of {@code captureCommand}, which captures the drivetrain's
     * current pose under the supplied name when scheduled. Bind {@code captureCommand} to a
     * controller button or dashboard trigger.
     *
     * <pre>{@code
     * controller.button(7).onTrue(Pose.captureCommand(drive::getPose, () -> "hubLeftScore"));
     * }</pre>
     *
     * <p>a name supplier that reads from a dashboard or tunable source allows the name to be
     * typed on the fly.
     *
     * <p>the returned command runs while the robot is disabled, so poses can be captured during
     * the usual "manually drag the bot in sim" workflow without enabling teleop.
     *
     * @param poseSupplier answers the pose to capture, read when the command runs
     * @param nameSupplier answers the name to save it under, read when the command runs
     * @return a framework-neutral command that captures once and runs while disabled
     */
    public static Lifecycle captureBody(Supplier<Pose2d> poseSupplier, Supplier<String> nameSupplier) {
        com.tempo.internal.WpilibVersionGuard.require();
        return Lifecycles.runOnce(() -> capture(nameSupplier.get(), poseSupplier.get()))
                .ignoringDisable(true);
    }

    Pose(double xM, double yM, double rad) {
        super(xM, yM, rad);
    }

    /**
     * On-disk pose registry backed by deploy/tempo-poses.json. The file is read once per
     * process, on the first lookup or capture; a capture rewrites it from the in-memory
     * cache, so an edit made to the file after that first read is not picked up until the
     * program restarts.
     */
    private static final class PoseRegistry {

        private static final String FILE_NAME = "tempo-poses.json";
        private static final Gson GSON = new GsonBuilder().setPrettyPrinting().create();
        private static final int SCHEMA_VERSION = 1;

        private static Map<String, Pose2d> cache;
        private static boolean loaded = false;

        static synchronized Pose2d get(String name) {
            ensureLoaded();
            return cache.get(name);
        }

        static synchronized void put(String name, Pose2d pose) {
            ensureLoaded();
            cache.put(name, pose);
            writeOut();
        }

        static synchronized String knownNames() {
            ensureLoaded();
            return cache.keySet().toString();
        }

        static Path fileLocation() {
            return Filesystem.getDeployDirectory().toPath().resolve(FILE_NAME);
        }

        private static void ensureLoaded() {
            if (loaded) {
                return;
            }
            loaded = true;
            cache = new HashMap<>();
            Path file = fileLocation();
            if (!Files.exists(file)) {
                return;
            }
            try {
                String json = Files.readString(file);
                JsonObject root = GSON.fromJson(json, JsonObject.class);
                JsonObject poses = root.getAsJsonObject("poses");
                if (poses == null) {
                    return;
                }
                for (var entry : poses.entrySet()) {
                    JsonObject p = entry.getValue().getAsJsonObject();
                    cache.put(
                            entry.getKey(),
                            new Pose2d(
                                    p.get("x").getAsDouble(),
                                    p.get("y").getAsDouble(),
                                    new Rotation2d(p.get("headingRad").getAsDouble())));
                }
            } catch (IOException | RuntimeException e) {
                if (!com.tempo.internal.TempoConsole.quiet()) System.err.println("[Tempo] failed to load " + file + ": " + e.getMessage());
            }
        }

        private static void writeOut() {
            Path file = fileLocation();
            JsonObject root = new JsonObject();
            root.addProperty("schemaVersion", SCHEMA_VERSION);
            JsonObject poses = new JsonObject();
            cache.forEach(
                    (name, pose) -> {
                        JsonObject p = new JsonObject();
                        p.addProperty("x", pose.getX());
                        p.addProperty("y", pose.getY());
                        p.addProperty("headingRad", pose.getRotation().getRadians());
                        poses.add(name, p);
                    });
            root.add("poses", poses);
            try {
                Files.createDirectories(file.getParent());
                Files.writeString(file, GSON.toJson(root));
            } catch (IOException e) {
                if (!com.tempo.internal.TempoConsole.quiet()) System.err.println("[Tempo] failed to write " + file + ": " + e.getMessage());
            }
        }
    }
}
