package com.tempo;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import com.sun.jna.Pointer;
import com.tempo.internal.BuildInputs;
import com.tempo.internal.CPoint2d;
import com.tempo.internal.NativeLoader;
import com.tempo.internal.TempoNative;
import java.util.concurrent.atomic.AtomicReference;

import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Objects;
import java.util.concurrent.atomic.AtomicLong;

/**
 * a loaded game pack. Thin Java wrapper around the native {@code GamePack}
 * handle owned by the Rust core.
 *
 * <p>Selected by {@link Tempo#configure} at robot init and typically kept
 * alive for the full robot lifetime. Multiple {@link com.tempo.Replanner}s
 * share the same {@code GamePack} via internal reference counting; the
 * pack stays alive as long as any replanner is using it, even if
 * {@link #close()} has been called.
 *
 * <p>Implements {@link AutoCloseable} so teams that want explicit lifetime
 * control can use try-with-resources.
 */
public final class GamePack implements AutoCloseable {

    /**
     * Most TOML this loader will hand to the parser, in bytes.
     *
     * <p>File and string loaders accept externally authored TOML, so input size
     * is not controlled by the library. The core
     * decodes the document into its geometry. A pack in the plain form peaks
     * near 10x the input in live allocations, and one outside it, which the
     * core hands to its general TOML parser, near 50x: measured on x86, a
     * 4 MB pack of that kind peaks near 190 MB and a 12 MB pack near 550 MB.
     * A roboRIO 2 has 512 MB shared with the JVM and a roboRIO 1 has 256 MB,
     * so a pack in the high single-digit megabytes does not fail to load, it
     * OOM-kills the robot program mid-match.
     *
     * <p>4 MB is about 400x the largest pack this project ships (10.8 KB), so
     * an authored pack stays well under the limit, which catches the truncated
     * download, the wrong file, and the generator stuck in a loop. The C++ and Python
     * wrappers enforce the same number.
     */
    static final int MAX_PACK_BYTES = 4 * 1024 * 1024;

    private Pointer handle;
    // set by close(), including one a route build holding the pack defers
    private volatile boolean closeRequested;
    private final Path sourcePath;
    private final AtomicReference<Point2d> cachedFieldCenter = new AtomicReference<>();
    private final AtomicReference<double[]> cachedFieldDimensions = new AtomicReference<>();
    private final AtomicLong cachedDefaultAvoidMask = new AtomicLong(Long.MIN_VALUE);
    // -1 = unset, 0 = alwaysBlue origin, 1 = fieldCenter origin.
    private volatile byte cachedIsRotationallySymmetric = -1;
    // -1 = unset; else the native symmetry code (0 rotational, 1 mirror, 2 none).
    private volatile int cachedSymmetry = -1;
    // UTF-8 ids of the zones asked about by name. A field names a handful; past the cap
    // an id is encoded per call rather than growing the map.
    private static final int ZONE_ID_CACHE_CAP = 64;
    private final java.util.concurrent.ConcurrentHashMap<String, byte[]> zoneIdCache =
        new java.util.concurrent.ConcurrentHashMap<>();
    // the by-value point the Point2d queries send, one per thread since a pack is shared.
    // Its memory is written directly (see queryPoint), so JNA's reflective write is off.
    private static final ThreadLocal<CPoint2d.ByValue> QUERY_POINT =
        ThreadLocal.withInitial(() -> {
            CPoint2d.ByValue point = new CPoint2d.ByValue();
            point.setAutoWrite(false);
            return point;
        });

    // the length and 64-bit FNV-1a hash of the TOML the pack was loaded from
    private final int contentLength;
    private final long contentHash;

    private GamePack(Pointer handle, Path sourcePath, byte[] toml) {
        this.handle = handle;
        this.sourcePath = sourcePath;
        long hash = 0xcbf29ce484222325L;
        for (byte b : toml) {
            hash ^= b & 0xff;
            hash *= 0x100000001b3L;
        }
        this.contentLength = toml.length;
        this.contentHash = hash;
    }

    /**
     * whether {@code other} is open and was loaded from the same TOML as this pack, byte for
     * byte: a config applied again loads the pack it loaded before, and Tempo keeps the one it
     * has.
     */
    boolean sameContent(GamePack other) {
        return handle != null && other.handle != null
            && contentLength == other.contentLength && contentHash == other.contentHash;
    }

    /** the raw native pack handle, for internal callers (e.g. the replanner). */
    Pointer nativeHandle() {
        return handle;
    }

    /**
     * load a game pack from a TOML file on disk.
     *
     * @throws IOException if the file can't be read
     * @throws TempoException if the TOML is malformed or semantically invalid
     */
    public static GamePack load(Path tomlPath) throws IOException {
        NativeLoader.ensureLoaded();
        // bounded read rather than readAllBytes: reading one byte past the
        // limit is enough to know the file is over it, and it never allocates
        // for a file whose size is about to be refused. Asking the filesystem
        // for the size first would be cheaper but not trustworthy, since a
        // path that is not a regular file can report zero and still stream
        // without end.
        byte[] bytes;
        try (InputStream in = Files.newInputStream(tomlPath)) {
            bytes = in.readNBytes(MAX_PACK_BYTES + 1);
        }
        if (bytes.length > MAX_PACK_BYTES) {
            throw new TempoException(oversizeMessage(tomlPath.toString()));
        }
        Pointer handle = TempoNative.INSTANCE.tempo_load_pack(bytes, bytes.length);
        if (handle == null) {
            String err = TempoNative.INSTANCE.tempo_last_error();
            throw new TempoException(loadFailure(tomlPath.toString(), err));
        }
        return new GamePack(handle, tomlPath, bytes);
    }

    /**
     * Load a registered pack from this artifact's resources.
     *
     * <p>The pack measures from the same origin as the poses of the WPILib this artifact is
     * built for: the field center from WPILib 2027 beta 1 on, and the blue corner before it.
     */
    public static GamePack bundled(GamePacks pack) {
        Objects.requireNonNull(pack, "pack");
        String resource = "/com/tempo/packs/" + pack.id() + ".toml";
        try (InputStream stream = GamePack.class.getResourceAsStream(resource)) {
            if (stream == null) throw new TempoException("[Tempo] missing bundled game pack: " + pack.id());
            byte[] bytes = stream.readNBytes(MAX_PACK_BYTES + 1);
            if (bytes.length > MAX_PACK_BYTES) throw new TempoException(oversizeMessage(resource));
            return fromToml(new String(bytes, StandardCharsets.UTF_8));
        } catch (IOException error) {
            throw new TempoException("[Tempo] cannot read bundled game pack: " + pack.id(), error);
        }
    }

    /** Resolve a registered id through the same enum registry. */
    public static GamePack bundled(String id) { return bundled(GamePacks.fromId(id)); }

    /** Parse a pack from TOML text, for tests and advanced field sources. */
    public static GamePack fromToml(String toml) {
        NativeLoader.ensureLoaded();
        byte[] bytes = toml.getBytes(StandardCharsets.UTF_8);
        if (bytes.length > MAX_PACK_BYTES) {
            throw new TempoException(oversizeMessage("the supplied TOML"));
        }
        Pointer handle = TempoNative.INSTANCE.tempo_load_pack(bytes, bytes.length);
        if (handle == null) {
            String err = TempoNative.INSTANCE.tempo_last_error();
            throw new TempoException(loadFailure("the supplied TOML", err));
        }
        return new GamePack(handle, null, bytes);
    }

    /** one wording for a pack the core refused, from a file or from text. */
    private static String loadFailure(String what, String error) {
        return "[Tempo] failed to load game pack from " + what + ": " + error;
    }

    /** one wording for the size refusal, whichever door the pack came in. */
    private static String oversizeMessage(String what) {
        return "[Tempo] refused to load game pack from " + what + ": it is larger than the "
            + MAX_PACK_BYTES + "-byte limit. Real packs are a few kilobytes; parsing "
            + "allocates roughly 50x the file size, so a pack this large would exhaust "
            + "the robot's memory instead of loading. Check that this is a game pack "
            + "and not a truncated download or the wrong file.";
    }

    /** the source path this pack was loaded from, or null if loaded from a string. */
    public Path sourcePath() {
        return sourcePath;
    }

    /**
     * the pack's declared field symmetry (C5): 0 = rotational (centerRotate),
     * 1 = mirror (reflect across the vertical center line, y preserved,
     * heading maps to pi - theta), 2 = none. Package-private: robot code
     * mirrors through {@link Field}; the wrappers dispatch on this so a
     * mirror-symmetric pack's runtime flip lands on the derived red geometry.
     */
    int symmetryCode() {
        int v = cachedSymmetry;
        if (v < 0) {
            v = TempoNative.INSTANCE.tempo_pack_symmetry(handle());
            cachedSymmetry = v;
        }
        return v;
    }

    /**
     * the field center used for the centerRotate alliance-mirror transform.
     * Mirrored coordinates are x' = 2*cx - x, y' = 2*cy - y, theta' = theta + pi.
     *
     * <p>the result is cached; subsequent calls are allocation-free.
     *
     * @throws TempoException if the native call fails
     */
    Point2d fieldCenter() {
        Point2d cached = cachedFieldCenter.get();
        if (cached != null) return cached;
        double[] xy = new double[2];
        byte ok = TempoNative.INSTANCE.tempo_pack_field_center(handle(), xy);
        if (ok == 0) {
            String err = TempoNative.INSTANCE.tempo_last_error();
            throw new TempoException("tempo_pack_field_center failed: " + err);
        }
        Point2d center = new Point2d(xy[0], xy[1]);
        cachedFieldCenter.compareAndSet(null, center);
        return cachedFieldCenter.get();
    }

    /**
     * whether this pack uses rotationally-symmetric (center-origin) field coordinates.
     *
     * <p>when {@code true}, all coordinates in the pack are relative to the
     * geometric center of the field: x∈[-length/2,+length/2],
     * y∈[-width/2,+width/2]. The centerRotate mirror simplifies to
     * {@code x'=-x, y'=-y}: use the {@link Mirroring#flip(CorePose)} and
     * {@link Mirroring#flip(Point2d)} zero-center overloads.
     *
     * <p>when {@code false}, the pack uses the {@code alwaysBlue} origin
     * (WPILib 2026 and the 2027 alphas): coordinates are always positive, origin at the
     * blue DS corner. Use {@code Field.mirror(...)} (symmetry-aware, C5) or
     * {@link Mirroring#flip(CorePose, Point2d)} with
     * {@link #fieldCenter()} as the pivot.
     *
     * <p>the result is cached; subsequent calls are free.
     *
     * @throws TempoException if the pack has been closed
     */
    public boolean isRotationallySymmetric() {
        if (cachedIsRotationallySymmetric != -1) return cachedIsRotationallySymmetric == 1;
        byte result = TempoNative.INSTANCE.tempo_pack_is_field_center(handle());
        cachedIsRotationallySymmetric = result;
        return result == 1;
    }

    /**
     * number of avoid zones defined in this pack (0-64).
     *
     * @throws TempoException if the pack has been closed
     */
    public int avoidZoneCount() {
        return TempoNative.INSTANCE.tempo_pack_avoid_zone_count(handle());
    }

    /**
     * Index of the first avoid zone with the given ID, or -1 if not found.
     * the index is the bit position used in the avoid mask. On a symmetric
     * pack the derived copy on the other alliance half shares the id at a
     * later index.
     *
     * @throws TempoException if the pack has been closed
     */
    public int avoidZoneIndex(String id) {
        byte[] bytes = id.getBytes(StandardCharsets.UTF_8);
        return TempoNative.INSTANCE.tempo_pack_avoid_zone_index(handle(), bytes, bytes.length);
    }

    /**
     * Avoid-mask bits of every avoid zone with the given ID: the authored
     * zone and, on a symmetric pack, its derived copy on the other alliance
     * half. 0 if no avoid zone has the ID.
     *
     * @throws TempoException if the pack has been closed
     */
    long avoidZoneMask(String id) {
        byte[] bytes = id.getBytes(StandardCharsets.UTF_8);
        return TempoNative.INSTANCE.tempo_pack_avoid_zone_mask(handle(), bytes, bytes.length);
    }

    /**
     * Id of the avoid zone at {@code index} (the bit position used in the
     * avoid mask), or {@code null} when {@code index} is out of range. The
     * valid range is {@code [0, avoidZoneCount())}.
     *
     * @throws TempoException if the pack has been closed
     */
    public String avoidZoneId(int index) {
        byte[] out = new byte[64];
        int len = TempoNative.INSTANCE.tempo_pack_avoid_zone_id(handle(), index, out, out.length);
        if (len == 0) {
            return null;
        }
        if (len > out.length) {
            out = new byte[len];
            len = TempoNative.INSTANCE.tempo_pack_avoid_zone_id(handle(), index, out, out.length);
        }
        return new String(out, 0, len, StandardCharsets.UTF_8);
    }

    /**
     * number of terrain features in the pack (including derived mirror copies).
     * the valid range of {@link #terrainIndex} bit positions is {@code [0, count)}.
     */
    int terrainCount() {
        return TempoNative.INSTANCE.tempo_pack_terrain_count(handle());
    }

    /**
     * Index of the terrain with the given id, or -1 if not found. This is the
     * {@code terrain_index} used in a {@code CCrossing} entry (the Composer's
     * ordered {@code .cross(Terrain)}) and the array index into the
     * per-terrain cross-speed cap array. Returns the FIRST terrain with the
     * id; alliance mirror copies share the id but sit at distinct indices.
     *
     * <p>the first-match index returned here is what a {@code .cross(id)} crossing
     * and the per-terrain cross-speed cap array use. The Rust core's
     * {@code plan_route_with} resolves every same-id mirror copy internally via
     * {@code terrain_indices_by_id}: it frees all copies for the crossing and
     * applies the crossing's speed cap (read from this named index) to every copy.
     * Callers pass this one index and must not enumerate the copies themselves.
     */
    public int terrainIndex(String id) {
        byte[] bytes = id.getBytes(StandardCharsets.UTF_8);
        return TempoNative.INSTANCE.tempo_pack_terrain_index_by_id(handle(), bytes, bytes.length);
    }

    /**
     * default avoid mask for this pack: bit i is set when avoid zone i has
     * {@code enabled = true} in the TOML. Use as the starting value for
     * {@link Composer#ignore} / {@link Composer#allow}.
     *
     * <p>Result is cached; subsequent calls are allocation-free.
     *
     * @throws TempoException if the pack has been closed
     */
    long defaultAvoidMask() {
        long cached = cachedDefaultAvoidMask.get();
        if (cached != Long.MIN_VALUE) return cached;
        long mask = TempoNative.INSTANCE.tempo_pack_default_avoid_mask(handle());
        cachedDefaultAvoidMask.compareAndSet(Long.MIN_VALUE, mask);
        return cachedDefaultAvoidMask.get();
    }

    /**
     * Axis-aligned bounding box of a named pack element (obstacle, zone, or
     * avoid zone), as {@code [minX, minY, maxX, maxY]} in meters, or
     * {@code null} if no element has that id. Used by the Composer's
     * {@code stayWithin} API to resolve a named element to geometry.
     *
     * @throws TempoException if the pack has been closed
     */
    public double[] elementBounds(String id) {
        byte[] idBytes = id.getBytes(StandardCharsets.UTF_8);
        double[] out = new double[4];
        byte ok = TempoNative.INSTANCE.tempo_pack_element_bounds(
            handle(), idBytes, idBytes.length, out);
        return ok != 0 ? out : null;
    }

    /**
     * whether anything in this pack answers to {@code id}: an obstacle, a zone, an avoid
     * zone or a crossable terrain feature.
     *
     * <p>Lets a team unit-test the ids its routes name instead of discovering a typo on
     * the field. {@link #pointInZone} only sees {@code [[regions]]}, so it returns false
     * for a valid obstacle or terrain id and cannot distinguish "unknown" from "valid,
     * different bucket".
     *
     * @throws TempoException if the pack has been closed
     */
    public boolean hasElement(String id) {
        Objects.requireNonNull(id, "id");
        return elementKind(id) != null;
    }

    /**
     * which of the pack's four buckets a named element lives in, or {@code null} if
     * nothing in the pack answers to {@code id}.
     *
     * <p>{@link #hasElement} is not enough on its own, because the buckets behave
     * differently: only {@code REGION} answers {@link #pointInZone}, only
     * {@code TERRAIN} can be {@code .cross()}ed, only {@code AVOID_ZONE} can be masked
     * off. A real id from the wrong bucket could never do what the call asks:
     * zone containment does not look at {@code [[obstacles]]}, so
     * {@code Condition.entered("hub")} on a pack whose {@code hub} is an
     * {@code [[obstacles]]} entry throws when the hook is added. The authoring checks name
     * the bucket they found from this.
     *
     * @throws TempoException if the pack has been closed
     */
    public ElementKind elementKind(String id) {
        Objects.requireNonNull(id, "id");
        byte[] idBytes = id.getBytes(StandardCharsets.UTF_8);
        byte code = TempoNative.INSTANCE.tempo_pack_element_kind(handle(), idBytes, idBytes.length);
        return switch (code) {
            case 1 -> ElementKind.OBSTACLE;
            case 2 -> ElementKind.TERRAIN;
            case 3 -> ElementKind.REGION;
            case 4 -> ElementKind.AVOID_ZONE;
            default -> null;
        };
    }

    /** the four buckets a game pack declares elements in. See {@link #elementKind}. */
    public enum ElementKind {
        /** {@code [[obstacles]]}: permanent structure, never drivable. */
        OBSTACLE,
        /** {@code [[terrain]]}: drivable when a leg opts in with {@code .cross(id)}. */
        TERRAIN,
        /** {@code [[regions]]} with no effect: a named area, the only bucket zone triggers see. */
        REGION,
        /** {@code [[regions]]} with {@code effect = "avoid"}: a soft obstacle a route can mask off. */
        AVOID_ZONE;

        /** the TOML entry this bucket is declared as, with its article, for an error message. */
        String tomlTable() {
            return switch (this) {
                case OBSTACLE -> "an [[obstacles]] entry";
                case TERRAIN -> "a [[terrain]] entry";
                case REGION -> "a [[regions]] entry";
                case AVOID_ZONE -> "a [[regions]] entry with effect = \"avoid\"";
            };
        }
    }

    /** Field length (+X direction), meters. */
    public double fieldLengthM() {
        return fieldDimensions()[0];
    }

    /** Field width (+Y direction), meters. */
    public double fieldWidthM() {
        return fieldDimensions()[1];
    }

    /** [length, width]; the pack's geometry is fixed once parsed, so it is read once. */
    private double[] fieldDimensions() {
        double[] cached = cachedFieldDimensions.get();
        if (cached != null) {
            return cached;
        }
        double[] lw = new double[2];
        byte ok = TempoNative.INSTANCE.tempo_pack_field_dimensions(handle(), lw);
        if (ok == 0) {
            throw new TempoException("tempo_pack_field_dimensions failed");
        }
        cachedFieldDimensions.set(lw);
        return lw;
    }

    /**
     * whether {@code point} is inside any physical obstacle, the structures every plan
     * routes around. Terrain is not counted, since whether it blocks depends on each
     * leg's crossings, and every structure is active for both alliances, so
     * {@code alliance} does not narrow the answer. Useful for a quick "am I about to
     * drive into something" check from robot code.
     */
    public boolean pointInObstacle(
            edu.wpi.first.math.geometry.Translation2d point, Alliance alliance) {
        return pointInObstacle(new Point2d(point.getX(), point.getY()), alliance);
    }

    boolean pointInObstacle(Point2d point, Alliance alliance) {
        return com.tempo.internal.TempoNativeFast.tempo_pack_point_in_obstacle(
            handle(), queryPoint(point), alliance.code()) != 0;
    }

    /**
     * whether {@code point} is inside the named zone. Returns {@code false} if no
     * zone with that id exists.
     */
    public boolean pointInZone(edu.wpi.first.math.geometry.Translation2d point, String zoneId) {
        return pointInZone(new Point2d(point.getX(), point.getY()), zoneId);
    }

    boolean pointInZone(Point2d point, String zoneId) {
        byte[] idBytes = zoneIdCache.get(zoneId);
        if (idBytes == null) {
            idBytes = zoneId.getBytes(StandardCharsets.UTF_8);
            if (zoneIdCache.size() < ZONE_ID_CACHE_CAP) {
                zoneIdCache.put(zoneId, idBytes);
            }
        }
        return pointInZone(queryPoint(point), idBytes);
    }

    /** this thread's query point, holding {@code point}. */
    private static CPoint2d.ByValue queryPoint(Point2d point) {
        CPoint2d.ByValue query = QUERY_POINT.get();
        Pointer memory = query.getPointer();
        memory.setDouble(0, point.xM());
        memory.setDouble(8, point.yM());
        return query;
    }

    /**
     * the same query taking storage the caller owns, for the per-tick askers: a reactive
     * aim evaluates its zone on every tick until it arms.
     */
    boolean pointInZone(CPoint2d.ByValue point, byte[] zoneIdBytes) {
        return com.tempo.internal.TempoNativeFast.tempo_pack_point_in_zone(
            handle(), point, zoneIdBytes, zoneIdBytes.length) != 0;
    }

    /**
     * Raw native handle for callers in the {@code com.tempo} package.
     */
    Pointer handle() {
        if (handle == null) {
            throw new IllegalStateException("GamePack has been closed");
        }
        return handle;
    }

    /**
     * Release this pack handle. Safe to call multiple times. If a
     * {@link Replanner} is still using this pack, the underlying native
     * pack stays alive; only this Java-side handle is released. A route build
     * that holds this pack keeps it open until the build lets it go, since its
     * helper thread can be inside a native call on it; that build closes it then.
     */
    @Override
    public void close() {
        closeRequested = true;
        Pointer released = BuildInputs.closing(this, this::takeHandle);
        if (released != null) {
            TempoNative.INSTANCE.tempo_free_pack(released);
        }
    }

    /**
     * whether this pack is closed, or will be as the last route build holding it ends. Its
     * handle can still be open in the second case, and a pack in that state cannot become
     * the active one.
     */
    boolean closeRequested() {
        return closeRequested;
    }

    /** the native handle, leaving this pack closed; null once closed. */
    private Pointer takeHandle() {
        Pointer taken = handle;
        handle = null;
        return taken;
    }
}
