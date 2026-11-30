package com.tempo.config;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.LinearVelocity;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Objects;
import java.util.function.DoubleSupplier;

/**
 * how fast the robot crosses each {@code [[terrain]]} zone it opts into with the Composer's
 * {@code .cross(Terrain)}.
 *
 * <p>Routes avoid terrain by default; a segment crosses it only via {@code .cross(Terrain)}. The
 * trajectory's speed-zone mechanism applies the configured cap only inside that terrain's zone.
 * Without a cap for that terrain the robot crosses at full speed, which keeps the momentum a bump
 * needs.
 *
 * <pre>{@code
 * new TerrainConfigs().defaultCap(2.5).cap("bumpLeft", 2.0)
 * }</pre>
 *
 * <p>Each cap also takes a plain supplier in meters per second, such as a
 * {@code LoggedTunableNumber}. Tempo samples it at 5 Hz and the next route it builds uses it.
 */
public final class TerrainConfigs {

    private double defaultCapMps = Double.POSITIVE_INFINITY;
    private final Map<String, Double> perIdCapMps = new LinkedHashMap<>();
    // a cap's supplier, in place of its number
    private DoubleSupplier defaultCapSource;
    private final Map<String, DoubleSupplier> capSources = new LinkedHashMap<>();
    final LiveValues live = new LiveValues();

    /** no caps: every crossed terrain is driven at full speed. */
    public TerrainConfigs() {}

    TerrainConfigs copy() {
        TerrainConfigs out = new TerrainConfigs();
        out.defaultCapMps = defaultCapMps;
        out.perIdCapMps.putAll(perIdCapMps);
        out.defaultCapSource = defaultCapSource;
        out.capSources.putAll(capSources);
        out.live.addAll(live);
        return out;
    }

    /**
     * these caps with each supplier read once. A supplier answering NaN is refused: a value that
     * is not a number says the supplier failed, and would otherwise lift the cap.
     */
    TerrainConfigs sampled() {
        if (defaultCapSource == null && capSources.isEmpty()) {
            return this;
        }
        TerrainConfigs out = new TerrainConfigs();
        out.defaultCapMps = defaultCapSource != null
            ? requireNumber(defaultCapSource.getAsDouble(), "default") : defaultCapMps;
        out.perIdCapMps.putAll(perIdCapMps);
        for (Map.Entry<String, DoubleSupplier> cap : capSources.entrySet()) {
            out.perIdCapMps.put(cap.getKey(),
                requireNumber(cap.getValue().getAsDouble(), cap.getKey()));
        }
        return out;
    }

    /** these caps with each live cap given its answer as a plain number. */
    TerrainConfigs answered(LiveValues.Answers answers) {
        if (defaultCapSource == null && capSources.isEmpty()) {
            return this;
        }
        TerrainConfigs out = copy();
        answers.apply("terrain.defaultCap", out::defaultCap);
        for (String id : capSources.keySet()) {
            answers.apply("terrain.cap." + id, mps -> out.cap(id, mps));
        }
        return out;
    }

    private static double requireNumber(double mps, String cap) {
        if (Double.isNaN(mps)) {
            throw new IllegalArgumentException("terrain cap " + cap + " must be a number; got NaN");
        }
        return mps;
    }

    /**
     * the speed cap for the terrain with this {@code id} when crossed: its own cap, else the
     * default cap. {@link Double#POSITIVE_INFINITY}, or any value not finite and positive, means
     * no cap.
     *
     * @param id the terrain's game-pack id
     * @return the cap in meters per second
     */
    public double capFor(String id) {
        TerrainConfigs read = sampled();
        Double perId = read.perIdCapMps.get(id);
        return perId != null ? perId : read.defaultCapMps;
    }

    /**
     * the default cross-speed cap; infinity is no default cap.
     *
     * @return the default cap in meters per second
     */
    public double defaultCapMps() {
        return sampled().defaultCapMps;
    }

    /**
     * the per-terrain cross-speed caps.
     *
     * @return an unmodifiable copy of the caps by terrain id, in meters per second
     */
    public Map<String, Double> perIdCapMps() {
        return Collections.unmodifiableMap(new LinkedHashMap<>(sampled().perIdCapMps));
    }

    /**
     * the speed cap over any crossed terrain without its own {@link #cap(String, double)}. A
     * value not finite and positive leaves crossings uncapped by default.
     *
     * @param mps the cap, in meters per second
     * @return this {@code TerrainConfigs}, for chaining
     */
    public TerrainConfigs defaultCap(double mps) {
        defaultCapMps = mps;
        defaultCapSource = null;
        live.clear("terrain.defaultCap");
        return this;
    }

    /**
     * the speed cap over any crossed terrain without its own cap, read live from {@code mps}. An
     * answer of NaN is refused and the active config stays.
     *
     * @param mps supplies the cap, in meters per second, sampled at 5 Hz
     * @return this {@code TerrainConfigs}, for chaining
     */
    public TerrainConfigs defaultCap(DoubleSupplier mps) {
        defaultCapSource = Objects.requireNonNull(mps, "defaultCap");
        live.set("terrain.defaultCap", mps::getAsDouble,
            answer -> requireNumber(LiveValues.number(answer), "default"));
        return this;
    }

    /**
     * the speed cap over any crossed terrain without its own cap.
     *
     * @param speed the cap
     * @return this {@code TerrainConfigs}, for chaining
     */
    public TerrainConfigs defaultCap(LinearVelocity speed) {
        return defaultCap(Objects.requireNonNull(speed, "speed").in(Units.MetersPerSecond));
    }

    /**
     * the speed cap over one terrain, which beats {@link #defaultCap(double)} for it. Each call
     * adds an entry; the same id again keeps the last value.
     *
     * @param id the terrain's game-pack id
     * @param mps the cap, in meters per second; not finite or not positive leaves it uncapped
     * @return this {@code TerrainConfigs}, for chaining
     */
    public TerrainConfigs cap(String id, double mps) {
        perIdCapMps.put(Objects.requireNonNull(id, "terrainId"), mps);
        capSources.remove(id);
        live.clear("terrain.cap." + id);
        return this;
    }

    /**
     * the speed cap over one terrain, read live from {@code mps}. An answer of NaN is refused and
     * the active config stays.
     *
     * @param id the terrain's game-pack id
     * @param mps supplies the cap, in meters per second, sampled at 5 Hz
     * @return this {@code TerrainConfigs}, for chaining
     */
    public TerrainConfigs cap(String id, DoubleSupplier mps) {
        Objects.requireNonNull(id, "terrainId");
        capSources.put(id, Objects.requireNonNull(mps, "cap"));
        perIdCapMps.remove(id);
        live.set("terrain.cap." + id, mps::getAsDouble,
            answer -> requireNumber(LiveValues.number(answer), id));
        return this;
    }

    /**
     * the speed cap over one terrain.
     *
     * @param id the terrain's game-pack id
     * @param speed the cap
     * @return this {@code TerrainConfigs}, for chaining
     */
    public TerrainConfigs cap(String id, LinearVelocity speed) {
        return cap(id, Objects.requireNonNull(speed, "speed").in(Units.MetersPerSecond));
    }
}
