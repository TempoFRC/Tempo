#pragma once

#include <cmath>
#include <functional>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>

#include "detail/ConfigUnits.h"
#include "detail/LiveValues.h"

namespace tempo {

namespace detail {
class ConfigAssembler;
struct TerrainAccess;
}  // namespace detail

/// Robot-side terrain crossing configuration: speed limits for
/// each terrain zone once a segment opts in with `Composer::cross(...)`.
///
/// a terrain that has no cap here (neither a default nor a per-id entry) is
/// crossed at full speed to preserve momentum over bumps.
/// a cap applies only while the robot is *inside* that terrain's zone, on a
/// segment that crosses it. Crossing speed is a robot property, so it lives
/// here in `TempoConfig` rather than in the game pack. Goes in
/// `TempoConfig::with_terrain(...)`. Mirrors the Java/Python `TerrainConfigs`.
///
/// ```cpp
/// auto terrain = tempo::TerrainConfigs{}
///     .default_cap(2.0)     // any crossed terrain: <= 2 m/s
///     .cap("bump", 3.5);    // the "bump" terrain: <= 3.5 m/s
/// ```
///
/// A plain number is meters per second; each cap also takes a WPILib speed unit
/// or a callable returning meters per second. Tempo samples a callable at 5 Hz
/// and the next route it builds uses the new cap. An answer of zero or below, or
/// an infinite one, means no cap, as the same plain number does. A NaN answer is
/// refused, and the cap keeps its last good value.
class TerrainConfigs {
public:
    /// no caps: every crossed terrain is driven at full speed.
    TerrainConfigs() = default;

    /// the cap for every crossed terrain without its own entry. A non-finite
    /// value or `<= 0` clears the default (no cap).
    ///
    /// @param mps the cap, in meters per second
    /// @return this `TerrainConfigs`, for chaining
    TerrainConfigs& default_cap(double mps) & {
        default_cap_ = usable_cap(mps);
        default_cap_source_ = nullptr;
        live_.clear("terrain.default_cap");
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TerrainConfigs, default_cap, (double mps), (mps))
    TEMPO_DETAIL_UNIT_SETTER(TerrainConfigs, default_cap, meters_per_second_t)

    /// the cap for every crossed terrain without its own entry, read live from `mps`.
    ///
    /// @param mps supplies the cap, in meters per second, sampled at 5 Hz
    /// @return this `TerrainConfigs`, for chaining
    /// @throws std::invalid_argument if the supplier is empty
    TerrainConfigs& default_cap(detail::NumberSupplier supplied) & {
        std::function<double()> mps = std::move(supplied).take();
        require_source(mps);
        default_cap_.reset();
        default_cap_source_ = live_.tunable("terrain.default_cap", std::move(mps), [](double value) {
            return require_number(value, "default");
        });
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TerrainConfigs, default_cap, (detail::NumberSupplier mps),
                       (std::move(mps)))

    /// a cap for one terrain id, overriding the default for that terrain. A
    /// non-finite value or `<= 0` leaves that terrain uncapped whatever the
    /// default, as in Java and Python (`tests/fixtures/api/terrainCaps.json`).
    ///
    /// @param terrain_id the terrain's game-pack id
    /// @param mps the cap, in meters per second
    /// @return this `TerrainConfigs`, for chaining
    TerrainConfigs& cap(const std::string& terrain_id, double mps) & {
        per_id_[terrain_id] = mps;
        per_id_sources_.erase(terrain_id);
        live_.clear("terrain.cap." + terrain_id);
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TerrainConfigs, cap, (const std::string& terrain_id, double mps),
                       (terrain_id, mps))

    /// a cap for one terrain id, read live from `mps`.
    ///
    /// @param terrain_id the terrain's game-pack id
    /// @param mps supplies the cap, in meters per second, sampled at 5 Hz
    /// @return this `TerrainConfigs`, for chaining
    /// @throws std::invalid_argument if the supplier is empty
    TerrainConfigs& cap(const std::string& terrain_id, detail::NumberSupplier supplied) & {
        std::function<double()> mps = std::move(supplied).take();
        require_source(mps);
        per_id_.erase(terrain_id);
        per_id_sources_[terrain_id] =
            live_.tunable("terrain.cap." + terrain_id, std::move(mps), [terrain_id](double value) {
                return require_number(value, terrain_id);
            });
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TerrainConfigs, cap,
                       (const std::string& terrain_id, detail::NumberSupplier mps),
                       (terrain_id, std::move(mps)))
#if TEMPO_CONFIG_UNITS_SEASON > 0
    /// a cap for one terrain id, in any speed unit.
    ///
    /// @param terrain_id the terrain's game-pack id
    /// @param speed the cap
    /// @return this `TerrainConfigs`, for chaining
    TerrainConfigs& cap(const std::string& terrain_id,
                        detail::config_units::meters_per_second_t speed) & {
        return cap(terrain_id, speed.value());
    }
    TEMPO_DETAIL_CHAIN(TerrainConfigs, cap,
                       (const std::string& terrain_id,
                        detail::config_units::meters_per_second_t speed),
                       (terrain_id, speed.value()))
#endif

    /// resolve the cap for a terrain id: the per-id entry if present, else the
    /// default, else `std::nullopt` (no cap, cross at full speed). A per-id
    /// entry that is not finite and positive resolves to `std::nullopt`.
    ///
    /// @param terrain_id the terrain's game-pack id
    /// @return the cap in meters per second, or empty for uncapped
    std::optional<double> cap_for(const std::string& terrain_id) const {
        if (const auto source = per_id_sources_.find(terrain_id); source != per_id_sources_.end()) {
            return usable_cap(source->second());
        }
        auto it = per_id_.find(terrain_id);
        if (it == per_id_.end()) return default_cap();
        return usable_cap(it->second);
    }

    /// the default cap, or `std::nullopt` when unset.
    ///
    /// @return the default cap in meters per second, or empty
    std::optional<double> default_cap() const {
        return default_cap_source_ ? usable_cap(default_cap_source_()) : default_cap_;
    }

    /// True if no default and no per-id caps are configured.
    ///
    /// @return true if no cap is set
    bool empty() const {
        return !default_cap_ && !default_cap_source_ && per_id_.empty() && per_id_sources_.empty();
    }

private:
    friend class detail::ConfigAssembler;
    friend struct detail::TerrainAccess;

    static void require_source(const std::function<double()>& source) {
        if (!source) throw std::invalid_argument("a live terrain cap needs a supplier");
    }

    static std::optional<double> usable_cap(double mps) {
        return std::isfinite(mps) && mps > 0.0 ? std::optional<double>(mps) : std::nullopt;
    }

    // NaN from a supplier is a failed reading, which must not lift a speed cap.
    static double require_number(double mps, const std::string& cap) {
        if (std::isnan(mps)) {
            throw std::invalid_argument("terrain cap " + cap + " must be a number; got NaN");
        }
        return mps;
    }

    /// these caps with every supplier read once, holding numbers only.
    TerrainConfigs resolved() const {
        TerrainConfigs out;
        out.default_cap_ = default_cap();
        out.per_id_ = per_id_;
        for (const auto& [id, source] : per_id_sources_) out.per_id_[id] = source();
        return out;
    }

    std::optional<double> default_cap_;
    std::function<double()> default_cap_source_;
    std::unordered_map<std::string, double> per_id_;
    std::unordered_map<std::string, std::function<double()>> per_id_sources_;
    // the suppliers among the caps above.
    detail::LiveValues live_;
};

} // namespace tempo
