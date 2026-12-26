#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>

#include "Alliance.h"
#include "GamePacks.h"
#include "Types.h"

namespace tempo {
namespace detail { class TempoSimulator; class AimEvaluator; }

/// RAII wrapper around the native game-pack handle (a refcounted `Arc<GamePack>`
/// on the Rust side). Move-only: copying would alias the handle and risk a
/// double free. Load once at startup and keep it alive for the robot lifetime.
class GamePack {
public:
    /// Load a registered pack independently of deploy files. It measures from the
    /// same origin as the poses of the WPILib this library is built for: the field
    /// center from WPILib 2027 beta 1 on, and the blue corner before it.
    static GamePack bundled(GamePacks::Id pack);
    static GamePack bundled(std::string_view id);

    /// load from a TOML file. Throws std::runtime_error on read/parse failure.
    static GamePack load(const std::filesystem::path& toml_path);
    /// Parse a pack from TOML text, for tests and advanced field sources.
    /// Throws std::runtime_error on a parse failure.
    static GamePack from_toml(std::string_view toml);

    /// declared field symmetry (C5): 0 rotational, 1 mirror, 2 none. The
    /// alliance flip dispatches on this so a mirror pack's runtime mirror
    /// lands on the derived red geometry.
    int symmetry_code() const;
    /// True if the pack uses the fieldCenter / rotationally-symmetric origin (WPILib 2027+).
    bool is_rotationally_symmetric() const;

    int avoid_zone_count() const;
    /// Id of the avoid zone at `index` (the avoid-mask bit position), or an
    /// empty string when `index` is out of range.
    std::string avoid_zone_id(int index) const;

    /// Field length (+X) in meters.
    double field_length_m() const;
    /// Field width (+Y) in meters.
    double field_width_m() const;
    /// whether `point`, a WPILib Translation2d, is inside any obstacle active
    /// for `alliance`.
    template <detail::TranslationLike T>
    bool point_in_obstacle(const T& point, Alliance alliance) const {
        return point_in_obstacle(detail::point_of(point), alliance);
    }
    /// whether `point`, a WPILib Translation2d, is inside the named zone (false
    /// if the id is unknown).
    template <detail::TranslationLike T>
    bool point_in_zone(const T& point, std::string_view zone_id) const {
        return point_in_zone(detail::point_of(point), zone_id);
    }
    /// whether anything in this pack answers to `id`: an obstacle, a zone, an
    /// avoid zone or a crossable terrain feature. Exists so a team can
    /// unit-test the ids its routes name instead of discovering a typo on the
    /// field; `point_in_zone` only ever sees `[[regions]]`, so it cannot tell
    /// "unknown" from "valid, different bucket".
    bool has_element(std::string_view id) const;

    /// Internal: the raw native handle.
    void* handle() const { return handle_; }

    /// the four groups a game pack declares elements in. They behave
    /// differently: only `Region` answers `point_in_zone`, only `Terrain` can
    /// be crossed, only `AvoidZone` can be ignored or allowed.
    enum class ElementKind { Obstacle, Terrain, Region, AvoidZone };
    /// which group the element with this id is in.
    ///
    /// @param id the element's id in the pack
    /// @return the group, or `std::nullopt` if no element has the id
    std::optional<ElementKind> element_kind(std::string_view id) const;

    ~GamePack();
    GamePack(GamePack&& other) noexcept;
    GamePack& operator=(GamePack&& other) noexcept;
    GamePack(const GamePack&) = delete;
    GamePack& operator=(const GamePack&) = delete;

private:
    explicit GamePack(void* handle) : handle_(handle) {}

    friend struct detail::GeometryAccess;
    /// Mirror pivot for the centerRotate alliance transform
    /// (`tempo::wpi::field_center`).
    detail::Point2d field_center() const;
    bool point_in_obstacle(const detail::Point2d& point, Alliance alliance) const;
    bool point_in_zone(const detail::Point2d& point, std::string_view zone_id) const;

    /// avoid-mask bits of every avoid zone with the given id (the authored
    /// zone and, on a symmetric pack, its derived copy on the other alliance
    /// half), or 0 if not found.
    /// package-internal: use `Composer::ignore` / `Composer::allow`.
    uint64_t avoid_zone_mask(std::string_view id) const;
    /// index of the named terrain (the pack terrain index used in an ordered
    /// `Crossing`/`CCrossing` and the array index into per-terrain cross-speed
    /// caps), or -1 if not found. Package-internal: used by TempoAuto to resolve
    /// per-segment `Composer::cross(...)` selections at plan time.
    int terrain_index(std::string_view id) const;
    /// bitmask of avoid zones enabled by default in the pack.
    /// package-internal: the facade/Composer paths apply it automatically.
    uint64_t default_avoid_mask() const;
    /// axis-aligned bounding box [minX, minY, maxX, maxY] of a named element
    /// (obstacle, zone, or avoid zone), or std::nullopt if the id is unknown.
    /// package-internal: used to resolve `stay_within` named regions.
    std::optional<std::array<double, 4>> element_bounds(std::string_view id) const;
    friend class Composer;
    friend class Region;
    friend class Replanner;  // the public build() fills in the default avoid mask
    friend class TempoAuto;  // resolves per-segment Composer::cross(...) at plan time
    friend class detail::AimEvaluator;  // reads element_bounds for `passed(id)` triggers
    friend class detail::TempoSimulator;
    friend struct GamePackTestAccess;  // unit tests' analog of Java package-private access
    friend class Tempo;  // keeps the active pack when a config applied again loads the same one

    void clear_caches() const;
    /// record the TOML this pack was loaded from, as its size and a hash.
    void note_content(std::string_view toml);
    /// whether `other` was loaded from the same TOML, byte for byte.
    bool same_content(const GamePack& other) const {
        return content_size_ == other.content_size_ && content_hash_ == other.content_hash_;
    }

    void* handle_;
    // the size and 64-bit FNV-1a hash of the TOML the pack was loaded from
    std::size_t content_size_ = 0;
    std::uint64_t content_hash_ = 0;
    mutable std::optional<detail::Point2d> cached_center_;
    mutable int cached_symmetry_ = -1;
    mutable std::optional<uint64_t> cached_avoid_mask_;
};

} // namespace tempo
