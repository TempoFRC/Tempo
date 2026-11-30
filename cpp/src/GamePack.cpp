#include "tempo/GamePack.h"

#include <cstddef>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>

#include "Native.h"

namespace tempo {

namespace {

[[noreturn]] void throw_native(const char* what) {
    const char* err = native::symbols().last_error();
    throw std::runtime_error(std::string("tempo: ") + what + ": " + (err ? err : "unknown error"));
}

/// one wording for a pack the core refused, from a file or from text, shared
/// with Java and Python.
[[noreturn]] void throw_load_failure(const std::string& what) {
    const char* err = native::symbols().last_error();
    throw std::runtime_error("[Tempo] failed to load game pack from " + what + ": "
                             + (err ? err : "unknown error"));
}

/// an id's bytes for the core's lookups, read in place from the view: zone
/// conditions and the aim evaluator ask per tick. An empty id passes a null
/// pointer with length 0, which the core reports absent.
const uint8_t* id_bytes(std::string_view id) {
    return id.empty() ? nullptr : reinterpret_cast<const uint8_t*>(id.data());
}

// maximum TOML input, shared with Java and Python. Decoding a pack in the plain
// form peaks near 10x input size and one outside it, which the core hands to
// its general TOML parser, near 50x: x86 measurements were 190 MB for a 4 MB
// pack and 550 MB for 12 MB. Oversized deploy files can exhaust roboRIO 2's
// 512 MB or roboRIO 1's 256 MB during a match. The 4 MB cap is about 400x the
// measured 10.8 KB shipped pack and also makes uint32_t length narrowing safe;
// files above 4 GiB would otherwise wrap and parse only a prefix.
constexpr std::size_t kMaxPackBytes = 4u * 1024u * 1024u;

[[noreturn]] void throw_oversize(const std::string& what) {
    throw std::runtime_error(
        "[Tempo] refused to load game pack from " + what + ": it is larger than the " +
        std::to_string(kMaxPackBytes) +
        "-byte limit. Real packs are a few kilobytes; parsing allocates roughly 50x the file "
        "size, so a pack this large would exhaust the robot's memory instead of loading. Check "
        "that this is a game pack and not a truncated download or the wrong file.");
}

} // namespace

GamePack GamePack::load(const std::filesystem::path& toml_path) {
    std::ifstream in(toml_path, std::ios::binary);
    if (!in) {
        throw std::runtime_error("tempo: cannot open game pack: " + toml_path.string());
    }
    // reject oversized regular files before reading. Non-regular files can make
    // file_size fail, so the bounded read below independently enforces the limit.
    std::error_code ec;
    const auto declared = std::filesystem::file_size(toml_path, ec);
    if (!ec && declared > kMaxPackBytes) {
        throw_oversize(toml_path.string());
    }
    std::string toml;
    if (!ec) {
        toml.reserve(static_cast<std::size_t>(declared));
    }
    char chunk[64 * 1024];
    while (in.read(chunk, sizeof(chunk)) || in.gcount() > 0) {
        toml.append(chunk, static_cast<std::size_t>(in.gcount()));
        if (toml.size() > kMaxPackBytes) {
            throw_oversize(toml_path.string());
        }
    }

    const auto& sym = native::symbols();
    void* handle = sym.load_pack(
        reinterpret_cast<const uint8_t*>(toml.data()), static_cast<uint32_t>(toml.size()));
    if (handle == nullptr) {
        throw_load_failure(toml_path.string());
    }
    GamePack pack(handle);
    pack.note_content(toml);
    return pack;
}

GamePack GamePack::from_toml(std::string_view toml) {
    if (toml.size() > kMaxPackBytes) {
        throw_oversize("the supplied TOML");
    }
    const auto& sym = native::symbols();
    void* handle = sym.load_pack(
        reinterpret_cast<const uint8_t*>(toml.data()), static_cast<uint32_t>(toml.size()));
    if (handle == nullptr) {
        throw_load_failure("the supplied TOML");
    }
    GamePack pack(handle);
    pack.note_content(toml);
    return pack;
}

GamePack::~GamePack() {
    if (handle_ != nullptr) {
        native::symbols().free_pack(handle_);
        handle_ = nullptr;
    }
}

// every cache answers for the handle that produced it, so all three follow
// the handle and none survives on the source, which no longer has one.
void GamePack::clear_caches() const {
    cached_center_.reset();
    cached_symmetry_ = -1;
    cached_avoid_mask_.reset();
}

void GamePack::note_content(std::string_view toml) {
    std::uint64_t hash = 14695981039346656037ull;
    for (const char byte : toml) {
        hash ^= static_cast<unsigned char>(byte);
        hash *= 1099511628211ull;
    }
    content_size_ = toml.size();
    content_hash_ = hash;
}

GamePack::GamePack(GamePack&& other) noexcept
    : handle_(std::exchange(other.handle_, nullptr)),
      content_size_(other.content_size_),
      content_hash_(other.content_hash_),
      cached_center_(other.cached_center_),
      cached_symmetry_(other.cached_symmetry_),
      cached_avoid_mask_(other.cached_avoid_mask_) {
    other.clear_caches();
}

GamePack& GamePack::operator=(GamePack&& other) noexcept {
    if (this != &other) {
        if (handle_ != nullptr) {
            native::symbols().free_pack(handle_);
        }
        handle_ = std::exchange(other.handle_, nullptr);
        content_size_ = other.content_size_;
        content_hash_ = other.content_hash_;
        cached_center_ = other.cached_center_;
        cached_symmetry_ = other.cached_symmetry_;
        cached_avoid_mask_ = other.cached_avoid_mask_;
        other.clear_caches();
    }
    return *this;
}

int GamePack::symmetry_code() const {
    if (cached_symmetry_ < 0) {
        cached_symmetry_ = static_cast<int>(native::symbols().pack_symmetry(handle_));
    }
    return cached_symmetry_;
}

detail::Point2d GamePack::field_center() const {
    if (cached_center_) {
        return *cached_center_;
    }
    double xy[2] = {0.0, 0.0};
    if (native::symbols().pack_field_center(handle_, xy) == 0) {
        throw_native("tempo_pack_field_center failed");
    }
    cached_center_ = detail::Point2d{xy[0], xy[1]};
    return *cached_center_;
}

bool GamePack::is_rotationally_symmetric() const {
    return native::symbols().pack_is_field_center(handle_) == 1;
}

int GamePack::avoid_zone_count() const {
    return native::symbols().pack_avoid_zone_count(handle_);
}

uint64_t GamePack::avoid_zone_mask(std::string_view id) const {
    return native::symbols().pack_avoid_zone_mask(
        handle_, id_bytes(id), static_cast<uint32_t>(id.size()));
}

std::string GamePack::avoid_zone_id(int index) const {
    if (index < 0) {
        return {};
    }
    std::string out(64, '\0');
    uint32_t len = native::symbols().pack_avoid_zone_id(
        handle_, static_cast<uint32_t>(index),
        reinterpret_cast<uint8_t*>(out.data()), static_cast<uint32_t>(out.size()));
    if (len == 0) {
        return {};
    }
    if (len > out.size()) {
        out.resize(len);
        len = native::symbols().pack_avoid_zone_id(
            handle_, static_cast<uint32_t>(index),
            reinterpret_cast<uint8_t*>(out.data()), static_cast<uint32_t>(out.size()));
    }
    out.resize(len);
    return out;
}

int GamePack::terrain_index(std::string_view id) const {
    return native::symbols().pack_terrain_index(
        handle_, id_bytes(id), static_cast<uint32_t>(id.size()));
}

uint64_t GamePack::default_avoid_mask() const {
    if (cached_avoid_mask_) {
        return *cached_avoid_mask_;
    }
    cached_avoid_mask_ = native::symbols().pack_default_avoid_mask(handle_);
    return *cached_avoid_mask_;
}

std::optional<std::array<double, 4>> GamePack::element_bounds(std::string_view id) const {
    std::array<double, 4> out{};
    uint8_t ok = native::symbols().pack_element_bounds(
        handle_, id_bytes(id), static_cast<uint32_t>(id.size()), out.data());
    if (ok == 0) {
        return std::nullopt;
    }
    return out;
}

std::optional<GamePack::ElementKind> GamePack::element_kind(std::string_view id) const {
    uint8_t code = native::symbols().pack_element_kind(
        handle_, id_bytes(id), static_cast<uint32_t>(id.size()));
    switch (code) {
        case 1: return ElementKind::Obstacle;
        case 2: return ElementKind::Terrain;
        case 3: return ElementKind::Region;
        case 4: return ElementKind::AvoidZone;
        default: return std::nullopt;
    }
}

bool GamePack::has_element(std::string_view id) const {
    return element_kind(id).has_value();
}

double GamePack::field_length_m() const {
    double lw[2] = {0.0, 0.0};
    if (native::symbols().pack_field_dimensions(handle_, lw) == 0) {
        throw_native("tempo_pack_field_dimensions failed");
    }
    return lw[0];
}

double GamePack::field_width_m() const {
    double lw[2] = {0.0, 0.0};
    if (native::symbols().pack_field_dimensions(handle_, lw) == 0) {
        throw_native("tempo_pack_field_dimensions failed");
    }
    return lw[1];
}

bool GamePack::point_in_obstacle(const detail::Point2d& point, Alliance alliance) const {
    native::CPoint2d p{point.x_m, point.y_m};
    return native::symbols().pack_point_in_obstacle(handle_, p, alliance_code(alliance)) != 0;
}

bool GamePack::point_in_zone(const detail::Point2d& point, std::string_view zone_id) const {
    native::CPoint2d p{point.x_m, point.y_m};
    return native::symbols().pack_point_in_zone(
               handle_, p, id_bytes(zone_id), static_cast<uint32_t>(zone_id.size())) != 0;
}

} // namespace tempo
