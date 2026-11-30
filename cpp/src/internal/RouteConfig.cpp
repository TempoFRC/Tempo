#include "RouteConfig.h"
#include "ConsoleLines.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <set>
#include <unordered_map>
#include <stdexcept>
#include <utility>
#include <vector>

#include "../Native.h"
#include "Authoring.h"
#include "BuildInputs.h"
#include "ResolvedFootprint.h"
#include "tempo/Composer.h"
#include "tempo/Facade.h"
#include "tempo/detail/Console.h"

namespace tempo::detail {

struct TerrainAccess {
    static const std::unordered_map<std::string, double>& caps(const TerrainConfigs& terrain) {
        return terrain.per_id_;
    }
};

namespace {

using json = nlohmann::json;

json motor_json(const DcMotor& motor) {
    return {{"nominalVoltage", authoring_number(motor.nominal_voltage_v)},
            {"stallTorque", authoring_number(motor.stall_torque_nm)},
            {"stallCurrent", authoring_number(motor.stall_current_a)},
            {"freeCurrent", authoring_number(motor.free_current_a)},
            {"freeSpeed", authoring_number(motor.free_speed_rad_per_s)}};
}

json points_json(const std::vector<std::array<double, 2>>& points) {
    json out = json::array();
    for (const auto& p : points) out.push_back({authoring_number(p[0]), authoring_number(p[1])});
    return out;
}

// the drive model speed_of has always taken: a swerve or mecanum robot's
// modules when it states four of them, else a differential drive's two sides,
// each side's force its net wheel torque over its wheel radius.
json physics_json(const detail::RobotConfig& config) {
    if (config.has_module_physics()) {
        const auto& module = *config.module_config;
        json group = {{"radius", authoring_number(module.wheel_radius_m())},
                      {"wheels", config.module_offsets_m.size()},
                      {"current", authoring_number(module.drive_current_limit_a())},
                      {"count", module.drive_motor_count()},
                      {"motor", motor_json(module.drive_motor())}};
        if (const auto supply = module.supply_current_limit_a()) {
            group["supplyCurrent"] = authoring_number(*supply);
        }
        return {{"speedMps", authoring_number(module.max_drive_speed_mps())},
                {"wheelCof", authoring_number(module.wheel_cof())},
                {"massKg", authoring_number(config.robot_mass_kg)},
                {"groups", json::array({group})}};
    }
    if (config.differential_config) {
        const auto& drive = *config.differential_config;
        const auto side = [](const DifferentialSideModel& s) {
            return json{{"radius", authoring_number(s.wheel_radius_m)},
                        {"wheels", 1},
                        {"current", authoring_number(s.drive_current_limit_a)},
                        {"count", s.motor_count},
                        {"motor", motor_json(s.drive_motor)}};
        };
        return {{"speedMps", authoring_number(drive.max_drive_speed_mps())},
                {"wheelCof", authoring_number(drive.wheel_cof())},
                {"massKg", authoring_number(config.robot_mass_kg)},
                {"groups", json::array({side(drive.left()), side(drive.right())})}};
    }
    return nullptr;
}

constexpr std::size_t kCachedGenerations = 4;

// a limit or cap that is not a finite number: the authoring queries these
// readings replace answered it as JSON null, which reading as a number throws.
template <std::size_t N>
void require_finite(const double (&values)[N]) {
    for (double value : values) {
        if (!std::isfinite(value)) (void)json(nullptr).get<double>();
    }
}

bool all_finite(const double (&values)[8]) {
    for (double value : values) {
        if (!std::isfinite(value)) return false;
    }
    return true;
}

/// print the core's warning where the measured limits of the config `handle`
/// read differ from its drive model, once per distinct text.
void warn_measured(void* handle, const std::string& blob) {
    if (handle == nullptr || blob.find("\"measured\"") == std::string::npos) return;
    const auto warning_of = native::calibration_symbols().config_measured_warning;
    std::string text(1024, '\0');
    int32_t length = warning_of(handle, reinterpret_cast<uint8_t*>(text.data()),
                                static_cast<uint32_t>(text.size()));
    if (length > static_cast<int32_t>(text.size())) {
        text.resize(static_cast<std::size_t>(length));
        length = warning_of(handle, reinterpret_cast<uint8_t*>(text.data()),
                            static_cast<uint32_t>(text.size()));
    }
    if (length <= 0 || length > static_cast<int32_t>(text.size())) return;
    text.resize(static_cast<std::size_t>(length));
    static std::mutex mutex;
    static std::set<std::string> warned;
    std::lock_guard lock(mutex);
    if (warned.insert(text).second) console_err(text);
}

std::shared_ptr<const ResolvedConfig> read_config(const detail::RobotConfig& config, std::string blob,
                                                  std::optional<std::string> refusal) {
    const auto& symbols = native::route_config_symbols();
    auto out = std::make_shared<ResolvedConfig>();
    out->translation_tolerance_m = config.default_translation_tolerance_m;
    out->rotation_tolerance_rad = config.default_rotation_tolerance_rad;
    void* handle = symbols.config_new(reinterpret_cast<const uint8_t*>(blob.data()),
                                      static_cast<uint32_t>(blob.size()));
    warn_measured(handle, blob);
    if (handle == nullptr) {
        const char* why = native::symbols().last_error();
        out->core_refusal = why != nullptr ? why : "";
        detail::RobotConfig settings;
        if (std::isfinite(config.robot_radius_m) && config.robot_radius_m > 0.0) {
            settings.robot_radius_m = config.robot_radius_m;
        }
        settings.drivetrain_type = config.drivetrain_type;
        json fallback = json::parse(blob);
        try {
            settings.mecanum = config.mecanum;
            fallback["route"] = route_settings_block(settings);
        } catch (const std::exception&) {
            settings.mecanum.reset();
            fallback["route"] = route_settings_block(settings);
        }
        const std::string text = fallback.dump();
        handle = symbols.config_new(reinterpret_cast<const uint8_t*>(text.data()),
                                    static_cast<uint32_t>(text.size()));
    }
    if (handle != nullptr) out->handle = std::shared_ptr<void>(handle, symbols.config_free);
    out->blob_hash = std::hash<std::string>{}(blob);
    out->blob = std::move(blob);
    out->route_refusal = std::move(refusal);
    if (handle != nullptr && !out->core_refusal) {
        try {
            const auto ceilings =
                authoring_query({{"op", "angularCeilings"}, {"config", out->blob}});
            for (std::size_t i = 0; i < 2; ++i) {
                if (!ceilings[i].is_null()) out->angular_ceilings[i] = ceilings[i].get<double>();
            }
            const auto command =
                authoring_query({{"op", "commandCeilings"}, {"config", out->blob}});
            if (!command.is_null()) {
                std::array<double, 5> bounds;
                bounds.fill(std::numeric_limits<double>::infinity());
                for (std::size_t i = 0; i < bounds.size(); ++i) {
                    if (!command[i].is_null()) bounds[i] = command[i].get<double>();
                }
                out->command_ceilings = bounds;
            }
        } catch (const std::exception&) {
        }
    }
    for (std::uint8_t level = 0; handle != nullptr && level < out->levels.size(); ++level) {
        double limits[8]{};
        if (symbols.config_speed(handle, level, limits) == 0 && all_finite(limits)) {
            out->levels[level] = TrajectoryConstraints{limits[0], limits[1], limits[2], limits[3],
                                                       limits[4], limits[5], limits[6], limits[7]};
        }
    }
    return out;
}

// the active config's readings by generation, newest first. A live config
// rebuilt from unchanged suppliers keeps its generation; one rebuilt with new
// values reads again, and shares the handle of an earlier generation whose
// blob it matches.
struct ConfigCache {
    std::mutex mutex;
    std::vector<std::pair<std::uint64_t, std::shared_ptr<const ResolvedConfig>>> entries;
};

// never destroyed: a build on a helper thread may read it while the program exits.
ConfigCache& config_cache() {
    static auto* cache = new ConfigCache;
    return *cache;
}


}  // namespace

RouteSlotRef::RouteSlotRef() : slot(std::make_shared<AuthoredRouteSlot>()) {}
RouteSlotRef::RouteSlotRef(const RouteSlotRef&) : RouteSlotRef() {}
RouteSlotRef& RouteSlotRef::operator=(const RouteSlotRef&) {
    slot = std::make_shared<AuthoredRouteSlot>();
    return *this;
}

std::string route_config_blob(const detail::RobotConfig& config, std::optional<std::string>* refusal) {
    json out;
    out["schema"] = "tempo.route-config/v1";
    try {
        out["route"] = route_settings_block(config);
    } catch (const std::invalid_argument& refused) {
        if (refusal == nullptr) throw;
        *refusal = refused.what();
        detail::RobotConfig without = config;
        without.mecanum.reset();
        out["route"] = route_settings_block(without);
    }
    const TrajectoryConstraints& c = config.constraints;
    // written as speed_of has always written them to the core
    out["constraints"] = {c.max_velocity_mps, c.max_acceleration_mps2, c.max_centripetal_mps2,
                          c.start_velocity_mps, c.end_velocity_mps, c.max_steer_rate_radps,
                          c.max_angular_velocity_rad_s, c.max_angular_acceleration_rad_s2};
    out["angular"] = {authoring_number(config.max_angular_velocity_rad_s),
                      authoring_number(config.max_angular_acceleration_rad_s2)};
    const bool mecanum = config.drivetrain_type == DrivetrainType::Mecanum;
    out["drivetrain"] = config.drivetrain_type == DrivetrainType::Differential ? "differential"
        : mecanum ? "mecanum" : "swerve";
    out["physics"] = physics_json(config);
    // a mecanum drive's lever arm is its wheels', a swerve drive's its modules'
    out["wheelOffsets"] = points_json(
        mecanum ? (config.mecanum && config.mecanum->wheel_offsets_m
                       ? *config.mecanum->wheel_offsets_m
                       : std::vector<std::array<double, 2>>{})
                : config.module_offsets_m);
    json outline = json::array();
    for (const Point2d& vertex : resolved_footprint_vertices(config)) {
        outline.push_back({authoring_number(vertex.x_m), authoring_number(vertex.y_m)});
    }
    out["outline"] = std::move(outline);
    if (config.frame_and_bumpers_m) {
        const auto& f = *config.frame_and_bumpers_m;
        out["frame"] = {authoring_number(f[0]), authoring_number(f[1])};
        out["bumpers"] = {authoring_number(f[2]), authoring_number(f[3]),
                          authoring_number(f[4]), authoring_number(f[5])};
    }
    out["trackWidthM"] = authoring_number(config.track_width_m);
    // sorted, so one config's blob reads the same however its map iterates
    const auto& caps = TerrainAccess::caps(config.terrain);
    std::vector<std::pair<std::string, double>> sorted(caps.begin(), caps.end());
    std::sort(sorted.begin(), sorted.end());
    json terrain = json::object();
    // null leaves that terrain uncapped whatever the default
    for (const auto& [id, cap] : sorted) {
        terrain[id] = std::isfinite(cap) && cap > 0.0 ? authoring_number(cap) : json(nullptr);
    }
    out["terrainCaps"] = std::move(terrain);
    if (const std::optional<double> fallback = config.terrain.default_cap()) {
        out["terrainDefaultCapMps"] = authoring_number(*fallback);
    }
    if (config.measured_limits && !config.measured_limits->is_empty()) {
        out["measured"] = json::parse(config.measured_limits->to_json());
    }
    return out.dump();
}

std::shared_ptr<const ResolvedConfig> read_config_ahead(const detail::RobotConfig& config) {
    std::optional<std::string> refusal;
    std::string blob = route_config_blob(config, &refusal);
    {
        ConfigCache& cache = config_cache();
        std::lock_guard lock(cache.mutex);
        for (const auto& [built, entry] : cache.entries) {
            if (entry->blob == blob && entry->route_refusal == refusal) return entry;
        }
    }
    return read_config(config, std::move(blob), std::move(refusal));
}

void adopt_resolved_config(std::shared_ptr<const ResolvedConfig> resolved) {
    if (!resolved) return;
    const std::uint64_t generation = config_generation();
    ConfigCache& cache = config_cache();
    std::lock_guard lock(cache.mutex);
    cache.entries.insert(cache.entries.begin(), {generation, std::move(resolved)});
    if (cache.entries.size() > kCachedGenerations) cache.entries.pop_back();
}

std::shared_ptr<const ResolvedConfig> read_config_if_kept() {
    const std::uint64_t generation = config_generation();
    ConfigCache& cache = config_cache();
    std::lock_guard lock(cache.mutex);
    for (const auto& [built, entry] : cache.entries) {
        if (built == generation) return entry;
    }
    return nullptr;
}

void require_usable_config(const ResolvedConfig& next, const ResolvedConfig* active) {
    if (next.route_refusal) throw std::invalid_argument(*next.route_refusal);
    if (next.core_refusal) throw std::invalid_argument(*next.core_refusal);
    for (std::size_t level = 0; level < next.levels.size(); ++level) {
        if (next.levels[level] || (active != nullptr && !active->levels[level])) continue;
        // throws the core's reason for this level
        (void)config_speed(next, static_cast<Speed>(level));
    }
    (void)config_angular(next);
}

std::vector<ReplanSettings> leg_replan_basis(const std::vector<SegmentSpec>& segments) {
    std::vector<ReplanSettings> out;
    if (!Tempo::is_ready()) return out;
    for (const SegmentSpec& spec : segments) {
        if (spec.replan_config) {
            out.push_back(spec.replan_config->resolve_against(Tempo::config().replan));
        }
    }
    return out;
}

bool same_drive_and_terrain(const detail::RobotConfig& a, const detail::RobotConfig& b) {
    const auto same_bits = [](double x, double y) {
        return std::bit_cast<std::uint64_t>(x) == std::bit_cast<std::uint64_t>(y);
    };
    const auto& a_caps = TerrainAccess::caps(a.terrain);
    const auto& b_caps = TerrainAccess::caps(b.terrain);
    if (a_caps.size() != b_caps.size()) return false;
    for (const auto& [id, cap] : a_caps) {
        const auto other = b_caps.find(id);
        if (other == b_caps.end() || !same_bits(cap, other->second)) return false;
    }
    const std::optional<double> a_default = a.terrain.default_cap();
    const std::optional<double> b_default = b.terrain.default_cap();
    if (a_default.has_value() != b_default.has_value()
        || (a_default && !same_bits(*a_default, *b_default))) {
        return false;
    }
    if (a.has_module_physics() != b.has_module_physics()) return false;
    if (!a.has_module_physics()) return physics_json(a) == physics_json(b);
    // the numbers a module's drive model is read from, compared without writing it out
    const ModuleModel& x = *a.module_config;
    const ModuleModel& y = *b.module_config;
    const DcMotor p = x.drive_motor();
    const DcMotor q = y.drive_motor();
    const std::optional<double> x_supply = x.supply_current_limit_a();
    const std::optional<double> y_supply = y.supply_current_limit_a();
    return same_bits(x.wheel_radius_m(), y.wheel_radius_m())
        && same_bits(x.max_drive_speed_mps(), y.max_drive_speed_mps())
        && same_bits(x.wheel_cof(), y.wheel_cof())
        && same_bits(x.drive_current_limit_a(), y.drive_current_limit_a())
        && x.drive_motor_count() == y.drive_motor_count()
        && x_supply.has_value() == y_supply.has_value()
        && (!x_supply || same_bits(*x_supply, *y_supply))
        && same_bits(a.robot_mass_kg, b.robot_mass_kg)
        && a.module_offsets_m.size() == b.module_offsets_m.size()
        && same_bits(p.nominal_voltage_v, q.nominal_voltage_v)
        && same_bits(p.stall_torque_nm, q.stall_torque_nm)
        && same_bits(p.stall_current_a, q.stall_current_a)
        && same_bits(p.free_current_a, q.free_current_a)
        && same_bits(p.free_speed_rad_per_s, q.free_speed_rad_per_s);
}

std::shared_ptr<const ResolvedConfig> resolved_config(const detail::RobotConfig& config) {
    std::optional<std::string> refusal;
    if (!Tempo::is_ready() || &config != &Tempo::config()) {
        std::string blob = route_config_blob(config, &refusal);
        return read_config(config, std::move(blob), std::move(refusal));
    }
    const std::uint64_t generation = config_generation();
    ConfigCache& cache = config_cache();
    {
        std::lock_guard lock(cache.mutex);
        for (const auto& [built, resolved] : cache.entries) {
            if (built == generation) return resolved;
        }
    }
    std::string blob = route_config_blob(config, &refusal);
    std::lock_guard lock(cache.mutex);
    std::shared_ptr<const ResolvedConfig> resolved;
    for (const auto& [built, entry] : cache.entries) {
        if (built == generation) return entry;
        if (!resolved && entry->blob == blob && entry->route_refusal == refusal) resolved = entry;
    }
    if (!resolved) resolved = read_config(config, std::move(blob), std::move(refusal));
    cache.entries.insert(cache.entries.begin(), {generation, resolved});
    if (cache.entries.size() > kCachedGenerations) cache.entries.pop_back();
    return resolved;
}

TrajectoryConstraints config_speed(const ResolvedConfig& config, Speed level) {
    const auto index = static_cast<std::size_t>(level);
    if (index < config.levels.size() && config.levels[index]) return *config.levels[index];
    double out[8]{};
    const int32_t status = native::route_config_symbols().config_speed(
        config.handle.get(), static_cast<std::uint8_t>(level), out);
    if (status != 0) {
        const char* why = native::symbols().last_error();
        const std::string message = why != nullptr ? why : "core speed level query failed";
        if (status == 1) throw std::invalid_argument(message);
        throw std::runtime_error(message);
    }
    require_finite(out);
    return {out[0], out[1], out[2], out[3], out[4], out[5], out[6], out[7]};
}

TrajectoryConstraints within_drivetrain(const detail::RobotConfig& config) {
    TrajectoryConstraints c = config.constraints;
    TrajectoryConstraints full;
    std::array<double, 2> ceilings{};
    try {
        const auto resolved = resolved_config(config);
        full = config_speed(*resolved, Speed::Full);
        ceilings = resolved->angular_ceilings;
    } catch (const std::exception&) {
        return c;
    }
    const auto within_finite = [](double limit, double ceiling) {
        return std::isfinite(limit) && limit > ceiling ? ceiling : limit;
    };
    c.max_velocity_mps = std::min(c.max_velocity_mps, full.max_velocity_mps);
    c.max_acceleration_mps2 = std::min(c.max_acceleration_mps2, full.max_acceleration_mps2);
    c.max_centripetal_mps2 = std::min(c.max_centripetal_mps2, full.max_centripetal_mps2);
    c.max_angular_velocity_rad_s = within_finite(c.max_angular_velocity_rad_s, ceilings[0]);
    c.max_angular_acceleration_rad_s2 =
        within_finite(c.max_angular_acceleration_rad_s2, ceilings[1]);
    return c;
}

std::array<double, 2> robot_angular_within_drivetrain(const detail::RobotConfig& config) {
    std::array<double, 2> stated{config.max_angular_velocity_rad_s,
                                 config.max_angular_acceleration_rad_s2};
    try {
        const auto ceilings = resolved_config(config)->angular_ceilings;
        for (std::size_t i = 0; i < 2; ++i) {
            if (stated[i] > ceilings[i]) stated[i] = ceilings[i];
        }
    } catch (const std::exception&) {
    }
    return stated;
}

std::array<double, 2> config_angular(const ResolvedConfig& config) {
    double out[2]{};
    const int32_t status =
        native::route_config_symbols().config_angular(config.handle.get(), out);
    if (status != 0) {
        const char* why = native::symbols().last_error();
        const std::string message = why != nullptr ? why : "core angular caps query failed";
        if (status == 1) throw std::invalid_argument(message);
        throw std::runtime_error(message);
    }
    require_finite(out);
    return {out[0], out[1]};
}

bool same_route_config(const ResolvedConfig& a, const ResolvedConfig& b) {
    if (&a == &b) return true;
    if (!a.handle || !b.handle || a.core_refusal || b.core_refusal) return a.blob == b.blob;
    if (a.handle == b.handle) return true;
    return native::route_config_symbols().config_same_route(a.handle.get(), b.handle.get()) == 1;
}

std::shared_ptr<const AuthoredRoute> read_authored_route(std::string blob) {
    const auto& symbols = native::route_config_symbols();
    void* handle = symbols.route_new(reinterpret_cast<const uint8_t*>(blob.data()),
                                     static_cast<uint32_t>(blob.size()));
    if (handle == nullptr) {
        const char* why = native::symbols().last_error();
        throw std::runtime_error(
            std::string("the Tempo core rejected this route; this is a Tempo bug, please"
                        " report the route and the log")
            + (why != nullptr && *why != '\0' ? std::string(": ") + why : std::string()));
    }
    auto out = std::make_shared<AuthoredRoute>();
    out->handle = std::shared_ptr<void>(handle, symbols.route_free);
    out->blob_hash = std::hash<std::string>{}(blob);
    out->blob = std::move(blob);
    return out;
}

void throw_route_problem(std::uint8_t problem_code, const char* why) {
    const std::string message = why != nullptr ? why : "";
    switch (problem_code) {
        case 1:  // missing_start
        case 2:  // empty_route
        case 3:  // missing_track_width
        case 4:  // state
            throw std::logic_error(message);
        case 5:  // argument
        case 6:  // pack
            throw std::invalid_argument(message);
        default:
            throw std::runtime_error(
                std::string("the Tempo core rejected this route; this is a Tempo bug, please"
                            " report the route and the log")
                + (message.empty() ? std::string() : ": " + message));
    }
}

std::pair<std::shared_ptr<const AuthoredRoute>, std::array<double, 12>> connector_route(
        const AuthoredRoute& next, const ResolvedConfig& config, const Pose2d& start,
        bool free_heading) {
    const auto& symbols = native::route_config_symbols();
    const double from[3] = {start.x_m, start.y_m, start.heading_rad};
    std::array<double, 12> leg{};
    std::uint8_t code = 0;
    void* handle = symbols.route_connector(next.handle.get(), config.handle.get(), nullptr, from,
                                           0.0, free_heading ? 1 : 0, leg.data(), &code);
    if (handle == nullptr) {
        // read on this thread, before anything else can overwrite it
        const char* error = native::symbols().last_error();
        const std::string why = error != nullptr ? error : "";
        if (code == 7) {
            // the `connector` query refuses this start (a heading that is not
            // finite): it raises its own refusal
            (void)authoring_query({{"op", "connector"}, {"route", nlohmann::json::object()},
                                   {"start", {start.x_m, start.y_m, start.heading_rad}},
                                   {"entry", {start.x_m, start.y_m, start.heading_rad}},
                                   {"constraints", std::vector<double>(8, 0.0)}});
        }
        // 5 is Speed::Full's refusal; nothing else this call refuses is the team's
        throw_route_problem(code == 5 ? code : 0, why.c_str());
    }
    auto out = std::make_shared<AuthoredRoute>();
    out->handle = std::shared_ptr<void>(handle, symbols.route_free);
    return {std::move(out), leg};
}

bool flow_into(void* runtime, const FlowNext& next) {
    std::uint8_t code = 0;
    const int32_t flows = native::route_config_symbols().auto_flow_into(
        runtime, next.route->handle.get(), next.config->handle.get(), next.fraction,
        next.free_heading ? 1 : 0, next.compare_heading ? 1 : 0, next.translation_m,
        next.rotation_rad, &code);
    if (flows < 0) {
        const char* why = native::symbols().last_error();
        if (code != 0) throw_route_problem(code, why);
        throw std::runtime_error(std::string("tempo_auto_flow_into_v1 failed: ")
                                 + (why != nullptr ? why : ""));
    }
    return flows == 1;
}

std::string resolved_route_text(const AuthoredRoute& route, const ResolvedConfig& config,
                                void* pack) {
    const auto& symbols = native::route_config_symbols();
    std::string text(4096, '\0');
    int32_t length = symbols.route_json(route.handle.get(), config.handle.get(),
                                        reinterpret_cast<uint8_t*>(text.data()),
                                        static_cast<uint32_t>(text.size()));
    if (length > static_cast<int32_t>(text.size())) {
        text.resize(static_cast<std::size_t>(length));
        length = symbols.route_json(route.handle.get(), config.handle.get(),
                                    reinterpret_cast<uint8_t*>(text.data()),
                                    static_cast<uint32_t>(text.size()));
    }
    if (length < 0) {
        // the pair does not resolve: a runtime built from it says why, and of
        // which type
        const char* failed = native::symbols().last_error();
        const std::string reason = failed != nullptr ? failed : "tempo_route_json_v1 failed";
        std::uint8_t code = 0;
        void* runtime = symbols.auto_new(pack, config.handle.get(), route.handle.get(), 0, 0,
                                         std::numeric_limits<double>::quiet_NaN(), &code);
        if (runtime != nullptr) {
            native::symbols().auto_free(runtime);
            throw std::runtime_error(reason);
        }
        throw_route_problem(code, native::symbols().last_error());
    }
    text.resize(static_cast<std::size_t>(length));
    return text;
}

std::shared_ptr<const std::string> resolved_text_of(
        const std::shared_ptr<const AuthoredRoute>& route,
        const std::shared_ptr<const ResolvedConfig>& config, void* pack) {
    {
        std::lock_guard lock(route->resolved_mutex);
        for (const auto& [built, text] : route->resolved) {
            if (built.lock() == config) return text;
        }
    }
    auto text = std::make_shared<const std::string>(resolved_route_text(*route, *config, pack));
    std::lock_guard lock(route->resolved_mutex);
    std::erase_if(route->resolved, [](const auto& entry) { return entry.first.expired(); });
    route->resolved.insert(route->resolved.begin(), {config, text});
    if (route->resolved.size() > kCachedGenerations) route->resolved.pop_back();
    return text;
}

}  // namespace tempo::detail
