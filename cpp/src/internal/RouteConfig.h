#pragma once

// a robot configuration and an authored route as the core holds them
// (ffi.rs ROUTE-CONFIG block). A configuration is written once per config
// (`tempo.route-config/v1`) and a route once per frozen definition or Setlist
// occurrence (`tempo.authored-route/v1`); a runtime is built from the pair
// with `tempo_auto_new_v2`, which resolves each leg's speed level, the angular
// caps and the configured track width and terrain caps itself.

#include <array>
#include <limits>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "tempo/Speed.h"
#include "tempo/TempoConfig.h"
#include "tempo/Types.h"
#include "tempo/detail/Geometry.h"

namespace tempo::detail {

struct SegmentSpec;

/// a configuration handle and the blob it was read from.
struct ResolvedConfig {
    std::shared_ptr<void> handle;
    std::string blob;
    std::size_t blob_hash = 0;
    /// each speed level's limits, read once; empty for a level the drive
    /// model cannot give, which config_speed asks the core about again.
    std::array<std::optional<TrajectoryConstraints>, 4> levels;
    /// why no route can run under the config, raised where a route
    /// serializes (an invalid mecanum setting); its blob then carries no
    /// mecanum block, which only the routes it refuses would read.
    std::optional<std::string> route_refusal;
    /// the core's reason for refusing the config's route settings, which a
    /// runtime build reports as the core rejecting its route. The handle
    /// then reads the same drive under default route settings, so speed
    /// levels resolve as before, and is null only where that fails too.
    std::optional<std::string> core_refusal;
    /// the arrival tolerances where a leg sets none, as the core holds them: what
    /// a route built from this config arrives by, in meters and radians.
    double translation_tolerance_m = 0.0;
    double rotation_tolerance_rad = 0.0;
    /// the drivetrain's {turn rate, angular acceleration} ceilings
    /// (`ResolvedConfig::angular_ceilings`): measured ones, else simple
    /// physics; infinite where unknown.
    std::array<double, 2> angular_ceilings{std::numeric_limits<double>::infinity(),
                                           std::numeric_limits<double>::infinity()};
    /// the {velocity, acceleration, centripetal acceleration, turn rate,
    /// angular acceleration} every command a route sends is bounded by
    /// (`ResolvedConfig::command_ceilings`): the drivetrain's simple-physics
    /// ceilings, which measured limits do not lower; infinite where unknown.
    /// Empty with no drive model, where each leg's limits bound its commands.
    std::optional<std::array<double, 5>> command_ceilings;
};

/// an authored-route handle and the blob it was read from.
struct AuthoredRoute {
    std::shared_ptr<void> handle;
    std::string blob;
    std::size_t blob_hash = 0;
    /// the serialized route it resolves to under each config it was last
    /// asked about (resolved_text_of), newest first.
    mutable std::mutex resolved_mutex;
    mutable std::vector<std::pair<std::weak_ptr<const ResolvedConfig>,
                                  std::shared_ptr<const std::string>>> resolved;
};

/// a serialized route's `config` block for `config` without the keys a route
/// or a runtime owns (`preplanAhead`, `planningMode`, `planWaitS`) and the
/// angular caps the core derives (`maxAngularVelocityRadS`,
/// `outputAngularAccelerationRadS2`). Throws as a route serialized under
/// `config` does for an invalid mecanum setting.
nlohmann::json route_settings_block(const detail::RobotConfig& config);

/// the `tempo.route-config/v1` blob for `config`. Where the config's mecanum
/// settings refuse every route, the blob leaves them out and `refusal`, when
/// given, takes the text; otherwise the refusal throws.
std::string route_config_blob(const detail::RobotConfig& config,
                              std::optional<std::string>* refusal = nullptr);

/// the core's reading of `config`. The active config (`Tempo::config()`, the
/// build's own inside a build scope) is read once per config generation, and
/// a generation whose blob matches an earlier one's shares its handle; any
/// other config is read on each call.
std::shared_ptr<const ResolvedConfig> resolved_config(const detail::RobotConfig& config);

/// the core's reading of a config that is not active yet, for a helper thread:
/// it shares the handle of a cached config with the same blob and reads no
/// active state.
std::shared_ptr<const ResolvedConfig> read_config_ahead(const detail::RobotConfig& config);

/// `resolved` is the reading of the config just installed, so the loop's next
/// `resolved_config` finds it instead of reading it there.
void adopt_resolved_config(std::shared_ptr<const ResolvedConfig> resolved);

/// the core's reading of the active config where it is kept already, else null.
/// Reads nothing.
std::shared_ptr<const ResolvedConfig> read_config_if_kept();

/// refuses a config no route could rely on: one the core refuses, and one that
/// loses a speed level `active` can give. A level `active` could not give either
/// is no loss.
///
/// @param next the core's reading of the new config
/// @param active the core's reading of the active config, or null
/// @throws std::invalid_argument with the core's reason
void require_usable_config(const ResolvedConfig& next, const ResolvedConfig* active);

/// whether two configs hold the same drive model and terrain caps, bit for bit.
bool same_drive_and_terrain(const detail::RobotConfig& a, const detail::RobotConfig& b);

/// speed level `level`'s limits under `config`; a level the drive model cannot
/// give throws std::invalid_argument with the core's text.
TrajectoryConstraints config_speed(const ResolvedConfig& config, Speed level);

/// the {velocity, acceleration} angular caps routes run under, 0 for none;
/// throws std::invalid_argument where the defaults need a Speed::Full the
/// drive model cannot give.
std::array<double, 2> config_angular(const ResolvedConfig& config);

/// `config`'s limits as routes plan them: the velocity, acceleration and
/// centripetal acceleration within Speed::Full's, and a finite angular limit
/// within the drivetrain's angular ceilings. A value within them stays as it
/// is, and a config whose drive model gives no Full keeps its values.
/// Mirrors Python `_route_config.within_drivetrain`.
TrajectoryConstraints within_drivetrain(const detail::RobotConfig& config);

/// `config`'s robot-wide {turn rate, angular acceleration} caps within the
/// drivetrain's angular ceilings: zero (unstated) stays zero, and an infinite
/// cap takes the ceiling where one is known.
std::array<double, 2> robot_angular_within_drivetrain(const detail::RobotConfig& config);

/// whether every route resolves the same under `a` and `b`.
bool same_route_config(const ResolvedConfig& a, const ResolvedConfig& b);

/// the core's reading of an authored-route blob.
std::shared_ptr<const AuthoredRoute> read_authored_route(std::string blob);

/// the serialized route (`tempo.sequencing-route/v1`) `route` resolves to
/// under `config`, with no planning mode. A pair that does not resolve throws
/// what building a runtime from it throws, on `pack`.
std::string resolved_route_text(const AuthoredRoute& route, const ResolvedConfig& config,
                                void* pack);

/// resolved_route_text of `route` under `config`, read once per pair: what
/// two builds compare to tell whether they run the same route.
std::shared_ptr<const std::string> resolved_text_of(
    const std::shared_ptr<const AuthoredRoute>& route,
    const std::shared_ptr<const ResolvedConfig>& config, void* pack);

/// the drive a route flows into at its end, as the core holds it
/// (`tempo_auto_flow_into_v2`): the next route and the configuration its
/// runtime is built under, the through fraction of the arrival in force at
/// the route's last waypoint, whether the next route names no start heading,
/// and the join test's inputs as the Setlist takes them when the next route
/// starts.
struct FlowNext {
    std::shared_ptr<const AuthoredRoute> route;
    std::shared_ptr<const ResolvedConfig> config;
    double fraction = 0.0;
    bool free_heading = false;
    bool compare_heading = false;
    double translation_m = 0.0;
    double rotation_rad = 0.0;
};

/// the drive a Setlist runs from `start` (in `next`'s frame) to the start of
/// route `next` under `config` (`tempo_route_connector_v1`), and its one leg:
/// target x, y, eight limits, start heading and arrival heading, NaN for
/// none. The robot is on the field (Composer::require_start_on_field), so the
/// core does not check it. A Speed::Full the drive model cannot give throws
/// std::invalid_argument with the core's text; any other refusal is the
/// core's.
std::pair<std::shared_ptr<const AuthoredRoute>, std::array<double, 12>> connector_route(
    const AuthoredRoute& next, const ResolvedConfig& config, const Pose2d& start,
    bool free_heading);

/// have the core runtime `runtime` end moving into `next`: whether it does.
/// A pair that does not resolve, or a Speed::Full the drive model cannot
/// give, throws what building a runtime from it throws; any other refusal is
/// the core's.
bool flow_into(void* runtime, const FlowNext& next);

/// throw what `tempo_auto_new_v2` reports: `problem_code` 0 is a route the core
/// rejects, else the authoring refusal's type with the core's text.
[[noreturn]] void throw_route_problem(std::uint8_t problem_code, const char* why);

/// a frozen route's authored route, read by the first runtime build that needs
/// it and shared by every later runtime of that route. A standard control
/// writes the base the configured drivetrain resolves it to, so the route is
/// kept apart for a differential drivetrain and any other. A route is read again
/// when the replanning its legs resolve to changes (`leg_replan_basis`), and a
/// config change those legs do not read leaves it. Any thread may ask.
class AuthoredRouteSlot {
public:
    template <typename Build>
    std::shared_ptr<const AuthoredRoute> get(bool differential,
                                             const std::vector<ReplanSettings>& leg_basis,
                                             Build&& build) {
        std::lock_guard lock(mutex_);
        Entry& entry = routes_[differential ? 1 : 0];
        if (!entry.route || entry.leg_basis != leg_basis) {
            entry.route = build();
            entry.leg_basis = leg_basis;
        }
        return entry.route;
    }

private:
    struct Entry {
        std::shared_ptr<const AuthoredRoute> route;
        std::vector<ReplanSettings> leg_basis;
    };

    std::mutex mutex_;
    Entry routes_[2];
};

/// what the legs with their own `ReplanningConfigs` resolve to under the active
/// config, in order; empty where no leg has one or Tempo is not configured.
std::vector<ReplanSettings> leg_replan_basis(const std::vector<SegmentSpec>& segments);

}  // namespace tempo::detail
