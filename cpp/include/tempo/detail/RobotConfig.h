#pragma once

#include <array>
#include <functional>
#include <memory>
#include <numbers>
#include <optional>
#include <vector>

#include "../GamePacks.h"
#include "../MeasuredConfigs.h"
#include "../MecanumConfigs.h"
#include "../ReplanningConfigs.h"
#include "../Speed.h"
#include "../TerrainConfigs.h"
#include "../Types.h"
#include "DriveModels.h"

namespace tempo {

class TempoConfig;
class GamePack;

/// which kind of drivetrain the robot has. `Swerve` (the default) and `Mecanum`
/// are both holonomic; a mecanum plan also limits speed by direction relative to
/// the robot and shares wheel speed with turning (see `MecanumConfigs`).
/// `Differential` (tank) builds a tank-feasible trajectory and couples heading
/// to travel.
enum class DrivetrainType {
    Swerve,      ///< a swerve drivetrain, holonomic. The default.
    Mecanum,     ///< a mecanum drivetrain, holonomic, with speed limited by direction.
    Differential ///< a differential (tank) drivetrain; heading follows the direction of travel.
};

/// True when heading can be commanded independently of the direction of travel.
///
/// @param t the drivetrain kind
/// @return true for `Swerve` and `Mecanum`
inline bool is_holonomic(DrivetrainType t) { return t != DrivetrainType::Differential; }

namespace detail {

struct RobotConfig;
class LiveValues;

/// how a config built from suppliers is built again. Shared by every copy of
/// that config; internal to the live-tuning poller.
struct LiveRecipe {
    /// the settings with suppliers, which only the robot loop reads.
    std::shared_ptr<const LiveValues> settings;
    /// which of the settings' values are follower gains, one flag per value.
    std::vector<char> gain_slots;
    /// the config these answers give, without a recipe. Calls no supplier, so a
    /// helper thread can run it.
    std::function<RobotConfig(const std::vector<double>&)> build;
    /// the follower gains these answers give, empty where none are stated. Calls
    /// no supplier.
    std::function<std::optional<FollowerGains>(const std::vector<double>&)> gains;
};

/// a `TempoConfig` resolved: the values routes read and the core receives.
struct RobotConfig {
    /// replanning settings. Defaults to `ReplanSettings::defaults()`.
    ReplanSettings replan = ReplanSettings::defaults();
    /// trajectory limits routes plan with. Defaults to `TrajectoryConstraints::defaults()`.
    TrajectoryConstraints constraints = TrajectoryConstraints::defaults();
    /// follower PID gains. Defaults to `FollowerGains::defaults()`.
    FollowerGains gains = FollowerGains::defaults();
    /// Obstacle-clearance radius, the robot footprint's circumradius.
    double robot_radius_m = 0.46;
    /// exact robot-frame footprint vertices, {x, y} in meters. Empty means
    /// radius-only fallback.
    std::vector<std::array<double, 2>> footprint_vertices;
    /// the rectangular drivetrain frame `footprint_vertices` wraps and its bumpers,
    /// {length, width, front, back, left, right} in meters, as `with_frame` and
    /// `with_bumpers` state them; empty for an outline given whole. The default angular acceleration
    /// takes the chassis inertia from the bumper outline they give, else from the outline.
    std::optional<std::array<double, 6>> frame_and_bumpers_m;
    /// distance from a waypoint that counts as arrived where a leg sets none, in
    /// meters. Defaults to 0.05.
    double default_translation_tolerance_m = 0.05;
    /// heading error that counts as arrived where a leg sets none, in radians.
    /// Defaults to 3 degrees.
    double default_rotation_tolerance_rad = 3.0 * (std::numbers::pi / 180.0);
    /// the drivetrain kind. Defaults to `DrivetrainType::Swerve`.
    DrivetrainType drivetrain_type = DrivetrainType::Swerve;
    /// track width (m); meaningful only for a Differential drivetrain, it feeds the
    /// tank-feasible trajectory and supplies Control::standard() from config.
    double track_width_m = 0.0;
    /// Chassis max angular velocity (rad/s) as configured; 0 = unset. For holonomic
    /// drives the planner slew-limits the reference heading to it, so a face-travel
    /// reversal at a sharp node (e.g. a tight back-and-forth auto) or an uncapped rotation
    /// keyframe ramps at a trackable rate instead of stepping; heading feedback adds to
    /// that rate and may pass it, up to the turn rate the drivetrain's free speed gives.
    /// Unset, routes take full speed over the largest module offset; positive
    /// infinity, like any rate above the drivetrain's ceiling, plans and runs at that
    /// ceiling, and leaves the turn uncapped only where the config has no drive
    /// model. Ignored for differential (heading coupled to
    /// travel). Mirrors the Java/Python field.
    double max_angular_velocity_rad_s = 0.0;
    /// sensor + actuation latency (s) the time-controlled follower leads its feedforward
    /// by; 0 = none. Cancels the residual along-track lag (~v·latency) left after the
    /// half-tick midpoint correction, so the robot sits on the commanded position. Set to
    /// the robot's measured control latency. Mirrors the Java/Python field.
    double follower_latency_s = 0.0;
    /// whether `follower_latency_s` is the drive model's estimate, with no
    /// `with_lag(...)` stated and no calibrated lag. A route starts on an estimate and
    /// leads by the lag it measures on the drivetrain once that reads more than half a loop
    /// longer. A stated or calibrated latency is kept as it is. Mirrors the Java/Python field.
    bool follower_latency_estimated = false;
    /// whether `follower_latency_s` is the lag of the measured limits, with no
    /// `with_lag(...)` stated. On a swerve drive the follower then leads the direction
    /// of its feedforward by the measured steering lag; a stated latency leads speed and
    /// direction alike, whatever its value. Mirrors the Java/Python field.
    bool follower_latency_calibrated = false;
    /// how many future planning units every route keeps ready while driving; a
    /// Composer can override inline with `.preplan_ahead(n)` for one route. Set by
    /// `PlanningConfigs::preplan_ahead(n)`.
    int preplan_ahead = 2;
    /// whether plans and route builds run on Tempo's helper threads (true) or in
    /// the robot loop that needs them (false), as
    /// `PlanningConfigs::in_background` stated it; empty where the config
    /// leaves it to Tempo, which plans on the helper threads.
    std::optional<bool> background_planning;
    /// whether Tempo builds registered autos as it is configured and plans the
    /// chosen auto on each disabled loop (`PlanningConfigs::warm_while_disabled`).
    bool warm_while_disabled = true;
    /// per-terrain cross-speed caps applied when a segment opts into crossing a
    /// terrain via `Composer::cross(...)`. Empty (the default) = cross every
    /// terrain at full speed. See `TerrainConfigs`.
    TerrainConfigs terrain;
    /// hardware-derived configs retain their module model; empty for bare constraints.
    std::optional<ModuleModel> module_config;
    /// Robot mass (kg) as configured from hardware; 0 if built from bare constraints.
    double robot_mass_kg = 0.0;
    /// module offsets {x, y} from robot center (m); empty if built from bare constraints.
    std::vector<std::array<double, 2>> module_offsets_m;
    /// tank hardware retained for per-preset constraint derivation.
    std::optional<DifferentialModel> differential_config;
    /// Chassis angular acceleration (rad/s^2) as configured; zero = unset, which routes
    /// plan and run at the chassis torque over its estimated moment of inertia.
    /// Positive infinity, like any limit above the drivetrain's ceiling, plans and runs
    /// at that ceiling, and leaves the turn rate free to step only where the config
    /// has no drive model.
    double max_angular_acceleration_rad_s2 = 0.0;
    /// Preferred gap beyond the physical body, in meters; zero disables it.
    double obstacle_margin_m = 0.10;
    /// the mecanum settings; see `MecanumSettings`.
    using Mecanum = MecanumSettings;
    /// the mecanum settings of a `Mecanum` drivetrain, empty for swerve and tank.
    /// Set them on `MecanumConfigs`.
    std::optional<Mecanum> mecanum;
    /// the limits measured on the robot (`MeasuredConfigs`), empty where
    /// none were given or nothing was measured. Routes read them through the
    /// route config's `measured` block.
    std::optional<MeasuredConfigs> measured_limits;

    /// the shipped pack given to `with_game_pack`, loaded when the config is
    /// installed. With this and `selected_game_pack` both empty, Tempo uses
    /// deploy/tempo/game.toml, then the bundled pack for the season.
    std::optional<GamePacks::Id> bundled_pack;
    /// the loaded pack given to `with_game_pack`, or null.
    std::shared_ptr<GamePack> selected_game_pack;

    /// set when a setting was given a supplier: Tempo samples the suppliers at 5 Hz and installs a rebuilt
    /// config when one answers something new. Internal; empty for a config of
    /// plain numbers.
    std::shared_ptr<LiveRecipe> live;
    /// the supplier answers this config was built from, which the live poller
    /// compares with the current ones. Each config holds its own, so one read
    /// back and installed again follows whatever the suppliers answer by then.
    std::vector<double> live_sampled;

    /// True when a differential/tank drivetrain was configured.
    ///
    /// @return true for `DrivetrainType::Differential`
    bool is_differential() const { return drivetrain_type == DrivetrainType::Differential; }

    /// True when the config retains four modules' hardware parameters.
    ///
    /// @return true for a config built from swerve module hardware
    bool has_module_physics() const {
        return module_config.has_value() && module_offsets_m.size() == 4;
    }

    /// this config as a `TempoConfig` that resolves to exactly these values, for
    /// tests and tools that state resolved values no setter can.
    operator TempoConfig() const;
};

/// the limits speed level `level` resolves to under `config`.
///
/// @param level the speed level
/// @param config the resolved config
/// @return the constraints for that level
TrajectoryConstraints speed_of(Speed level, const RobotConfig& config);

/// `config` resolved.
///
/// @param config the config
/// @return its resolved values
/// @throws std::invalid_argument, std::logic_error if the config is incomplete
RobotConfig resolve(const TempoConfig& config);

}  // namespace detail
}  // namespace tempo
