#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "../GamePack.h"
#include "../RobotFootprint.h"
#include "../TempoConfig.h"
#include "CoreMath.h"
#include "LiveValues.h"
#include "RobotConfig.h"

namespace tempo::detail {

/// resolves a `TempoConfig`: refuses a config missing a drivetrain, an outline or
/// limits, and derives everything left out (constraints, replan threshold,
/// follower latency, footprint). A live config keeps a shared copy of its
/// assembler to rebuild from.
class ConfigAssembler {
public:
    explicit ConfigAssembler(const TempoConfig& config) {
        const char* drivetrains[3];
        std::size_t count = 0;
        if (config.module_) drivetrains[count++] = "with_module";
        if (config.tank_) drivetrains[count++] = "with_tank";
        if (config.mecanum_) drivetrains[count++] = "with_mecanum";
        if (count == 0) {
            throw std::invalid_argument(
                "TempoConfig needs one drivetrain: with_module, with_tank or with_mecanum");
        }
        if (count > 1) {
            throw std::invalid_argument(std::string("TempoConfig takes one drivetrain; got ")
                                        + drivetrains[0] + " and " + drivetrains[1]);
        }
        bundled_pack_ = config.bundled_pack_;
        selected_game_pack_ = config.loaded_pack_;
        live_ = config.live_;
        if (config.gains_) gains_ = config.gains_;
        translation_tol_ = config.translation_tolerance_;
        rotation_tol_ = config.rotation_tolerance_;
        if (config.obstacle_margin_) obstacle_margin_m_ = config.obstacle_margin_;
        if (config.terrain_) {
            terrain_ = *config.terrain_;
            live_.add_all(config.terrain_->live_);
        }
        if (config.lag_s_) {
            stated_lag_s_ = config.lag_s_;
            follower_latency_explicit_ = true;
        }
        if (!config.module_offsets_m_.empty()) {
            num_modules_ = static_cast<int>(config.module_offsets_m_.size());
            module_offsets_m_ = config.module_offsets_m_;
        }
        if (config.module_) {
            drivetrain_type_ = DrivetrainType::Swerve;
            module_ = config.module_->model();
            if (!config.module_->live_.empty()) {
                live_module_ = *config.module_;
                live_.add_all(config.module_->live_);
            }
            mass_kg_ = config.mass_kg_;
        } else if (config.tank_) {
            if (!(config.mass_kg_ > 0.0)) {
                throw std::invalid_argument("TempoConfig needs with_mass beside with_tank");
            }
            const DifferentialModel model = config.tank_->model();
            constraints_ = model.derive_constraints(config.mass_kg_);
            constraints_from_differential_ = true;
            differential_ = model;
            differential_mass_kg_ = config.mass_kg_;
            drivetrain_type_ = DrivetrainType::Differential;
            track_width_m_ = model.track_width_m();
        } else {
            drivetrain_type_ = DrivetrainType::Mecanum;
            mecanum_ = config.mecanum_->settings_;
        }
        apply_outline(config);
        if (config.limits_) {
            trajectory_config_ = config.limits_;
            live_.add_all(config.limits_->live_);
            if (drivetrain_type_ != DrivetrainType::Swerve) {
                // these drivetrains carry the angular limits in their constraints
                const auto finite = [](const double* value) {
                    (void)LimitsConfigs::require_finite_angular(*value);
                };
                live_.check_with("limits.max_angular_velocity", finite);
                live_.check_with("limits.max_angular_acceleration", finite);
            }
            if (drivetrain_type_ == DrivetrainType::Swerve) {
                if (const auto& source = config.limits_->max_angular_velocity_rad_s_) {
                    max_angular_velocity_rad_s_ = [source] {
                        return LimitsConfigs::require_angular_velocity(source());
                    };
                }
                if (const auto& source = config.limits_->max_angular_acceleration_rad_s2_) {
                    max_angular_acceleration_rad_s2_ = [source] {
                        return LimitsConfigs::require_angular_acceleration(source());
                    };
                }
            }
        }
        if (config.replanning_) {
            replanning_ = *config.replanning_;
            replan_scale_ = config.replanning_->scale_;
            live_.add_all(config.replanning_->live_);
        }
        if (config.measured_) apply_measured(*config.measured_);
        if (config.planning_) {
            background_planning_ = config.planning_->background_;
            warm_while_disabled_ = config.planning_->warm_;
            preplan_ahead_ = config.planning_->preplan_ahead_;
        }
    }

    /// resolve a config and, when a setting was given a supplier, the recipe the
    /// live poller rebuilds it with.
    RobotConfig assemble() const {
        if (live_.empty()) return resolve();
        auto self = std::make_shared<const ConfigAssembler>(*this);
        // every supplier read once, here on the caller's thread; what resolves
        // reads these answers, as a rebuild on a helper thread reads its own.
        std::vector<double> sampled = live_.sample();
        auto said = std::make_shared<std::set<std::string>>();
        auto recipe = std::make_shared<LiveRecipe>();
        recipe->settings = std::shared_ptr<const LiveValues>(self, &self->live_);
        recipe->gain_slots = self->live_.gain_slots();
        recipe->build = [self, said](const std::vector<double>& answers) {
            LiveWarningScope warnings(*said);
            LiveAnswers scope(self->live_, answers);
            return self->resolve();
        };
        recipe->gains = [self](const std::vector<double>& answers) -> std::optional<FollowerGains> {
            if (!self->gains_) return std::nullopt;
            LiveAnswers scope(self->live_, answers);
            return self->gains_();
        };
        RobotConfig cfg = recipe->build(sampled);
        cfg.live = std::move(recipe);
        cfg.live_sampled = std::move(sampled);
        return cfg;
    }

private:
    void apply_outline(const TempoConfig& config) {
        if (config.footprint_ && (config.frame_m_ || config.bumpers_)) {
            throw std::logic_error(
                "TempoConfig takes with_footprint or with_frame with with_bumpers, not both");
        }
        if (config.bumpers_ && !config.frame_m_) {
            throw std::logic_error("TempoConfig needs with_frame beside with_bumpers");
        }
        if (config.footprint_) {
            use_footprint(*config.footprint_);
        } else if (config.frame_m_) {
            const BumperConfigs bumpers = config.bumpers_.value_or(BumperConfigs{});
            use_footprint(RobotFootprint::framed(
                (*config.frame_m_)[0], (*config.frame_m_)[1], bumpers.front_m(), bumpers.back_m(),
                bumpers.left_m(), bumpers.right_m(), bumpers.resolved_corners()));
        }
    }

    void use_footprint(const RobotFootprint& footprint) {
        robot_radius_m_ = footprint.circumradius_m();
        std::vector<std::array<double, 2>> outline;
        for (const auto& v : GeometryAccess::vertices(footprint)) outline.push_back({v.x_m, v.y_m});
        footprint_vertices_ = std::move(outline);
        frame_and_bumpers_m_ = GeometryAccess::frame_and_bumpers_m(footprint);
    }

    void apply_measured(const MeasuredConfigs& measured) {
        // the check from_json makes on a file: the core refuses a curve that
        // starts at no acceleration, and points may be added in any order
        const auto& curve = measured.acceleration();
        const auto slowest = std::min_element(
            curve.begin(), curve.end(),
            [](const auto& a, const auto& b) { return a[0] < b[0]; });
        if (slowest != curve.end() && (*slowest)[1] <= 0.0) {
            throw std::invalid_argument(
                "[Tempo] measured.acceleration: the slowest point needs a positive acceleration");
        }
        if (!measured.is_empty()) measured_ = measured;
    }

    // every supplier read once, so the values one config holds belong together.
    RobotConfig resolve() const {
        RobotConfig cfg;
        cfg.bundled_pack = bundled_pack_;
        cfg.selected_game_pack = selected_game_pack_;
        const std::optional<ReplanSettings> replan =
            replanning_ ? std::optional<ReplanSettings>(replanning_->settings()) : std::nullopt;
        if (replan) cfg.replan = *replan;
        // a module with suppliers is read again, so what it derives follows them.
        const std::optional<ModuleModel> module =
            live_module_ ? std::optional<ModuleModel>(live_module_->model()) : module_;
        if (gains_) {
            cfg.gains = gains_();
            TempoConfig::require_finite_gains(cfg.gains);
        }
        if (terrain_) cfg.terrain = terrain_->resolved();
        if (robot_radius_m_) {
            cfg.robot_radius_m = *robot_radius_m_;
        } else if (!module_offsets_m_.empty()) {
            // the farthest module plus 0.08 m, as the Java and Python builders derive it, with
            // the core's correctly rounded hypot so all three hand the planner the same bits.
            double farthest_m = 0.0;
            for (const auto& offset : module_offsets_m_) {
                farthest_m = std::max(farthest_m, core_hypot(offset[0], offset[1]));
            }
            cfg.robot_radius_m = farthest_m + 0.08;
        } else {
            throw std::logic_error(
                "TempoConfig needs the robot's outline: with_frame, with_footprint or"
                " with_module_offsets");
        }
        if (footprint_vertices_) {
            cfg.footprint_vertices = *footprint_vertices_;
            cfg.frame_and_bumpers_m = frame_and_bumpers_m_;
        }
        if (translation_tol_ || rotation_tol_) {
            const double translation = translation_tol_
                ? translation_tol_() : cfg.default_translation_tolerance_m;
            const double rotation = rotation_tol_
                ? rotation_tol_() : cfg.default_rotation_tolerance_rad;
            TempoConfig::require_tolerances(translation, rotation);
            cfg.default_translation_tolerance_m = translation;
            cfg.default_rotation_tolerance_rad = rotation;
        }

        // the drivetrain-derived set first, so limits that name only a speed
        // ceiling can keep the acceleration and cornering limits that came out of
        // the hardware model.
        std::optional<TrajectoryConstraints> hardware;
        if (constraints_) {
            hardware = constraints_from_differential_ ? measured_over(*constraints_) : *constraints_;
        } else if (module && mass_kg_ > 0.0 && !module_offsets_m_.empty()) {
            hardware = measured_over(module->derive_constraints(mass_kg_, num_modules_));
        }
        const bool swerve = drivetrain_type_ == DrivetrainType::Swerve;
        // angular limits alone leave a swerve drive's linear limits to its hardware.
        if (trajectory_config_ && (trajectory_config_->states_linear() || (!swerve && hardware))) {
            cfg.constraints = trajectory_config_->resolve_against(hardware, swerve);
        } else if (hardware) {
            cfg.constraints = *hardware;
        } else {
            throw std::logic_error(
                "TempoConfig needs limits to plan with: with_limits, or with_module with"
                " with_mass and with_module_offsets, or with_tank");
        }
        if (module && mass_kg_ > 0.0 && !module_offsets_m_.empty()) {
            cfg.module_config = module;
            cfg.robot_mass_kg = mass_kg_;
            cfg.module_offsets_m = module_offsets_m_;
        }
        if (differential_) {
            cfg.differential_config = differential_;
            cfg.robot_mass_kg = differential_mass_kg_;
        }
        cfg.drivetrain_type = drivetrain_type_;
        if (drivetrain_type_ == DrivetrainType::Mecanum) {
            cfg.mecanum = mecanum_ ? *mecanum_ : MecanumSettings{};
        }
        cfg.measured_limits = measured_;
        cfg.preplan_ahead = preplan_ahead_;
        cfg.background_planning = background_planning_;
        cfg.warm_while_disabled = warm_while_disabled_;
        cfg.obstacle_margin_m = TempoConfig::require_margin(obstacle_margin_m_());
        cfg.replan = resolve_replanning(cfg, replan);
        cfg.track_width_m = track_width_m_;
        cfg.max_angular_velocity_rad_s = max_angular_velocity_rad_s_();
        cfg.max_angular_acceleration_rad_s2 = max_angular_acceleration_rad_s2_();
        // Follower feedforward lead: a stated with_lag(...) wins, then a measured lag;
        // otherwise seed it from the same hardware model the constraints came from (so the
        // tracking controller isn't blind to the robot).
        if (follower_latency_explicit_) {
            cfg.follower_latency_s = stated_lag_s_();
        } else if (measured_ && !std::isnan(measured_->lag_s())) {
            cfg.follower_latency_s = measured_->lag_s();
        } else if (module && mass_kg_ > 0.0 && !module_offsets_m_.empty()) {
            cfg.follower_latency_s = module->derive_feedforward_latency(mass_kg_, num_modules_);
        } else if (differential_) {
            cfg.follower_latency_s = differential_->derive_feedforward_latency(differential_mass_kg_);
        } else {
            cfg.follower_latency_s = 0.0;
        }
        const bool calibrated_lag = measured_ && !std::isnan(measured_->lag_s());
        cfg.follower_latency_estimated = !follower_latency_explicit_ && !calibrated_lag;
        cfg.follower_latency_calibrated = !follower_latency_explicit_ && calibrated_lag;
        return cfg;
    }

    // the derived constraints with the measured top speed and planning acceleration in place
    // of the motor model's; a limit the team states still applies over them.
    TrajectoryConstraints measured_over(const TrajectoryConstraints& derived) const {
        if (!measured_) return derived;
        TrajectoryConstraints out = derived;
        const double velocity = measured_->max_velocity_mps();
        const double acceleration = measured_->planning_acceleration_mps2();
        if (!std::isnan(velocity)) out.max_velocity_mps = velocity;
        if (!std::isnan(acceleration)) out.max_acceleration_mps2 = acceleration;
        return out;
    }

    /// Derive the replanning threshold from arrival tolerance and robot size.
    ReplanSettings resolve_replanning(const RobotConfig& cfg,
                                      const std::optional<ReplanSettings>& replan) const {
        ReplanSettings r = replan ? *replan : ReplanSettings{};
        if (replan_scale_ || !replan) {
            double derived = std::max(3.0 * cfg.default_translation_tolerance_m,
                                      0.4 * cfg.robot_radius_m);
            r.tracking_error_threshold_m = derived * (replan_scale_ ? *replan_scale_ : 1.0);
        }
        return r;
    }

    std::optional<GamePacks::Id> bundled_pack_;
    std::shared_ptr<GamePack> selected_game_pack_;
    std::optional<ReplanningConfigs> replanning_;
    // empty until a gains setting names them.
    std::function<FollowerGains()> gains_;
    // the suppliers among the settings, sampled to tell when a live config changed.
    LiveValues live_;
    std::optional<TerrainConfigs> terrain_;
    std::optional<double> robot_radius_m_;
    std::optional<std::vector<std::array<double, 2>>> footprint_vertices_;
    std::optional<std::array<double, 6>> frame_and_bumpers_m_;
    std::function<double()> translation_tol_;
    std::function<double()> rotation_tol_;
    std::optional<TrajectoryConstraints> constraints_;
    // whether `constraints_` came from the differential drive's hardware model.
    bool constraints_from_differential_ = false;
    // the limits measured on the robot, empty where none or nothing was measured.
    std::optional<MeasuredConfigs> measured_;
    // kept unresolved: resolving it needs the hardware-derived set.
    std::optional<LimitsConfigs> trajectory_config_;
    std::optional<ModuleModel> module_;
    // the module as given, kept where a supplier answers one of its settings.
    std::optional<ModuleConfigs> live_module_;
    std::vector<std::array<double, 2>> module_offsets_m_;
    std::optional<DifferentialModel> differential_;
    double differential_mass_kg_ = 0.0;
    double mass_kg_ = 0.0;
    int num_modules_ = 4;
    DrivetrainType drivetrain_type_ = DrivetrainType::Swerve;
    std::optional<MecanumSettings> mecanum_;
    int preplan_ahead_ = 2;
    std::optional<bool> background_planning_;
    bool warm_while_disabled_ = true;
    std::function<double()> obstacle_margin_m_ = [] { return 0.10; };
    std::optional<double> replan_scale_;
    double track_width_m_ = 0.0;
    std::function<double()> max_angular_velocity_rad_s_ = [] { return 0.0; };
    std::function<double()> max_angular_acceleration_rad_s2_ = [] { return 0.0; };
    std::function<double()> stated_lag_s_;
    bool follower_latency_explicit_ = false;
};

inline RobotConfig resolve(const TempoConfig& config) {
    if (config.resolved_) {
        if (config.has_settings()) {
            throw std::logic_error(
                "[Tempo] the config Tempo::config() reads back takes no with_ calls; change the"
                " TempoConfig it was written from");
        }
        return *config.resolved_;
    }
    return ConfigAssembler(config).assemble();
}

inline RobotConfig::operator TempoConfig() const {
    TempoConfig out;
    out.resolved_ = std::make_shared<const RobotConfig>(*this);
    return out;
}

}  // namespace tempo::detail

namespace tempo {

inline TempoConfig& TempoConfig::with_game_pack(GamePack&& pack) & {
    if (pack.handle() == nullptr) {
        throw std::invalid_argument("with_game_pack got an empty GamePack, one that was moved from");
    }
    loaded_pack_ = std::make_shared<GamePack>(std::move(pack));
    bundled_pack_.reset();
    return *this;
}

}  // namespace tempo
