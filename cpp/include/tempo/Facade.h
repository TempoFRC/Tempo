#pragma once

#include <concepts>
#include <filesystem>
#include <memory>
#include <functional>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>

#include "Alliance.h"
#include "Bias.h"
#include "GamePack.h"
#include "TempoConfig.h"
#include "tempo/CommandRegistry.h"

namespace tempo {

class Composer;
class TempoAuto;

namespace detail {
struct BuildInputs;
/// Capture the config, alliance check and game pack on the robot loop for a
/// route build on a helper thread (internal/BuildInputs.h).
std::shared_ptr<const BuildInputs> capture_build_inputs();
bool poll_live_config_now();
struct LiveConfigLoop;
/// the game pack `Tempo::pack()` answers, as the shared pointer that owns it,
/// so a runtime can name its pack by ownership (internal/BuildInputs.h).
std::shared_ptr<GamePack> active_pack_owner();
/// the alliance a route plans for now (internal/AllianceSource.h).
Alliance live_alliance();

/// the `is_red_alliance` argument of `configure`: a function, function
/// pointer, lambda or `std::function` answering true on red. With no default
/// constructor and no conversion from a subsystem pointer, `{}` and `{this}`
/// in that position bind to the requirements of `tempo::wpi::configure`. A
/// null or empty function stays empty until `require` refuses it.
class AllianceCheck {
public:
    template <class F>
        requires(!std::same_as<std::remove_cvref_t<F>, AllianceCheck>
                 && std::constructible_from<std::function<bool()>, F>)
    AllianceCheck(F&& is_red_alliance) : check_(std::forward<F>(is_red_alliance)) {}

    /// @param caller the `configure` named in the refusal
    /// @return the function
    /// @throws std::invalid_argument if the function is null or empty
    std::function<bool()> require(const char* caller) &&;

private:
    std::function<bool()> check_;
};

/// the drivetrain callbacks of the core `Tempo::configure` forms.
template <class GetPose, class ResetPose, class GetRobotRelativeSpeeds, class DriveRobotRelative>
concept DrivetrainCallbacks =
    std::invocable<GetPose&> && PoseLike<std::remove_cvref_t<std::invoke_result_t<GetPose&>>>
    && std::invocable<ResetPose&, const std::remove_cvref_t<std::invoke_result_t<GetPose&>>&>
    && std::invocable<GetRobotRelativeSpeeds&>
    && SpeedsLike<typename supplied<
        std::remove_cvref_t<std::invoke_result_t<GetRobotRelativeSpeeds&>>>::type>
    && SpeedsConsumer<DriveRobotRelative>;

/// a team's drivetrain callbacks as the core reads them. An empty callback
/// stays empty, for `Tempo::configure` to refuse.
struct DrivetrainIo {
    std::function<Pose2d()> pose;
    std::function<void(const Pose2d&)> reset_pose;
    std::function<std::optional<RobotSpeeds>()> measured;
    std::function<void(const RobotSpeeds&)> drive;
};

template <class GetPose, class ResetPose, class GetRobotRelativeSpeeds, class DriveRobotRelative>
DrivetrainIo drivetrain_io(GetPose get_pose, ResetPose reset_pose,
                           GetRobotRelativeSpeeds get_robot_relative_speeds,
                           DriveRobotRelative drive_robot_relative) {
    using P = std::remove_cvref_t<std::invoke_result_t<GetPose&>>;
    DrivetrainIo io;
    if (!empty_callable(get_pose)) {
        io.pose = [get_pose = std::move(get_pose)]() mutable { return pose_of(get_pose()); };
    }
    if (!empty_callable(reset_pose)) {
        io.reset_pose = [reset_pose = std::move(reset_pose)](const Pose2d& p) mutable {
            reset_pose(make_pose<P>(p));
        };
    }
    if (!empty_callable(get_robot_relative_speeds)) {
        io.measured = [speeds = std::move(get_robot_relative_speeds)]() mutable
            -> std::optional<RobotSpeeds> { return measured_speeds_of(speeds()); };
    }
    io.drive = speeds_consumer(std::move(drive_robot_relative));
    return io;
}
}  // namespace detail

/// static entry point: holds the active config + game pack so the Composer and
/// TempoAuto can reach them the way the Java/Python `Tempo` facade does.
///
/// The game pack is the one in the config, then the one a test gave
/// `use_game_pack_for_testing`, then deploy/tempo/game.toml, then the bundled default
/// for the artifact's WPILib year. WPILib builds resolve the deploy directory through
/// the season's filesystem API; core-only builds use src/main/deploy relative to the
/// working directory.
class Tempo {
public:
    /// install the config alone, for tests and tools that plan without
    /// driving: resolve the startup pack and bake its plan graph for both
    /// alliances. A refused bake prints a diagnostic; each route can build the
    /// graph it needs. Robot code calls the five-argument form below, or the
    /// WPILib adapter's `tempo::wpi::configure(...)`, which also wire the
    /// drivetrain.
    ///
    /// @param config the config to plan with; Tempo keeps its own copy
    /// @throws std::invalid_argument, std::logic_error if the config is incomplete;
    ///     nothing is installed then
    /// @throws std::runtime_error if the game pack cannot be loaded
    static void configure(const TempoConfig& config);
    /// install the config as the one-argument form does, reading the alliance
    /// from `is_red_alliance` instead of the Driver Station: true means the
    /// robot is on red, false means blue. A route written for blue is mirrored
    /// when it answers true, one written for red when it answers false, and a
    /// neutral route never is. It is read as a route warms and as it starts. A
    /// later `configure` without one goes back to the Driver Station.
    ///
    /// ```cpp
    /// tempo::Tempo::configure(config, [] { return true; });
    /// ```
    ///
    /// @param config the config to plan with
    /// @param is_red_alliance answers whether the robot is on the red alliance
    /// @throws std::invalid_argument if `is_red_alliance` is null or empty;
    ///     nothing is installed then
    /// @throws std::runtime_error if the game pack cannot be loaded
    static void configure(const TempoConfig& config, detail::AllianceCheck is_red_alliance);
    /// the season game pack bundled with the library, freshly parsed.
    ///
    /// @return a new copy of this artifact's default pack, ignoring deploy
    ///     files
    static GamePack bundled_game_pack();

    /// whether `configure` has completed successfully.
    ///
    /// @return true once a config and a pack are installed
    static bool is_ready();
    /// the installed config.
    ///
    /// @return the active config
    /// @throws std::logic_error if `configure` has not been called
    static const detail::RobotConfig& config();
    /// the active game pack.
    ///
    /// @return the active pack, borrowed
    /// @throws std::logic_error if `configure` has not been called
    static GamePack& pack();

    /// start a fluent Composer at a WPILib Pose2d. Requires configure() first.
    ///
    /// @param start_pose where the route starts, in the route's alliance frame
    /// @return a new Composer starting at `start_pose`
    /// @throws std::logic_error if `configure` has not been called
    template <detail::PoseLike P>
    static Composer composer(const P& start_pose);


    /// drive from wherever the robot is to `target`: point-to-point. `target`
    /// is a WPILib Pose2d, arriving facing its heading, or a WPILib
    /// Translation2d, with no heading required there; either may be followed
    /// by a Bias. This starts a Composer with no start pose; chain more legs
    /// and options as on any route. Each run reads the robot's pose as it
    /// starts and plans from there, so the same route works from a teleop
    /// button and as a step of a Setlist, which never drives to its start
    /// first. A function answering `std::optional` of either is read as the
    /// route's command starts; see `Composer::to`.
    ///
    /// ```cpp
    /// driver.A().WhileTrue(tempo::wpi::command(Tempo::to(kBranchG)));
    /// ```
    ///
    /// Fixed targets are authored in the route's alliance frame and mirror
    /// like any waypoint; a target a function answers as the run starts is in
    /// the field frame and never mirrors. The route has no pose to reset
    /// odometry to, so `reset_odometry(true)` fails as it freezes. The first
    /// leg starts at the robot's heading. A `speed(...)` or `limits(...)`
    /// before the route's next `to(...)` applies to this first leg too:
    /// `Tempo::to(kHub).limits(2, 6, 8)` drives to the hub within those limits.
    ///
    /// @param args the target: a WPILib Pose2d or Translation2d in the route's
    ///     alliance frame, optionally followed by a Bias; or a function
    ///     answering `std::optional` of either, in the field frame
    /// @return a new Composer with no start pose and one leg to the target
    template <class... Args>
        requires detail::AuthoredGeometry<Args...>
    static Composer to(Args&&... args);
    /// drive from wherever the robot is to (x, y), with no heading required
    /// there.
    ///
    /// @param x the target's x, in meters, in the route's alliance frame
    /// @param y the target's y, in meters, in the route's alliance frame
    /// @return a new Composer with no start pose and one leg to the point
    static Composer to(double x, double y);
    /// drive from wherever the robot is to (x, y), arriving facing
    /// `heading_rad`.
    ///
    /// @param x the target's x, in meters, in the route's alliance frame
    /// @param y the target's y, in meters, in the route's alliance frame
    /// @param heading_rad the heading to arrive facing, in radians
    /// @return a new Composer with no start pose and one leg to the pose
    static Composer to(double x, double y, double heading_rad);
    /// drive from wherever the robot is to (x, y), with the curve through the
    /// target shaped by `bias`.
    ///
    /// @param x the target's x, in meters, in the route's alliance frame
    /// @param y the target's y, in meters, in the route's alliance frame
    /// @param bias the curve's direction and reach at the target
    /// @return a new Composer with no start pose and one leg to the point
    static Composer to(double x, double y, const Bias& bias);
    /// drive from wherever the robot is to (x, y), arriving facing
    /// `heading_rad`, with the curve through the target shaped by `bias`.
    ///
    /// @param x the target's x, in meters, in the route's alliance frame
    /// @param y the target's y, in meters, in the route's alliance frame
    /// @param heading_rad the heading to arrive facing, in radians
    /// @param bias the curve's direction and reach at the target
    /// @return a new Composer with no start pose and one leg to the pose
    static Composer to(double x, double y, double heading_rad, const Bias& bias);

    /// set Tempo up for a robot without the command scheduler, in one call:
    /// install `config` as `configure(config)` does, then wire the drivetrain.
    /// The callbacks say where the robot is (a function answering a WPILib
    /// Pose2d), how to reset odometry (at the start of a route authored with
    /// `reset_odometry(true)`), how fast the drivetrain is measured to be
    /// moving, and how to drive at robot-relative WPILib chassis speeds.
    /// Command-based robots call the WPILib adapter's
    /// `tempo::wpi::configure(...)`, which takes the same arguments and the
    /// drive subsystem.
    ///
    /// `get_robot_relative_speeds` answers WPILib chassis speeds, or a
    /// `std::optional` of them that is empty where none are measured. A route's
    /// first command, and the first after an arrive_with hand-off, steps from
    /// the measured motion within the leg's limits instead of from rest.
    /// Speeds with a non-finite component report nothing.
    ///
    /// @param get_pose returns the robot's current field-frame pose
    /// @param reset_pose resets the pose estimator to a field-frame pose
    /// @param get_robot_relative_speeds answers the drivetrain's measured
    ///     robot-relative speeds
    /// @param drive_robot_relative applies robot-relative chassis speeds; zero
    ///     speeds stop the robot
    /// @param config the robot's config, such as a `TempoConfig{}` chain
    /// @throws std::invalid_argument if any callback is empty; nothing is
    ///     installed then
    /// @throws std::runtime_error if the game pack cannot be loaded
    template <class GetPose, class ResetPose, class GetRobotRelativeSpeeds,
              class DriveRobotRelative>
        requires detail::DrivetrainCallbacks<GetPose, ResetPose, GetRobotRelativeSpeeds,
                                             DriveRobotRelative>
    static void configure(GetPose get_pose, ResetPose reset_pose,
                          GetRobotRelativeSpeeds get_robot_relative_speeds,
                          DriveRobotRelative drive_robot_relative, const TempoConfig& config) {
        configure_drivetrain(detail::drivetrain_io(std::move(get_pose), std::move(reset_pose),
                                                   std::move(get_robot_relative_speeds),
                                                   std::move(drive_robot_relative)),
                             config, {});
    }
    /// the five-argument form, reading the alliance from `is_red_alliance`
    /// instead of the Driver Station: true means the robot is on red, false
    /// means blue. A later `configure` without one goes back to the Driver
    /// Station.
    ///
    /// @param get_pose returns the robot's current field-frame pose
    /// @param reset_pose resets the pose estimator to a field-frame pose
    /// @param get_robot_relative_speeds answers the drivetrain's measured
    ///     robot-relative speeds
    /// @param drive_robot_relative applies robot-relative chassis speeds; zero
    ///     speeds stop the robot
    /// @param config the robot's config, such as a `TempoConfig{}` chain
    /// @param is_red_alliance answers whether the robot is on the red alliance
    /// @throws std::invalid_argument if any callback or `is_red_alliance` is
    ///     null or empty; nothing is installed then
    /// @throws std::runtime_error if the game pack cannot be loaded
    template <class GetPose, class ResetPose, class GetRobotRelativeSpeeds,
              class DriveRobotRelative>
        requires detail::DrivetrainCallbacks<GetPose, ResetPose, GetRobotRelativeSpeeds,
                                             DriveRobotRelative>
    static void configure(GetPose get_pose, ResetPose reset_pose,
                          GetRobotRelativeSpeeds get_robot_relative_speeds,
                          DriveRobotRelative drive_robot_relative, const TempoConfig& config,
                          detail::AllianceCheck is_red_alliance) {
        std::function<bool()> check = std::move(is_red_alliance).require("Tempo::configure");
        configure_drivetrain(detail::drivetrain_io(std::move(get_pose), std::move(reset_pose),
                                                   std::move(get_robot_relative_speeds),
                                                   std::move(drive_robot_relative)),
                             config, std::move(check));
    }
    /// one loop of the auto `start()` began; call it from `RobotPeriodic`.
    /// One auto runs at a time, and a second `start()` ends the first.
    /// An auto that finishes ends here. A hook or route that throws ends its
    /// auto, interrupted, and the exception leaves this call. While the robot
    /// is disabled it pre-plans the auto picked on a `TempoAutos` chooser.
    static void update();
    /// end the auto `start()` began, interrupted; call it from `DisabledInit`.
    static void stop();

    /// named robot extensions referenced by CommandEffect::set("Name").
    ///
    /// @return the process-wide extension registry
    static ExtensionRegistry& extensions();
    /// per-command footprint effect bindings (keyed by CommandHandle identity).
    ///
    /// @return the process-wide command registry
    static CommandRegistry& commands();

    /// reset all state. Test-only seam; it has no place in robot code.
    /// mirrors Java `Tempo.resetForTesting` / Python `Tempo.reset_for_testing`.
    static void reset_for_testing();

    /// plan on `pack` under a config built elsewhere, as a repo test or a
    /// simulated robot needs. Test-only seam; robot code gives the pack to
    /// `TempoConfig::with_game_pack`. Tempo keeps it until it is replaced or reset. A pack
    /// in the config wins over this one, and this one wins over a deployed or
    /// bundled pack. Mirrors Java `Tempo.useGamePackForTesting` / Python
    /// `Tempo.use_game_pack_for_testing`.
    ///
    /// @param pack the game pack to plan on; Tempo owns it from here
    static void use_game_pack_for_testing(GamePack pack);

    Tempo() = delete;

private:
    friend struct detail::GeometryAccess;
    friend class Composer;
    // the forms above, as the core reads them.
    /// start a fluent Composer. Requires configure() first.
    static Composer composer(const detail::Pose2d& start_pose);
    static Composer to(const detail::Pose2d& target);
    static Composer to(const detail::Point2d& target);
    static Composer to(const detail::Pose2d& target, const Bias& bias);
    static Composer to(const detail::Point2d& target, const Bias& bias);
    static Composer to(std::function<std::optional<detail::Pose2d>()> target);
    static Composer to(std::function<std::optional<detail::Point2d>()> target);
    static void configure_drivetrain(detail::DrivetrainIo drivetrain, const TempoConfig& config,
                                     std::function<bool()> is_red_alliance);
    // an empty `is_red_alliance` reads the Driver Station fallback.
    static void install(const TempoConfig& config, std::function<bool()> is_red_alliance);

    friend std::shared_ptr<const detail::BuildInputs> detail::capture_build_inputs();
    friend bool detail::poll_live_config_now();
    friend struct detail::LiveConfigLoop;
    friend std::shared_ptr<GamePack> detail::active_pack_owner();
    friend Alliance detail::live_alliance();

    static std::optional<detail::RobotConfig> config_;
    // the check the last `configure` was given; empty reads the fallback.
    static std::function<bool()> is_red_alliance_;
    // shared, so a route build that captured the pack keeps it alive after a
    // configure replaces it.
    static std::shared_ptr<GamePack> pack_;
    static std::shared_ptr<GamePack> installed_pack_;
};

} // namespace tempo
