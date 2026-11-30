#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "DirectScheduler.h"
#include "AutoPoses.h"
#include "AllianceFrame.h"
#include "Authoring.h"
#include "ResolvedFootprint.h"
#include "RouteConfig.h"
#include "TreeSlots.h"
#include "tempo/Facade.h"
#include "tempo/Composer.h"
#include "tempo/Setlist.h"
#include "tempo/TempoAuto.h"

namespace tempo {
struct Composer::AuthorState {
    mutable detail::AutoPoseCache cached_poses;
    AuthorState() = default;
    AuthorState(const AuthorState&) = default;
    AuthorState& operator=(const AuthorState&) = default;
    /// drops what `freeze_ahead` recorded of it.
    ~AuthorState();
    std::uint64_t authoring_id = 0;
    std::shared_ptr<const Definition> frozen;
    SegmentDefaults defaults;
    double rotation_chain_heading_rad = 0.0;
    std::optional<detail::Pose2d> start_pose;
    // the direction the first leg leaves the start pose in from rest.
    std::optional<Bias> start_bias;
    // Tempo::to(...): the route starts wherever the robot is as it runs.
    bool starts_at_live_pose = false;
    // a startless route's first to(...) opens the leg its starter drives; until the
    // next to(...), speed(...) and limits(...) reach that open leg as well as the
    // legs after it.
    bool starter_leg_pending = false;
    bool starter_leg_open = false;
    // whether freezing has compared the legs' limits with Speed::Full, which it does once
    bool limits_checked = false;
    Alliance origin_alliance = Alliance::Blue;
    std::function<Alliance()> runtime_alliance_supplier;
    // Frame identity: one shared sentinel when this route mirrors, null when it never does.
    std::shared_ptr<const void> flip_source_state;
    bool reset_odometry = false;
    // nullopt = not stated: resolved to the config default at freeze.
    std::optional<int> preplan_ahead;
    std::vector<detail::SegmentSpec> segments;
    // per leg, the Speed its limits came from, or empty for explicit limits.
    std::vector<std::optional<Speed>> speed_levels;
    // per leg, whether it has a rotation_target or an aim_target call.
    std::vector<std::pair<bool, bool>> rotation_calls;
    std::vector<std::function<uint64_t(uint64_t)>> avoid_mask_ops;
    std::vector<AvoidRegion> custom_avoid_zones;
    bool active_draft_open = false;
    std::weak_ptr<const void> active_draft_lifetime;
    // the leg named by the most recent to(...), still open so the options written
    // after it bind to it. Lives here rather than on the Composer because freezing
    // happens off the shared AuthorState, a Setlist can capture a Composer and
    // then have more legs added to it before the list is frozen.
    std::optional<uint64_t> active_draft_token;
    std::optional<Composer::SegmentDraft> active_draft;
    std::optional<uint64_t> open_leg_token;
    std::optional<Junction> open_leg_exit_junction;
    // the name named(...) gave, or empty for a route that is not a named auto.
    std::string auto_name;
    // the actions finally_do added, run in written order however the route ends.
    std::vector<std::function<void()>> finally_actions;
    // the native hooks written on this route, held for as long as it and its
    // definition live.
    std::vector<std::shared_ptr<const void>> native_hooks;
    // the freeze the Composer's one-route auto was made from.
    std::weak_ptr<const Definition> one_route_of;
};
}  // namespace tempo

namespace tempo::detail {

namespace freeze_ahead {
bool in_step();
bool is_ahead(const void* owner);
}  // namespace freeze_ahead

class ComposerAccess {
public:
    using AuthorState = Composer::AuthorState;
    static const AutoPoseCache& poses(const AuthorState& state);
    using Definition = Composer::Definition;

    static std::optional<Pose2d> start_pose(const AuthorState& state, Alliance current) {
        if (!state.start_pose) return std::nullopt;
        return resolve_alliance_frame(state.origin_alliance,
            state.runtime_alliance_supplier ? current : state.origin_alliance).pose(*state.start_pose);
    }

    static std::optional<Pose2d> end_pose(const AuthorState& state, Alliance current,
                                         bool first_route = true);

    struct RouteSection {
        detail::Pose2d authored_entry;
        detail::Point2d final_translation;
        std::optional<double> static_exit_heading_rad;
        Alliance origin_alliance = Alliance::Blue;
        std::shared_ptr<const void> flip_source_identity;
        const void* definition_identity = nullptr;
        /// the last leg's arrive_within, empty where it keeps the configured default.
        std::optional<double> exit_translation_tolerance_m;
        std::optional<double> exit_rotation_tolerance_rad;
        int leg_count = 0;
        /// the route's first leg requires no heading: its waypoint names none
        /// (`to(x, y)`) and no rotation target sits on it.
        bool entry_heading_free = false;
        /// the route starts wherever the robot is: it has no authored entry,
        /// and a Setlist never drives to it.
        bool starts_at_live_pose = false;
        /// a leg reads its target from a supplier as each run starts, on the
        /// robot loop, so the route is built then and never ahead.
        bool reads_targets_at_start = false;
        /// the through share of the arrival in force at the last waypoint, 0
        /// where it arrives stopped: a Setlist join after the route carries
        /// speed only where it is positive.
        double exit_through_fraction = 0.0;
    };

    /// an occurrence of the frozen route `value` carrying one run's own
    /// commands: the run's leg commands merge into copies of their legs, and
    /// footprint inference runs again over the merged legs with the run's
    /// whole-run commands counted, so a command's footprint is planned for
    /// wherever it runs. `value` is unchanged. Every leg `run` names must exist.
    /// Mirrors Java `RunMerge`.
    static std::shared_ptr<const void> occurrence(const std::shared_ptr<const void>& value,
                                                  const RunCommands& run);

    /// the recoveries a merged leg's single fail-case slot stands for when both
    /// the path and a run name one for that leg: the path's, then the run's.
    /// Empty for any other command.
    static std::vector<CommandHandle> recovery_members(CommandHandle command);

    /// reject a passed/entered/exited/inside condition whose id the loaded
    /// game pack does not have, with the message `Composer::run` gives.
    static void require_known_trigger_element(const Condition& when) {
        Composer::require_known_trigger_element(when);
    }

    /// Plant a wire-format timed trigger on the open leg.
    ///
    /// four of the five TimedTrigger modes are unauthorable: they mirror the
    /// Rust EventBasis enum and are evaluated at run time, but nothing in the
    /// authoring API produces them. This seam reaches their evaluators without
    /// a dead verb on Composer.
    static void plant_timed_trigger(Composer& composer, const TimedTrigger& trigger) {
        composer.leg_draft().timed_triggers.push_back(trigger);
    }

    /// Plant a command on the open leg's leg-entry hook list, the core's fired
    /// kind 0, which recorded traces carry and no public verb authors; it
    /// starts as the leg starts driving.
    static void plant_run_during(Composer& composer, CommandHandle command) {
        composer.leg_draft().run_during.push_back(command);
    }

    static std::shared_ptr<const Composer::Definition> freeze(Composer& composer) {
        return composer.freeze();
    }

    /// the legs of a frozen route, as the definition holds them.
    static const std::vector<detail::SegmentSpec>& segments(const std::shared_ptr<const void>& value) {
        return std::static_pointer_cast<const Composer::Definition>(value)->segments_;
    }
    static const std::shared_ptr<const TreeSlotLayout>& tree_layout(const TempoAuto& runtime) {
        return runtime.tree_slots_->layout();
    }
    static double entry_track_width(const std::shared_ptr<const void>& value) {
        const auto& control = segments(value).front().follow_mode;
        if (!control.is_heading_coupled()) return 0.0;
        return control.track_m() > 0.0 ? control.track_m() : Tempo::config().track_width_m;
    }
    /// The upcoming leg's limits under the current robot configuration.
    static TrajectoryConstraints entry_constraints(const std::shared_ptr<const void>& value) {
        auto definition = std::static_pointer_cast<const Composer::Definition>(value);
        if (!definition->speed_levels_.empty() && definition->speed_levels_.front()) {
            return speed_of(*definition->speed_levels_.front(), Tempo::config());
        }
        return definition->segments_.front().constraints;
    }
    /// a frozen route's finally_do actions, in written order.
    static const std::vector<std::function<void()>>& finally_actions(
            const std::shared_ptr<const void>& value) {
        return std::static_pointer_cast<const Composer::Definition>(value)->finally_actions_;
    }
    /// whether a frozen route resets odometry to its start.
    static bool resets_odometry(const std::shared_ptr<const void>& value) {
        return std::static_pointer_cast<const Composer::Definition>(value)->reset_odometry_;
    }
    /// the route as the core receives it, or empty before Tempo::configure(...).
    static std::optional<std::string> route_json(const TempoAuto& runtime) {
        return runtime.serialize_route();
    }
    /// the author state that identifies `route` to `freeze_ahead`.
    static const void* author_state(const Composer& route) { return route.author_state_.get(); }
    /// whether `route` has frozen, a step ahead of a pick's freeze included.
    static bool frozen(const Composer& route) { return route.author_state_->frozen != nullptr; }
    /// the one-route auto `route` schedules and starts.
    static std::shared_ptr<DirectAuto> direct_auto(Composer& route) { return route.direct_auto(); }
    /// the one-route auto state `route` keeps where it has made one, freezing
    /// nothing.
    static std::shared_ptr<DirectAuto> made_direct_auto(const Composer& route) {
        return route.direct_auto_;
    }
    /// the name `route` was given, empty when none.
    static const std::string& auto_name(const Composer& route) {
        return route.author_state_->auto_name;
    }
    static std::shared_ptr<AuthorState> retain(Composer& composer) {
        // a freeze a step ahead of a pick made is undone by robot code's
        // capture, which closes the open leg as it would on a route never
        // frozen; a step's own capture takes the route as it froze it.
        if (!composer.author_state_->frozen ||
            (!freeze_ahead::in_step() &&
             freeze_ahead::is_ahead(composer.author_state_.get()))) {
            composer.ensure_authorable();
            // a leg left open by to(...) is the resting state of a target-first
            // chain, so commit it rather than refusing the capture. An open
            // segment draft is still a mistake: it would outlive the capture.
            composer.close_open_leg();
            if (composer.author_state_->active_draft_token) {
                throw std::logic_error("cannot capture while a Composer segment is open");
            }
        }
        return composer.author_state_;
    }

    static std::shared_ptr<const Definition> prepare(
            const std::shared_ptr<AuthorState>& owner) {
        if (owner->frozen) return owner->frozen;
        return Composer::prepare_definition(owner);
    }

    static std::unique_ptr<TempoAuto> new_runtime(
            Composer& composer,
            OccurrenceResetPolicy policy = OccurrenceResetPolicy::Authored) {
        return composer.new_runtime(reset_override(policy));
    }

    static std::unique_ptr<TempoAuto> new_runtime(
            Composer&& composer,
            OccurrenceResetPolicy policy = OccurrenceResetPolicy::Authored) {
        return composer.new_runtime(reset_override(policy));
    }

    /// a runtime of `composer` that makes each plan in the tick that needs
    /// it, so a run repeats tick for tick however fast it is ticked: what a
    /// simulation stepping time faster than a robot loop runs.
    static std::unique_ptr<TempoAuto> new_replay_runtime(Composer& composer) {
        auto runtime = new_runtime(composer);
        runtime->replay_planning_ = true;
        return runtime;
    }

    /// have `runtime` plan in robot mode, holding a leg whose plan a worker
    /// has not made within `plan_wait_s` (at most 1.5 ms), whatever
    /// TEMPO_PLANNING_MODE says: how a test drives the robot mode.
    static void robot_planning(TempoAuto& runtime, double plan_wait_s) {
        runtime.robot_plan_wait_s_ = plan_wait_s;
    }

    static std::unique_ptr<TempoAuto> new_runtime(
            const std::shared_ptr<const void>& value,
            OccurrenceResetPolicy policy,
            std::optional<Alliance> fallback_alliance = std::nullopt) {
        auto definition = std::static_pointer_cast<const Composer::Definition>(value);
        auto runtime = definition->new_runtime(reset_override(policy), fallback_alliance);
        runtime->connector_ = definition->connector_;
        return runtime;
    }

    /// a connector definition and the author state its route section names.
    struct Connector {
        std::shared_ptr<const void> definition;
        std::shared_ptr<void> owner;
    };

    /// a one-leg route from `start` to `next`'s authored start: the connecting
    /// drive a Setlist runs when the robot is not at `next`'s start as it
    /// begins. `start` is the robot's live pose in `next`'s frame, so the
    /// rotation profile begins at the heading the robot has. Planning begins at
    /// the live pose. A `start` off the field throws, as `start_at` does.
    ///
    /// it is authored in `next`'s origin alliance and frame and plans under the
    /// same avoid mask and custom avoid zones, at the limits of a leg with no
    /// speed of its own (`Speed::Full`). Every other leg option keeps its
    /// default, and the leg ends at rest facing the start heading; a
    /// differential drive whose
    /// `next` first waypoint names no heading ends with none required. A
    /// heading-only gap is a zero-length leg, which the core completes by
    /// turning in place.
    /// The connector has its own definition and authoring id 0, so `next`'s
    /// runtime and every authored id are untouched.
    static Connector connector(const std::shared_ptr<const void>& value, const detail::Pose2d& start) {
        auto next = std::static_pointer_cast<const Composer::Definition>(value);
        Composer::require_start_on_field(start);
        auto state = std::make_shared<AuthorState>();
        // the limits of a leg with no speed of its own the drive runs at, then
        // the checks the connector's route block made, the caps it names and
        // the planning decision's one-time line
        (void)config_speed(*resolved_config(Tempo::config()), Speed::Full);
        const std::shared_ptr<const ResolvedConfig> resolved = route_config_now();
        if (resolved->handle) (void)config_angular(*resolved);
        const std::uint8_t planning_mode = TempoAuto::configured_planning().first;
        const bool free = next->segments_.front().rotation.free_heading;
        // a route that reads a target as it starts has no authored route to
        // read the frame from, so a one-leg route at its start stands in
        const std::shared_ptr<const AuthoredRoute> frame = next->reads_targets_at_start_
            ? frame_route(*next, *resolved) : definition_route(*next);
        auto [route, leg] = connector_route(*frame, *resolved, start, free);
        SegmentSpec metadata;
        metadata.target = Point2d{leg[0], leg[1]};
        metadata.constraints = TrajectoryConstraints{leg[2], leg[3], leg[4], leg[5], leg[6], leg[7], leg[8], leg[9]};
        metadata.rotation.start_heading_rad = leg[10];
        metadata.rotation.free_heading = std::isnan(leg[11]);
        if (!metadata.rotation.free_heading) {
            metadata.rotation.keyframes.push_back({1.0, leg[11], std::nullopt});
        }
        auto definition = std::make_shared<Composer::Definition>(*next);
        definition->start_pose_ = start;
        definition->start_bias_.reset();
        definition->starts_at_live_pose_ = false;
        definition->reads_targets_at_start_ = false;
        definition->reset_odometry_ = false;
        definition->segments_ = {metadata};
        definition->tree_layout_ = std::make_shared<const TreeSlotLayout>(definition->segments_);
        definition->authored_segments_ = {metadata};
        definition->speed_levels_.clear();
        definition->finally_actions_.clear();
        definition->native_hooks_.clear();
        definition->recoveries_.clear();
        definition->route_ = Composer::RouteSection{start, metadata.target,
            metadata.rotation.target_heading_rad(), next->origin_alliance_,
            next->route_.flip_source_identity, state.get()};
        definition->connector_ = true;
        definition->connector_route_ = std::move(route);
        definition->connector_config_ = resolved;
        definition->connector_planning_mode_ = planning_mode;
        definition->exit_through_fraction_ = 1.0;
        return {std::move(definition), state};
    }

    /// the active configuration as the core holds it, after the checks a
    /// route's serialization made before reading it, in their order: a
    /// negative or NaN angular acceleration cap, then a mecanum setting that
    /// refuses every route.
    static std::shared_ptr<const ResolvedConfig> route_config_now() {
        const detail::RobotConfig& cfg = Tempo::config();
        if (std::isnan(cfg.max_angular_acceleration_rad_s2) || cfg.max_angular_acceleration_rad_s2 < 0.0) {
            throw std::invalid_argument("max_angular_acceleration_rad_s2 must not be negative or NaN");
        }
        std::shared_ptr<const ResolvedConfig> resolved = resolved_config(cfg);
        if (resolved->route_refusal) throw std::invalid_argument(*resolved->route_refusal);
        return resolved;
    }

    /// the authored route `definition`'s runtimes are built from: the one its
    /// slot keeps, read here where no runtime has read it yet.
    static std::shared_ptr<const AuthoredRoute> definition_route(const Composer::Definition& definition) {
        const auto read = [&definition] {
            const std::unique_ptr<TempoAuto> runtime = definition.new_runtime(false);
            return read_authored_route(runtime->route_document(runtime->segments_));
        };
        if (!definition.route_slot_.slot) return read();
        return definition.route_slot_.slot->get(Tempo::config().is_differential(),
                                                leg_replan_basis(definition.segments_), read);
    }

    /// `definition`'s start, origin alliance, zones and look-ahead with one leg
    /// that stays at that start: what a connector reads of a route that has
    /// no authored route of its own.
    static std::shared_ptr<const AuthoredRoute> frame_route(const Composer::Definition& definition,
                                                            const ResolvedConfig& resolved) {
        SegmentSpec stay;
        const detail::Pose2d entry = definition.start_pose_;
        stay.target = Point2d{entry.x_m, entry.y_m};
        stay.constraints = config_speed(resolved, Speed::Full);
        stay.constraints.start_velocity_mps = 0.0;
        stay.constraints.end_velocity_mps = 0.0;
        stay.rotation.start_heading_rad = entry.heading_rad;
        stay.rotation.keyframes.push_back({1.0, entry.heading_rad, std::nullopt});
        TempoAuto skeleton(entry, definition.origin_alliance_, nullptr, false, {stay},
            definition.avoid_mask_, definition.custom_avoid_zones_);
        skeleton.set_preplan_ahead(definition.preplan_ahead_);
        return read_authored_route(skeleton.route_document(skeleton.segments_));
    }

    /// `connector(value, start)` built for a run with whole-run commands: the
    /// connecting drive's one leg carries the footprint of the run's
    /// run_before commands (before it) and run_during and run commands
    /// (during it). A run with none of those gets the plain connector.
    static Connector connector(const std::shared_ptr<const void>& value, const detail::Pose2d& start,
                               const RunScope& whole);

    /// a command a route runs itself rather than scheduling: which hook
    /// authored it, the leg it belongs to (0-based), and the command.
    struct Hook {
        const char* kind;
        int leg;
        CommandHandle command;
    };

    /// every hook command of a frozen route, in leg order.
    static std::vector<Hook> hooks(const std::shared_ptr<const void>& value) {
        auto definition = std::static_pointer_cast<const Composer::Definition>(value);
        std::vector<Hook> result;
        const auto& segments = definition->segments_;
        for (std::size_t i = 0; i < segments.size(); ++i) {
            const int leg = static_cast<int>(i);
            const detail::SegmentSpec& spec = segments[i];
            for (CommandHandle command : spec.run_before) {
                if (command) result.push_back({"run_before", leg, command});
            }
            for (CommandHandle command : spec.run_during) {
                if (command) result.push_back({"run_during", leg, command});
            }
            for (const TimedTrigger& trigger : spec.timed_triggers) {
                // a whole-drive trigger is the run's own, which the run lists itself.
                if (trigger.mode == TimedTrigger::Mode::DriveProgress) continue;
                if (trigger.command) result.push_back({"run", leg, trigger.command});
            }
            for (CommandHandle command : spec.run_after) {
                if (command) result.push_back({"run_after", leg, command});
            }
            if (spec.arrive_with) result.push_back({"arrive_with", leg, spec.arrive_with});
            if (spec.fail_case_fallback) {
                const auto members = recovery_members(spec.fail_case_fallback);
                if (members.empty()) {
                    result.push_back({"run_on_failure", leg, spec.fail_case_fallback});
                }
                for (CommandHandle member : members) {
                    result.push_back({"run_on_failure", leg, member});
                }
            }
        }
        return result;
    }

    static std::string skipped_leg_message(const TempoAuto& runtime, int leg) {
        return runtime.skipped_leg_message(leg);
    }

    /// the paced path telemetry's samples, into buffers it keeps across publishes.
    /// `TempoAuto::warm`, saying whether the first plan is cached.
    static bool warm_step(TempoAuto& runtime) { return runtime.warm_step(); }
    /// `TempoAuto::warm_from_step`: the warm-up for a disabled robot reporting
    /// `pose` at `now_s`.
    static bool warm_from_step(TempoAuto& runtime, const detail::Pose2d& pose, double now_s) {
        return runtime.warm_from_step(pose, now_s);
    }
    /// how many plans of the first leg the warm-up asked for from the robot's pose.
    static int live_plans_asked(const TempoAuto& runtime) { return runtime.live_plans_asked_; }
    /// how many poses the warm-up has passed to the core.
    static int live_poses_reported(const TempoAuto& runtime) {
        return runtime.live_poses_reported_;
    }
    /// how far a pose may stand from a settled one and still not be passed on,
    /// in metres per axis and in radians, and how often it is passed on all
    /// the same.
    static constexpr double settled_within_m = TempoAuto::kSettledWithinM;
    static constexpr double settled_within_rad = TempoAuto::kSettledWithinRad;
    static constexpr int settled_every_loops = TempoAuto::kSettledEveryLoops;
    static constexpr int settled_read_every_loops = TempoAuto::kSettledReadEveryLoops;
    /// `TempoAuto::pose_due`: whether this warm-up loop reads the pose.
    static bool pose_due(TempoAuto& runtime) { return runtime.pose_due(); }
    /// `TempoAuto::warm_later_step`: the later legs' plans alone, saying
    /// whether they were asked for.
    static bool warm_later_step(TempoAuto& runtime) { return runtime.warm_later_step(); }
    /// `TempoAuto::warm_progress`: the warm-up's plans landed and asked for.
    static bool warm_progress(const TempoAuto& runtime, uint32_t out[2]) {
        return runtime.warm_progress(out);
    }
    /// `TempoAuto::no_route_lines`: what to print for the warm-up's plans
    /// that found no route, each once.
    static std::vector<std::string> no_route_lines(TempoAuto& runtime,
                                                   const std::string& auto_name) {
        return runtime.no_route_lines(auto_name);
    }
    /// have `runtime`'s core runtime, once built, end the route moving into
    /// the next drive the flow request `request` answers (`TempoAuto::flow_request_`).
    static void set_flow_request(TempoAuto& runtime,
                                 std::function<std::shared_ptr<const FlowNext>()> request) {
        runtime.flow_request_ = std::move(request);
    }
    /// `TempoAuto::flow_in`.
    static bool flow_in(TempoAuto& runtime, double vx_mps, double vy_mps, double omega_rad_s) {
        return runtime.flow_in(vx_mps, vy_mps, omega_rad_s);
    }
    /// `TempoAuto::expect_entry`.
    static bool expect_entry(TempoAuto& runtime, const std::array<double, 6>& state) {
        return runtime.expect_entry(state);
    }
    /// `TempoAuto::planned_exit`.
    static std::optional<std::array<double, 8>> planned_exit(const TempoAuto& runtime) {
        return runtime.planned_exit();
    }
    /// `TempoAuto::drive_faulted`: a fault stopped the run short of its end.
    static bool drive_faulted(const TempoAuto& runtime) { return runtime.drive_faulted(); }
    /// the leg still driving as the run's fault landed, -1 for none.
    static int fault_leg(const TempoAuto& runtime) { return runtime.fault_leg_; }
    /// `TempoAuto::arrive_in_core_for_test`.
    static void arrive_in_core(TempoAuto& runtime, double now_s) {
        runtime.arrive_in_core_for_test(now_s);
    }
    /// `TempoAuto::attach_controller_for_test`.
    static void attach_controller(TempoAuto& runtime, const Control& control,
                                  const detail::Pose2d& pose, double now_s) {
        runtime.attach_controller_for_test(control, pose, now_s);
    }
    /// `TempoAuto::flowed_out`.
    static std::optional<std::array<double, 5>> flowed_out(const TempoAuto& runtime) {
        return runtime.flowed_out();
    }
    /// `TempoAuto::preset_runtime_alliance`: the alliance a build on a helper
    /// thread resolves its frame against, read on the loop.
    static void preset_runtime_alliance(TempoAuto& runtime, Alliance alliance) {
        runtime.preset_runtime_alliance(alliance);
    }
    /// `TempoAuto::starts_at_live_pose`, `awaits_live_start` and `start_from`:
    /// a route with no start pose starts from the robot's pose the loop read.
    static bool starts_at_live_pose(const TempoAuto& runtime) {
        return runtime.starts_at_live_pose();
    }
    static bool awaits_live_start(const TempoAuto& runtime) { return runtime.awaits_live_start(); }
    static void start_from(TempoAuto& runtime, const detail::Pose2d& live) { runtime.start_from(live); }
    /// `TempoAuto::await_start_reset`: the route just reset odometry to its start.
    static void await_start_reset(TempoAuto& runtime, const detail::Pose2d& before) {
        runtime.await_start_reset(before);
    }
    /// the drivetrain's measured robot-relative motion, for `runtime`'s next tick.
    static void set_measured_motion(TempoAuto& runtime, const detail::RobotSpeeds& motion) {
        runtime.set_measured_motion(motion);
    }
    /// `TempoAuto::reads_targets_at_start` and `read_targets`: a leg's target a
    /// supplier answers is read once, on the loop, as the run starts.
    static bool reads_targets_at_start(const TempoAuto& runtime) {
        return runtime.reads_targets_at_start();
    }
    static std::optional<TargetFailure> read_targets(TempoAuto& runtime) {
        return runtime.read_targets();
    }
    /// stand the origin in for the start and the supplied targets a run would
    /// read, so the route serializes without reading robot code: a content
    /// fingerprint's view of it.
    static void stand_in_live_inputs(TempoAuto& runtime) {
        runtime.route_slot_.reset();
        if (runtime.awaits_live_start()) runtime.start_from(detail::Pose2d{});
        for (detail::SegmentSpec& spec : runtime.segments_) {
            if (!spec.target_supplier) continue;
            spec.target = detail::Point2d{0.0, 0.0};
            spec.target_supplier.reset();
        }
    }
    /// what a built runtime was built from, kept apart from it so a helper can
    /// compare it after the loop has let the runtime go.
    struct BuiltAs {
        std::shared_ptr<const AuthoredRoute> route;
        std::shared_ptr<const ResolvedConfig> config;
        std::shared_ptr<const detail::RobotConfig> robot;
        std::uint8_t planning_mode = 0;
        double plan_wait_s = 0.0;
        bool connector = false;
    };
    static BuiltAs built_as(const TempoAuto& runtime) {
        return {runtime.built_route_, runtime.built_resolved_, runtime.built_config_,
                runtime.built_planning_mode_, runtime.built_plan_wait_s_,
                runtime.connector_route_ != nullptr};
    }
    /// the serialized route `built` was built from, with the planning mode it was
    /// built with; empty until it is built.
    static std::string built_route_json(const BuiltAs& built) {
        if (!built.route) return {};
        std::string text = resolved_route_text(*built.route, *built.config,
                                               Tempo::pack().handle());
        if (built.planning_mode == 0) return text;
        nlohmann::json route = nlohmann::json::parse(text);
        route["config"]["planningMode"] = built.planning_mode == 1 ? "replay" : "robot";
        if (!std::isnan(built.plan_wait_s)) {
            route["config"]["planWaitS"] = built.plan_wait_s;
        }
        return route.dump();
    }
    static std::string built_route_json(const TempoAuto& runtime) {
        return built_route_json(built_as(runtime));
    }
    /// the arrival tolerances `runtime`'s core runtime holds where a leg sets none,
    /// {meters, radians}: a running route arrives by these whatever the config
    /// has become since.
    static std::array<double, 2> built_tolerances(const TempoAuto& runtime) {
        if (runtime.built_resolved_) {
            return {runtime.built_resolved_->translation_tolerance_m,
                    runtime.built_resolved_->rotation_tolerance_rad};
        }
        return {Tempo::config().default_translation_tolerance_m,
                Tempo::config().default_rotation_tolerance_rad};
    }
    /// whether the core runtime was built on `pack`, compared by ownership;
    /// a runtime not built yet matches only no pack.
    static bool built_on_pack(const TempoAuto& runtime, const std::shared_ptr<GamePack>& pack) {
        const std::weak_ptr<GamePack>& built = runtime.built_pack_;
        const std::weak_ptr<GamePack> none;
        if (!pack) return !built.owner_before(none) && !none.owner_before(built);
        return !built.owner_before(pack) && !pack.owner_before(built);
    }
    /// take the active config's generation as the one `runtime` was built
    /// under: its serialized route was found the same as the active config's.
    static void restamp_config_generation(TempoAuto& runtime, std::uint64_t generation) {
        runtime.built_config_generation_ = generation;
    }
    static std::uint64_t built_config_generation(const TempoAuto& runtime) {
        return runtime.built_config_generation_;
    }
    /// whether `fresh`, not built, would be built under the active config from
    /// what `warmed` was built from: the same authored route (one frozen
    /// route's runtimes share it), a config every route resolves the same
    /// under, and the same planning mode.
    static bool builds_as(TempoAuto& fresh, const TempoAuto& warmed) {
        return builds_as(fresh, built_as(warmed));
    }
    static bool builds_as(TempoAuto& fresh, const BuiltAs& warmed) {
        if (!Tempo::is_ready()) return false;
        if (fresh.connector_route_ || warmed.connector) {
            if (fresh.connector_route_ && fresh.connector_route_ == warmed.route
                    && fresh.connector_config_ == warmed.config) {
                const std::pair<std::uint8_t, double> planned = fresh.connector_planning();
                return planned.first == warmed.planning_mode
                    && (planned.second == warmed.plan_wait_s
                        || (std::isnan(planned.second) && std::isnan(warmed.plan_wait_s)));
            }
            const std::optional<std::string> now = fresh.serialize_route();
            return now && *now == built_route_json(warmed);
        }
        // what a build now would refuse, refused here as building it would
        const detail::RobotConfig& config = Tempo::config();
        const auto [resolved, route] = fresh.prepare_build(config);
        fresh.refuse_first_unreachable_level(config);
        if (resolved->handle && !resolved->core_refusal) (void)config_angular(*resolved);
        const std::pair<std::uint8_t, double> planned = fresh.planning();
        if (!warmed.route || !warmed.config || resolved->core_refusal) return false;
        if (planned.first != warmed.planning_mode
                || !(planned.second == warmed.plan_wait_s
                     || (std::isnan(planned.second) && std::isnan(warmed.plan_wait_s)))) {
            return false;
        }
        if (route == warmed.route && same_route_config(*resolved, *warmed.config)) {
            return true;
        }
        // the same route text, however its inputs differ
        void* pack = Tempo::pack().handle();
        return *resolved_text_of(route, resolved, pack)
            == *resolved_text_of(warmed.route, warmed.config, pack);
    }
    /// end `runtime`'s custom controller, on the calling thread.
    static void end_control(TempoAuto& runtime) { runtime.end_control(true); }
    /// the config `runtime`'s route was built against, or nullptr until its
    /// core runtime is built.
    static const detail::RobotConfig* built_config(const TempoAuto& runtime) {
        return runtime.built_config_.get();
    }
    /// the gains `runtime` drives on now: its live override, else the gains of the
    /// config it was built against; empty before its core runtime is built.
    static std::optional<FollowerGains> applied_gains(const TempoAuto& runtime) {
        if (runtime.live_gains_) return runtime.live_gains_;
        if (runtime.built_config_) return runtime.built_config_->gains;
        return std::nullopt;
    }
    /// the plan `planned_poses_into` samples, 0 for none; while it stands that
    /// polyline stands.
    static uint64_t plan_key(const TempoAuto& runtime) { return runtime.plan_key(); }
    /// the look-ahead polyline `planned_poses_ahead_into` samples, 0 for none.
    static uint64_t ahead_key(const TempoAuto& runtime) { return runtime.ahead_key(); }
    /// `TempoAuto::set_log_mask`: the logging items the core computes and queues.
    static void set_log_mask(TempoAuto& runtime, uint32_t mask) { runtime.set_log_mask(mask); }
    /// `TempoAuto::read_log`: the logging frame and the queued events.
    static int read_log(TempoAuto& runtime, double now_s, double* frame, uint32_t frame_cap,
                        double* events, uint32_t event_cap, uint8_t* text,
                        uint32_t text_cap) {
        return runtime.read_log(now_s, frame, frame_cap, events, event_cap, text, text_cap);
    }
    /// `TempoAuto::log_zones`: the zones the current leg plans around.
    static int log_zones(const TempoAuto& runtime, double* points, uint32_t points_cap,
                         uint8_t* names, uint32_t names_cap, uint32_t sizes[2]) {
        return runtime.log_zones(points, points_cap, names, names_cap, sizes);
    }
    static void planned_poses_into(const TempoAuto& runtime, int count,
                                   std::vector<detail::Pose2d>& out, std::vector<double>& raw) {
        runtime.planned_poses_into(count, out, raw);
    }
    static void planned_poses_ahead_into(const TempoAuto& runtime, int count_per_unit,
                                         std::vector<detail::Pose2d>& out, std::vector<double>& raw) {
        runtime.planned_poses_ahead_into(count_per_unit, out, raw);
    }

    static RouteSection route_section(const std::shared_ptr<const void>& value) {
        auto definition = std::static_pointer_cast<const Composer::Definition>(value);
        const auto& route = definition->route_section();
        const detail::SegmentSpec* last =
            definition->segments_.empty() ? nullptr : &definition->segments_.back();
        return {route.authored_entry, route.final_translation,
                route.static_exit_heading_rad, route.origin_alliance,
                route.flip_source_identity, route.definition_identity,
                last ? last->translation_tolerance_m : std::nullopt,
                last ? last->rotation_tolerance_rad : std::nullopt,
                static_cast<int>(definition->segments_.size()),
                !definition->segments_.empty()
                    && definition->segments_.front().rotation.free_heading,
                definition->starts_at_live_pose_, definition->reads_targets_at_start_,
                definition->exit_through_fraction_};
    }

    /// whether the route's first leg runs `run_before` commands, which hold it
    /// at rest before it drives.
    static bool first_leg_runs_before(const std::shared_ptr<const void>& value) {
        auto definition = std::static_pointer_cast<const Composer::Definition>(value);
        return !definition->segments_.empty() && !definition->segments_.front().run_before.empty();
    }

    /// the drive the route of `previous` ends moving into: route `next`, joined
    /// at the through `fraction` of the arrival in force at its last waypoint
    /// (`tempo_auto_flow_into_v2`), with the join test's inputs as the Setlist
    /// takes them when the next route starts, whether it compares headings and
    /// the previous route's arrival tolerance. Null where Tempo is not
    /// configured. Throws what writing the next route throws, after the same
    /// checks in the same order.
    static std::shared_ptr<const FlowNext> flow_request(double fraction, const RouteSection& previous,
                                                        const std::shared_ptr<const void>& next) {
        if (!Tempo::is_ready()) return nullptr;
        auto definition = std::static_pointer_cast<const Composer::Definition>(next);
        auto out = std::make_shared<FlowNext>();
        if (definition->connector_route_) {
            out->route = definition->connector_route_;
            out->config = definition->connector_config_;
        } else {
            out->config = route_config_now();
            if (out->config->core_refusal) {
                // the core refuses the route these settings write
                (void)config_speed(*out->config, Speed::Full);
                throw std::runtime_error("tempo_auto_flow_into_v1 failed: " + *out->config->core_refusal);
            }
            out->route = definition_route(*definition);
            TempoAuto::require_crossings_in_pack(definition->segments_);
            (void)TempoAuto::configured_planning();
        }
        // a configuration the core could not read at all names no Speed::Full
        if (!out->config->handle) (void)config_speed(*out->config, Speed::Full);
        const auto& config = Tempo::config();
        const RouteSection following = route_section(next);
        out->fraction = fraction;
        out->free_heading = !definition->segments_.empty()
            && definition->segments_.front().rotation.free_heading;
        out->compare_heading = previous.static_exit_heading_rad.has_value()
            && !following.entry_heading_free;
        out->translation_m = previous.exit_translation_tolerance_m.value_or(
            config.default_translation_tolerance_m);
        out->rotation_rad = previous.exit_rotation_tolerance_rad.value_or(
            config.default_rotation_tolerance_rad);
        return out;
    }

private:
    static std::optional<bool> reset_override(OccurrenceResetPolicy policy) {
        if (policy == OccurrenceResetPolicy::ForceReset) return true;
        if (policy == OccurrenceResetPolicy::ForceNoReset) return false;
        return std::nullopt;
    }
};

struct NewRuntimeTag {};
inline constexpr NewRuntimeTag new_runtime{};

inline std::unique_ptr<TempoAuto> operator|(Composer& composer, NewRuntimeTag) {
    return ComposerAccess::new_runtime(composer);
}

inline std::unique_ptr<TempoAuto> operator|(Composer&& composer, NewRuntimeTag) {
    return ComposerAccess::new_runtime(std::move(composer));
}

}  // namespace tempo::detail
