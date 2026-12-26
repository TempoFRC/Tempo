#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "Alliance.h"
#include "Composer.h"   // SegmentSpec, CommandHandle, TimedTrigger, AvoidRegion
#include "RobotExtension.h"
#include "detail/HeadingSpec.h"
#include "TempoConfig.h"
#include "Types.h"
#include "detail/ControlSession.h"

namespace tempo {

namespace detail { class RouteExecution; class TreeSlots; class TreeSlotLayout;
                   class AuthoredRouteSlot; struct AuthoredRoute; struct ResolvedConfig;
                   struct FlowNext; }

/// a finalized auto routine. Produced when a `Composer` route is frozen, which
/// is what `Setlist` and `Composer::schedule()` do with it.
///
/// the sequencing itself lives in the Rust core (`tempo_auto_*`): this class
/// lowers the route to the core's serialized form, holds the handle, and
/// resolves the things that cannot cross the boundary: command handles,
/// robot-side predicates and suppliers, and the mirrored view of the route the
/// WPILib adapter asks about. The core answers every question about the run;
/// before the first tick builds its runtime the lists read empty and the
/// counts zero. A C++ run closes only when it is destroyed, so unlike the Java
/// and Python `TempoAuto`, which it otherwise mirrors, it keeps nothing to read
/// after its handle is freed.
/// The words every binding reports for what a route's first leg drove, by
/// `TempoAuto::first_plan_source`: `"warm-adopted plan"`, or `"live plan (...)"`
/// naming why the core planned from the robot's pose instead. Null for 0, not
/// yet decided, and any unknown code. Java's `FirstPlanSources` and Python's
/// `tempo._first_plan` hold the same table; each is checked against
/// `tests/fixtures/api/firstPlanSource.json`.
const char* first_plan_label(int code);

class TempoAuto {
public:
    /// where the route is. `Waiting` holds the robot at rest for a junction's
    /// wait between legs, before any of the next leg's hooks starts.
    /// `HandedOff` is a leg whose `arrive_with` command drives the robot: the
    /// route commands nothing until the command ends or the leg gives up.
    enum class Phase {
        NotStarted, PreBlocking, Driving, PostBlocking, Waiting, Done, Cancelled, HandedOff
    };

    TempoAuto(const TempoAuto&) = delete;
    TempoAuto& operator=(const TempoAuto&) = delete;
    ~TempoAuto();

    // lifecycle
    /// Reason a native tick ended the run, or empty before a fault: the core
    /// refused the tick, or the custom controller, an output filter or the
    /// control session threw inside it. A fault cancels the auto and every
    /// later tick commands zero, except a custom controller's end() that threw
    /// once the last leg was over: its reason is kept and the run goes on to done.
    const std::optional<std::string>& tick_fault() const { return tick_fault_; }
    /// What the route's first leg drove, as `tempo_auto_first_plan_source_v1`
    /// codes it: 0 until it is decided or with no runtime built, 1 the
    /// warm-up's plan, 2 to 6 a plan made as the auto started and why. The
    /// words are `first_plan_label`'s.
    int first_plan_source() const;
    bool is_complete(double now_s) const;

    /// pre-build the core runtime and take the first plan from the
    /// runtime-frame start pose, without starting clocks or evaluating guards,
    /// aim suppliers, triggers, or control hooks. The first enabled driving handoff
    /// adopts the cached plan and starts its clock. Only meaningful
    /// for a routine that drives from its authored start; a no-op once the
    /// auto has ticked.
    void warm();
    /// True while the alliance this auto resolved at `warm()` still matches
    /// the live alliance source; a runtime warmed for the other colour must
    /// be discarded, not driven.
    bool warm_consistent() const;

    /// True if the segment currently driving is wedged (commanded to move but
    /// not progressing); false when not driving. Use it to fail a stuck segment
    /// instead of waiting out the time-based trajectory clock.
    bool wedged() const;

    /// where the routine is: which leg, of how many, and for how long.
    struct Progress {
        int leg = 0;
        int of = 0;
        double elapsed_s = 0.0;
    };
    /// Route progress at `now_s`, in the clock used by `tick`.
    Progress progress(double now_s) const {
        return Progress{current_segment(), segment_count(), auto_elapsed_s(now_s)};
    }

    void cancel();
    bool reset_odometry() const { return reset_odometry_; }
    std::unique_ptr<TempoAuto> with_extension(RobotExtension extension) const;

    /// pre-generate the next @p n planning units' paths while the robot is still
    /// driving the current one (see `Composer::preplan_ahead`). 0 disables it;
    /// negative clamps to 0. Carried in the route JSON, so it only has effect
    /// before the first tick.
    void set_preplan_ahead(int n) { preplan_ahead_ = n < 0 ? 0 : n; }
    /// how many planning units this auto pre-generates ahead while driving (0 = off).
    int preplan_ahead() const { return preplan_ahead_; }

    // wrapper coordination
    std::vector<CommandHandle> drain_pending_blocking_commands();
    struct HookEvent { CommandHandle command; bool window_end; };
    std::vector<HookEvent> drain_hook_events();
    std::vector<CommandHandle> drain_pending_schedule_commands();
    void notify_blocking_done(double now_s);
    void notify_segment_arrived_by_tolerance(double now_s);
    void notify_segment_failed(double now_s);
    /// the current leg's `arrive_with` command ended, which counts as the leg
    /// arriving: `HandedOff` -> `PostBlocking`.
    void notify_handoff_done(double now_s);
    /// the current leg's `arrive_with` command could not start: `HandedOff` ->
    /// `Driving`, and Tempo drives the arrival itself.
    void notify_handoff_refused(double now_s);
    /// the `arrive_with` command the core handed the current leg to (fired kind
    /// 3) since the last call, or null. Read after
    /// `drain_pending_schedule_commands`, which takes the core's firings in.
    CommandHandle take_arrival();

    // queries
    Phase phase() const;
    int current_segment() const;
    int segment_count() const { return static_cast<int>(segments_.size()); }
    const detail::SegmentSpec* current_segment_spec() const;
    /// the heading the active segment aims to end at, in the runtime frame, or
    /// empty when there is none to be "within", a `facing_travel()` segment has
    /// no determinate heading goal. What an arrival check needs; the profile that
    /// produces it is Tempo's business.
    std::optional<double> current_target_heading_rad() const;

    /// tests the active leg's translation tolerance and, for a determinate
    /// end heading, its rotation tolerance. The WPILib adapter and `SimRun`
    /// share this completion predicate.
    template <detail::PoseLike P>
    bool arrived_by_tolerance(const P& robot_pose, double translation_tolerance_m,
                              double rotation_tolerance_rad) const {
        return arrived_by_tolerance(detail::pose_of(robot_pose), translation_tolerance_m,
                                    rotation_tolerance_rad);
    }

    double current_segment_elapsed_s(double now_s) const;
    double auto_elapsed_s(double now_s) const;
    Alliance alliance() const { return origin_alliance_; }
    bool is_flipped() const { return flipped_; }
    /// the resolved runtime alliance (BLUE/RED) once the routine starts; empty
    /// before the first tick resolves the flip. Mirrors Java `runtimeAlliance()`
    /// / Python `runtime_alliance`.
    std::optional<Alliance> runtime_alliance() const { return runtime_alliance_; }
    const std::vector<detail::SegmentSpec>& segments_view() const { return segments_; }

    /// replace the follower PID gains live: the running leg immediately, every
    /// later leg as it starts, and across replans. The hook behind live tuning.
    void apply_gains(const FollowerGains& gains);

    /// how many replans have installed a new trajectory so far, across all legs.
    int replans() const;
    /// when the last replan installed (the tick clock), empty if none has.
    std::optional<double> last_replan_at() const;
    /// True once any replan attempt failed outright (no route existed, or the
    /// pose was inside an obstacle). The auto keeps driving the old trajectory
    /// under the never-stop policy, and this reports that it happened. Latched.
    bool replan_failed() const;

    /// legs dropped because the planner found no route to their target, in
    /// drive order (0-based, the order of the `.to(...)` calls that authored
    /// them). Dropping a leg keeps a doomed one from hanging the auto, so a
    /// route that skipped every leg finishes exactly like one that drove them
    /// all: this is what tells the two apart. Empty on a healthy run.
    std::vector<int> skipped_segment_indices() const;
    /// how many legs were dropped for want of a route.
    int skipped_segments() const;
    /// legs that drove but ended outside their arrival tolerance, in drive
    /// order: the deadline expired, the fail-case watchdog gave up, or the
    /// settle bound ended the leg short of its target. A leg ended by its
    /// `end_when` condition was authored to stop on a sensor and is not
    /// counted. For a merged flow-through group this is the group's final leg.
    std::vector<int> missed_segment_indices() const;
    /// legs that failed, in drive order: gave up on their time, stalled, owed a
    /// required crossing or had no route. A failed leg skips its run_after; a
    /// missed leg that merely ended outside its tolerance has not failed.
    std::vector<int> failed_segment_indices() const;
    /// how many legs drove but ended out of tolerance.
    int missed_segments() const;

private:
    friend struct detail::GeometryAccess;

    // the pose, point and speeds members, read as WPILib types through
    // tempo/wpi/Geometry.h.
    TempoAuto(detail::Pose2d start_pose, Alliance origin_alliance,
              std::function<Alliance()> runtime_alliance_supplier,
              bool reset_odometry, std::vector<detail::SegmentSpec> segments,
              uint64_t avoid_zone_mask, std::vector<AvoidRegion> custom_avoid_zones,
              std::shared_ptr<const detail::TreeSlotLayout> tree_layout = nullptr);

    /// The chassis command for this tick. A predicate, aim supplier or other
    /// robot-code callback that throws propagates to the caller. A pose with a
    /// non-finite coordinate is a loop without a pose: the command is zero, the
    /// legs hold, and the auto clock, match_time moments and give-up times run.
    detail::RobotSpeeds tick(const detail::Pose2d& current_pose, double now_s);
    /// the remaining planned path, sampled densely enough to draw (250 samples).
    std::vector<detail::Pose2d> planned_path() const { return planned_poses(250); }

    /// The time-indexed reference pose the follower is tracking, or empty when
    /// not driving.
    std::optional<detail::Pose2d> expected_pose(double now_s) const;
    /// the active segment's target in the runtime frame (mirrored when flipped), the
    /// WPILib adapter compares this against the robot's runtime-frame pose for arrival.
    std::optional<detail::Point2d> current_segment_target() const;
    /// the start pose in the runtime (actual-alliance) frame, mirrored when flipped.
    /// resolves the flip state on first call so the adapter can seed odometry to where
    /// the robot physically sits, not the authored (blue) start.
    detail::Pose2d runtime_start_pose();
    /// sample the current path for visualization; count is clamped to [1, 65,536].
    std::vector<detail::Pose2d> planned_poses(int count) const;
    /// Polyline of every pre-generated upcoming planning unit, concatenated in drive order, the
    /// look-ahead already computed past the current segment (and past STOP/wait boundaries) via
    /// pre-generation. Empty when pre-generation is off or nothing is cached. Visualization only.
    std::vector<detail::Pose2d> planned_poses_ahead(int count_per_unit) const;
    const detail::Pose2d& start_pose() const { return start_pose_; }
    bool arrived_by_tolerance(const detail::Pose2d& robot_pose, double translation_tolerance_m,
                              double rotation_tolerance_rad) const;

    friend class TempoCommand;
    friend struct TempoAutoTestAccess;
    friend class detail::ComposerAccess;
    friend class detail::RouteExecution;
    friend class Composer;

    /// start the auto clock `Condition::match_time` counts from at
    /// `auto_start_s`, in the time base `tick` takes, instead of at the first
    /// tick. A route that runs as one step of a larger auto passes the moment
    /// that auto started. Ignored once the route has ticked or for a
    /// non-finite time.
    void anchor_auto_clock(double auto_start_s);
    // the auto clock's anchor in the tick time base, applied at the first
    // tick; NaN until anchor_auto_clock, in which case the clock starts there.
    double auto_clock_anchor_s_ = std::numeric_limits<double>::quiet_NaN();

    /// the robot code has just reset odometry to the runtime start pose, its
    /// pose getter having reported `before` just before the reset, and the
    /// getter may show the reset some loops late. Until a tick's pose stands
    /// near the start or has left `before`, the route rests and no leg starts;
    /// after 0.5 s it drives from the poses the getter reports and warns once.
    /// Ignored once the route has ticked.
    void await_start_reset(const detail::Pose2d& before);
    // what the pose getter reported just before the robot code reset odometry
    // to the runtime start as this run began, while the core waits for the
    // getter to show the reset; empty otherwise.
    std::optional<detail::Pose2d> pose_before_reset_;

    /// the drivetrain's measured robot-relative motion, handed to the core with
    /// the next tick: the route's first command, and the first after an
    /// arrive_with hand-off, steps from it within the leg's limits rather than
    /// from rest. A non-finite component reports nothing.
    void set_measured_motion(const detail::RobotSpeeds& motion);
    // the measured motion the next tick hands the core; empty when none waits.
    std::optional<detail::RobotSpeeds> measured_motion_;

    /// the console line for a leg with no plannable route. A connector's one leg
    /// is the drive to the next route's start and carries no hooks, so it is not
    /// called a leg.
    std::string skipped_leg_message(int leg) const;
    // set on the runtime of a Setlist connector; see skipped_leg_message.
    bool connector_ = false;

    void resolve_flip_state();
    /// resolve the runtime alliance as `alliance`, an answer of the alliance
    /// source read on the robot loop, instead of asking the source here: a
    /// runtime is built on a helper thread, and a team's `is_red_alliance` may
    /// read state only the loop writes. A route with no source keeps its
    /// authored frame. Only before the core runtime is built.
    void preset_runtime_alliance(Alliance alliance);
    /// whether this route starts wherever the robot is: it has no start pose of
    /// its own, and `start_from` names the robot's.
    bool starts_at_live_pose() const { return starts_at_live_pose_; }
    /// whether this route still waits for `start_from` to name its start.
    bool awaits_live_start() const { return starts_at_live_pose_ && !started_from_live_; }
    /// start a route with no start pose from `live`, the robot's pose in the
    /// field frame it drives in. The pose goes into the route's authored
    /// frame, mirrored when the route runs flipped, as a connecting drive's
    /// start does, so the first plan begins at the robot; every leg holding
    /// the heading the route starts with holds the robot's. Only before the
    /// core runtime is built; throws `std::logic_error` after.
    void start_from(const detail::Pose2d& live);
    /// whether a leg's target is still to be read from its supplier.
    bool reads_targets_at_start() const;
    /// read each leg's target supplier once, on the robot loop as the run
    /// starts, and drive to what it answers as to a fixed target. The value is
    /// in the field frame, so on a route that runs flipped it goes into the
    /// authored frame mirrored, and the core mirrors it back: the robot drives
    /// to the value as given. A pose names the leg's arrival heading; a point
    /// names none. Answers the failure of the first supplier that answered no
    /// target or threw, with no target read. Only before the core runtime is
    /// built.
    std::optional<detail::TargetFailure> read_targets();
    void apply_runtime_alliance(Alliance alliance);

    /// `planned_poses` and `planned_poses_ahead` into storage the caller keeps,
    /// so the paced path telemetry reuses its buffers across publishes. `out`
    /// is replaced; `raw` holds the core's [x, y, heading] triples and only
    /// grows.
    void planned_poses_into(int count, std::vector<detail::Pose2d>& out,
                            std::vector<double>& raw) const;
    void planned_poses_ahead_into(int count_per_unit, std::vector<detail::Pose2d>& out,
                                  std::vector<double>& raw) const;

    // config (immutable after construction, but for a start from the live pose)
    detail::Pose2d start_pose_;
    // the bias on the start pose, written as the route's startBias.
    std::optional<Bias> start_bias_;
    bool starts_at_live_pose_ = false;
    bool started_from_live_ = false;
    Alliance origin_alliance_;
    std::function<Alliance()> runtime_alliance_supplier_;
    bool reset_odometry_;
    std::vector<detail::SegmentSpec> segments_;
    uint64_t avoid_zone_mask_;
    std::vector<AvoidRegion> custom_avoid_zones_;
    // a reactive aim decides the heading the legs after it start (and hold)
    // from, and a Rotation Lock drops the headings inside it: on such a route
    // the core has the heading an arrival checks.
    bool headings_from_core_ = false;

    // runtime flip state
    std::optional<Alliance> runtime_alliance_;
    bool flipped_ = false;
    std::optional<detail::Point2d> flip_center_;
    int flip_symmetry_ = 0;  // pack symmetry code while flipped (C5)

    // NotStarted until the first tick builds the core runtime, and Cancelled
    // once a cancel or a latched tick fault ends the run. phase() reads the
    // core while its runtime exists.
    Phase phase_ = Phase::NotStarted;

    std::optional<FollowerGains> live_gains_;
    // per leg, the Speed its limits came from, or empty for explicit limits;
    // resolved against the active config when the core runtime is built.
    std::vector<std::optional<Speed>> speed_levels_;
    // the config this runtime's route was built against, null until its core
    // runtime is built; live tuning compares it with the active config.
    std::shared_ptr<const detail::RobotConfig> built_config_;
    // the authored route, the configuration and the planning mode the core
    // runtime was built from, null until it is built; with the game pack and
    // the config generation below, what a start compares to adopt a runtime
    // built ahead of it.
    std::shared_ptr<const detail::AuthoredRoute> built_route_;
    std::shared_ptr<const detail::ResolvedConfig> built_resolved_;
    std::uint8_t built_planning_mode_ = 0;
    double built_plan_wait_s_ = std::numeric_limits<double>::quiet_NaN();
    // the slot its frozen route keeps its authored route in, shared by every
    // runtime of that route, and the look-ahead that route was frozen with.
    // Null where this runtime's route is its own: a start from the live pose,
    // targets read at the start, or a copy with another extension.
    std::shared_ptr<detail::AuthoredRouteSlot> route_slot_;
    int route_slot_preplan_ = 0;
    // a Setlist connector's route and the configuration it was made under,
    // which its runtime is built from; null for any other route.
    std::shared_ptr<const detail::AuthoredRoute> connector_route_;
    std::shared_ptr<const detail::ResolvedConfig> connector_config_;
    // the planning mode decided as the connector was made (0 route default,
    // 1 replay, 2 robot).
    std::uint8_t connector_planning_mode_ = 0;
    // held weakly and compared by ownership, so a pack freed and another made at
    // the same address never reads as the same pack.
    std::weak_ptr<GamePack> built_pack_;
    std::uint64_t built_config_generation_ = 0;

    double auto_start_time_s_ = std::numeric_limits<double>::quiet_NaN();

    // path pre-generation: when > 0, the core pre-builds the next N units' plans
    // while driving and reuses them when those units begin. 0 = off. Carried in
    // the route JSON, so it must be set before the first tick.
    int preplan_ahead_ = 0;

    // the core runtime makes each plan in the tick that needs it, so a run
    // repeats tick for tick however fast it is ticked (route JSON
    // `config.planningMode`): what SimRun, which steps time faster than a
    // robot loop, builds. Set before the first tick.
    bool replay_planning_ = false;

    // the core runtime plans in robot mode, holding a leg for a plan a worker
    // has not made within this wait (route JSON `config.planWaitS`), whatever
    // TEMPO_PLANNING_MODE says: how a test drives the robot mode. Set before
    // the first tick.
    std::optional<double> robot_plan_wait_s_;

    // the core-sequencer shell (tempo_auto_*)
    // built lazily at first use, once the runtime alliance is knowable.
    void* native_rt_ = nullptr;
    detail::ControlSession control_session_;
    // mutable: a status read the core refuses on a live handle latches it too.
    mutable std::optional<std::string> tick_fault_;
    bool fault_after_last_leg_ = false;
    // the leg still driving as the fault landed, -1 for none.
    int fault_leg_ = -1;
    bool fault_said_ = false;
    bool fault_next_tick_for_test_ = false;
    // Dedupe key for the synthesized blocking drain: phase * 1e6 + segment.
    long long native_blocking_drained_key_ = -1;
    std::vector<HookEvent> native_fired_;
    // the arrive_with command the core fired and the wrapper has not taken yet.
    CommandHandle native_arrival_ = nullptr;
    /// two slots per aim, refilled each tick a segment's aim reads a supplier;
    /// held here so the robot loop reuses the storage.
    std::vector<double> aim_supplied_;
    // Answers belong to this runtime; the frozen route owns the shared layout.
    std::shared_ptr<detail::TreeSlots> tree_slots_;

    void ensure_native();
    /// the planning mode a build passes the core (0 the route default, 1
    /// replay, 2 robot) and its plan wait, NaN for the default. Prints the
    /// decision's one-time line.
    std::pair<std::uint8_t, double> planning() const;
    /// planning() of a runtime with no planning mode of its own.
    static std::pair<std::uint8_t, double> configured_planning();
    /// the planning mode and wait a Setlist connector's runtime is built with:
    /// the one a simulation or a test asked for, else the route default.
    std::pair<std::uint8_t, double> connector_planning() const;
    /// the route as authored (tempo.authored-route/v1), as the core holds it:
    /// its frozen route's, read once, where the route is still that one.
    std::shared_ptr<const detail::AuthoredRoute> authored_route() const;
    /// the authored route (tempo.authored-route/v1) of `segments`.
    std::string route_document(const std::vector<detail::SegmentSpec>& segments) const;
    /// the configuration and authored route a build under `config` reads,
    /// after the checks a build makes before the core sees them, in the order
    /// they were always made.
    std::pair<std::shared_ptr<const detail::ResolvedConfig>,
              std::shared_ptr<const detail::AuthoredRoute>>
    prepare_build(const detail::RobotConfig& config) const;
    /// refuse a crossing of `segments` whose terrain the active game pack does
    /// not have.
    static void require_crossings_in_pack(const std::vector<detail::SegmentSpec>& segments);
    /// throw the first leg's Speed refusal under `config`, where one has one.
    void refuse_first_unreachable_level(const detail::RobotConfig& config) const;
    /// the route lowered to tempo.sequencing-route/v1 JSON, or empty when
    /// `Tempo::configure(...)` has not run yet. Everything else throws: a route
    /// the core cannot be told about has nowhere left to run.
    std::optional<std::string> serialize_route() const;
    detail::RobotSpeeds native_tick(const detail::Pose2d& current_pose, double now_s);
    /// `driving`: the leg a controller fault caught driving, -1 for none. Without
    /// one, the leg the core reports driving.
    void latch_tick_fault(std::string reason, std::optional<int> driving = std::nullopt);
    /// the hook events the core has fired and no caller has taken, also after a
    /// tick fault, once `drain_hook_events` hands over none.
    std::vector<HookEvent> take_fired_events();
    /// whether the route's last leg is over and did not fail. One that ended
    /// outside its arrival tolerance has not failed.
    bool last_leg_over() const;
    /// print the latched fault's console line, once a run: the tick fault line,
    /// or the line for a controller that failed after the last leg was over.
    void say_fault();
    /// whether a fault stopped this run short of its route's end. A custom
    /// controller whose end() throws once the last leg is over latches its
    /// reason and leaves the run going to done.
    bool drive_faulted() const { return tick_fault_.has_value() && !fault_after_last_leg_; }
    /// the leg driving now, under the core or its arrive_with command, or -1.
    /// A leg in POST_BLOCKING or later has ended, and NOT_STARTED, PRE_BLOCKING
    /// and WAITING hold their index on a leg that has not driven.
    int driving_leg() const;
    /// the core takes the driving leg as arrived with no wrapper call, so the
    /// next tick ends its controller.
    void arrive_in_core_for_test(double now_s);
    /// give the driving leg `control`'s follower for the next tick, on a leg the
    /// core paces by the trajectory clock, which custom-controlled legs never
    /// are. Only such a leg can settle outside its tolerance without failing.
    void attach_controller_for_test(const Control& control, const detail::Pose2d& pose,
                                    double now_s);
    void end_control(bool interrupted);
    void resolve_native_fired(const uint32_t* fired, int32_t n);
    /// print the core's line for each passed trigger the leg's arrival may
    /// fire rather than the robot reaching the element.
    void report_passed_on_arrival() const;
    int native_phase_code() const;
    const detail::SegmentSpec& native_current_spec() const;

    // the core's status block: the tick writes it in the same call, and the
    // segment, phase, leg clock, reference pose, target, replan counts, skipped
    // and missed counts and plan keys a wrapper reads after it come from here,
    // not from a native call each. Every answer moves only inside a tick or a
    // notify, which drop the block; a read after one asks the core for the whole
    // block again, at the last time it was told.
    static constexpr int kStatusLen = 27;
    mutable double status_[kStatusLen] = {};
    mutable bool status_valid_ = false;
    mutable double status_now_ = 0.0;
    double last_now_s_ = 0.0;
    const double* status_block() const;
    const double* status_at(double now_s) const;
    void refresh_status(double now_s) const;
    void drop_status() { status_valid_ = false; }
    /// the plan `planned_poses_into` samples: the plan's serial in the high 32
    /// bits and its control revision in the low 32, 0 for none. While it stands
    /// that polyline stands.
    uint64_t plan_key() const;
    /// the look-ahead polyline `planned_poses_ahead_into` samples, 0 for none.
    uint64_t ahead_key() const;
    /// `warm`, saying whether the first plan is cached: false while a worker
    /// negotiates the route's junctions, with no first route, or once the auto
    /// runs.
    bool warm_step();
    /// ask for the look-ahead plans of the later legs whose start the route
    /// fixes, with no plan of the first leg, for a route that will not start
    /// at its authored start: false while a worker still negotiates the
    /// route's junctions, or once the auto runs.
    bool warm_later_step();
    /// `warm_step` for a disabled robot that reports `pose`, in the frame
    /// `tick` takes, at `now_s`: the core also plans the first leg from where
    /// the robot rests, for a route that keeps the robot's own pose as it
    /// starts. Returns what `warm_step` returns. Once the core says nothing is
    /// left to plan at a pose, a pose within `kSettledWithinM` and
    /// `kSettledWithinRad` of it is not passed on, except one every
    /// `kSettledEveryLoops` loops (`tests/fixtures/api/firstPlanSource.json`,
    /// `settled`). A pose that is not finite is passed on, and the core plans
    /// nothing from it.
    bool warm_from_step(const detail::Pose2d& pose, double now_s);
    static constexpr double kSettledWithinM = 0.001;
    static constexpr double kSettledWithinRad = 0.001;
    static constexpr int kSettledEveryLoops = 50;
    /// whether this warm-up loop reads the drivetrain's pose for
    /// `warm_from_step`: every loop, and once in `kSettledReadEveryLoops` while
    /// the core calls the pose settled, so a robot that is moved is seen within
    /// that many loops.
    bool pose_due();
    static constexpr int kSettledReadEveryLoops = 5;
    /// how many plans of the first leg `warm_from_step` asked for from the
    /// robot's pose, and how many poses it has passed to the core.
    int live_plans_asked_ = 0;
    int live_poses_reported_ = 0;
    /// the pose the core last called settled, what that call returned, and
    /// the warm-ups that have passed no pose on since.
    bool pose_settled_ = false;
    detail::Pose2d settled_pose_;
    bool settled_cached_ = false;
    int settled_loops_ = 0;
    /// the plans the warm-up asked for that have landed, into `out[0]`, and the
    /// count asked for, into `out[1]`; false with no runtime built.
    bool warm_progress(uint32_t out[2]) const;
    /// the console lines for the planning groups whose warm-up plan found no
    /// route (`tempo_auto_warm_no_route_v1`), in the words of
    /// tests/fixtures/api/noRouteWarning.json, with `auto_name` as the auto.
    /// Each group is given once for this runtime. Empty with no runtime
    /// built, for a connecting drive, or once the auto runs.
    std::vector<std::string> no_route_lines(const std::string& auto_name);
    // the first leg of each group no_route_lines has given.
    std::vector<uint32_t> no_route_given_;

    // the drive a Setlist route flows into at its end: the core's flow
    // request, read as the core runtime is built; empty for a route that ends
    // at rest, and an empty answer ends it at rest too.
    std::function<std::shared_ptr<const detail::FlowNext>()> flow_request_;
    /// start the first leg from the robot moving at the field-frame velocity
    /// and turn rate the route before it left, before the first tick: whether
    /// the route flows in.
    bool flow_in(double vx_mps, double vy_mps, double omega_rad_s);
    /// plan the first leg ahead from `state`, x, y, heading, vx, vy and turn
    /// rate in the runtime frame: whether it was asked for.
    bool expect_entry(const std::array<double, 6>& state);
    /// where the route's last plan hands the robot to the next drive, or empty
    /// while there is no such plan: the six values `expect_entry` reads, the
    /// last leg's moving handover distance, and 1 where the next drive is the
    /// next route itself or 0 where it is a drive to that route's start.
    std::optional<std::array<double, 8>> planned_exit() const;
    /// vx, vy, turn rate and the moving handover distance the route left as
    /// it ended moving into the next drive, then 1 where it flowed into the
    /// next route itself or 0 where into a drive to its start; or empty.
    std::optional<std::array<double, 5>> flowed_out() const;

    // the logging items the route command asked the core for; carried into a
    // runtime built later.
    uint32_t log_mask_ = 0;
    /// ask the core for exactly the logging items in `mask`, a bit each.
    void set_log_mask(uint32_t mask);
    /// the core's logging frame at `now_s` and its queued events, as
    /// `tempo_auto_log_v1` writes them; the events written, 0 with no runtime.
    int read_log(double now_s, double* frame, uint32_t frame_cap, double* events,
                 uint32_t event_cap, uint8_t* text, uint32_t text_cap);
    /// the zones the current leg plans around, as `tempo_auto_log_zones_v1`
    /// writes them; -1 with no runtime.
    int log_zones(double* points, uint32_t points_cap, uint8_t* names, uint32_t names_cap,
                  uint32_t sizes[2]) const;
};

/// unit tests' analog of Java package-private access (mirrors
/// ReplannerTestAccess): reaches the core-sequencer seams without being
/// TempoCommand.
struct TempoAutoTestAccess {
    /// route one call to the real native null-handle refusal without losing
    /// ownership of the live runtime.
    static void fault_next_tick(TempoAuto& auto_ref) {
        auto_ref.fault_next_tick_for_test_ = true;
    }
    /// the core runtime's handle, or null before the first tick builds it.
    static void* native_handle(const TempoAuto& auto_ref) { return auto_ref.native_rt_; }
    /// build the core runtime, then run on `runtime` in its place, which `auto_ref`
    /// owns from here on, and hand back the built one for the caller to free: how a
    /// test sets a route key no config states.
    static void* exchange_native(TempoAuto& auto_ref, void* runtime) {
        auto_ref.ensure_native();
        return std::exchange(auto_ref.native_rt_, runtime);
    }
    /// the plan key the status block reports, 0 for none.
    static uint64_t plan_key(const TempoAuto& auto_ref) { return auto_ref.plan_key(); }
    /// True when the core sequencer (tempo_auto_*) has been built for this auto.
    static bool native_engaged(const TempoAuto& auto_ref) {
        return auto_ref.native_rt_ != nullptr;
    }
    /// the route as the core receives it (tempo.sequencing-route/v1 JSON), or
    /// empty before Tempo::configure(...).
    static std::optional<std::string> route_json(const TempoAuto& auto_ref) {
        return auto_ref.serialize_route();
    }
    /// resolve raw (segment, kind, index) triples the way a drained native tick
    /// does, and hand back the commands they named.
    static std::vector<CommandHandle> resolve_fired(TempoAuto& auto_ref,
                                                    const std::vector<uint32_t>& triples) {
        auto_ref.native_fired_.clear();
        auto_ref.resolve_native_fired(triples.data(),
                                      static_cast<int32_t>(triples.size() / 3));
        std::vector<CommandHandle> resolved;
        for (const auto& event : auto_ref.native_fired_)
            if (!event.window_end) resolved.push_back(event.command);
        auto_ref.native_fired_.clear();
        return resolved;
    }
    /// the arrive_with command a resolved kind-3 firing named, taken.
    static CommandHandle take_arrival(TempoAuto& auto_ref) { return auto_ref.take_arrival(); }
};

} // namespace tempo
