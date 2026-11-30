#include "tempo/Composer.h"
#include "internal/ConsoleLines.h"
#include "tempo/detail/Console.h"
#include "tempo/detail/NumberText.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "internal/TreeSlots.h"
#include "internal/Authoring.h"
#include "internal/AllianceSource.h"
#include "internal/AutoRegistry.h"
#include "internal/ComposerAccess.h"
#include "internal/BuildInputs.h"
#include "internal/DirectRuns.h"
#include "internal/DirectScheduler.h"
#include "internal/FreezeAhead.h"
#include "internal/FreezeTransaction.h"
#include "internal/LimitsCheck.h"
#include "internal/NativeHooks.h"
#include "internal/ResolvedFootprint.h"
#include "internal/RouteSteps.h"
#include "internal/SetlistAccess.h"
#include "tempo/ExtensionInference.h"
#include "tempo/Facade.h"
#include "tempo/Setlist.h"
#include "tempo/TempoAuto.h"

namespace tempo {
namespace {

/// `value` as Java and Python spell it in a message.
std::string shortest(double value) { return detail::number_text(value); }

/// a rotation target's or an aim target's position: a finite fraction in [0, 1].
bool is_fraction(double value) {
    return value >= 0.0 && value <= 1.0;
}

void require_target_position(double fraction) {
    if (!is_fraction(fraction)) {
        throw std::invalid_argument(
            "[Tempo] a rotation target's position is a fraction of the way along the leg,"
            " in [0, 1]; got " + shortest(fraction));
    }
}

void require_target_heading(double heading_rad) {
    if (!std::isfinite(heading_rad)) {
        throw std::invalid_argument(
            "[Tempo] a rotation target's heading must be a finite angle; got "
            + shortest(heading_rad));
    }
}

// tests/fixtures/api/setlistTo.json, messages.heading
void require_waypoint_heading(double heading_rad) {
    if (!std::isfinite(heading_rad)) {
        throw std::invalid_argument(
            "[Tempo] a waypoint heading must be a finite angle; got " + shortest(heading_rad));
    }
}

void require_turn_rate(const std::optional<double>& turn_rate_rad_s) {
    if (turn_rate_rad_s && !(std::isfinite(*turn_rate_rad_s) && *turn_rate_rad_s > 0.0)) {
        throw std::invalid_argument(
            "[Tempo] a turn rate cap must be positive and finite; got "
            + shortest(*turn_rate_rad_s));
    }
}

void require_aim_position(double fraction) {
    if (!is_fraction(fraction)) {
        throw std::invalid_argument(
            "[Tempo] an aim target's position is a fraction of the way along the leg,"
            " in [0, 1]; got " + shortest(fraction));
    }
}

/// the leaves AimEvaluator arms on; the ones that time a command (progress,
/// remaining, match_time) are refused, named as C++ spells them.
void require_aim_condition(const Condition& condition) {
    if (condition.arms_rotation()) {
        return;
    }
    const char* kind = "progress";
    switch (condition.kind()) {
        case Condition::Kind::Remaining: kind = "remaining"; break;
        case Condition::Kind::MatchTime: kind = "match_time"; break;
        default: break;
    }
    throw std::invalid_argument(
        std::string("[Tempo] a ") + kind
        + " condition cannot start an aim; use passed, entered, exited, inside, near, when or"
          " always, or a fraction of the way along the leg");
}

/// a live target is a callable `std::function`.
void require_live_target(const detail::Aim& aim) {
    if (!aim.has_target()) {
        throw std::invalid_argument("[Tempo] an aim target's supplier must be callable; got an"
                                    " empty std::function");
    }
}

// Error-severity report when allow/ignore is handed an id no avoid zone owns.
// the call itself stays a no-op, since a zone existing on only one alliance's
// pack is a legitimate reference. The C++ core has no WPILib dependency, so it
// reports the error through stderr. The message matches the Java and Python
// wrappers.
void warn_unknown_avoid_zone(const std::string& id, const char* verb) {
    if (!Tempo::is_ready()) {
        return;
    }
    const GamePack& pack = Tempo::pack();
    std::string declared;
    bool known = false;
    const int count = pack.avoid_zone_count();
    for (int i = 0; i < count; ++i) {
        const std::string zone_id = pack.avoid_zone_id(i);
        known = known || zone_id == id;
        if (!declared.empty()) {
            declared += ", ";
        }
        declared += zone_id;
    }
    if (known) {
        return;
    }
    if (!::tempo::detail::console_quiet()) std::cerr << "[Tempo] " << verb << "(Zone.named(\"" << id
              << "\")) does nothing: the loaded game pack declares no avoid zone \""
              << id << "\"."
              << (declared.empty()
                      ? std::string(" The pack declares no avoid zones at all.")
                      : " Declared avoid zones: " + declared + ".")
              << " The route still runs; fix the id, or gate the call with"
              << " GamePack::has_element(id) if it is meant to be portable across packs"
              << std::endl;
}

void require_positive(double value, const char* label) {
    if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument(std::string(label) + " must be finite and positive");
    }
}

/// a null command handle binds nothing: as a hook it would count as a
/// placeholder the wrapper then cannot run, and as a trigger it would be
/// dropped without a word. Java and Python refuse the null at the call.
CommandHandle require_command(CommandHandle command, const char* verb) {
    if (command == nullptr) {
        throw std::invalid_argument(
            std::string(verb) + "(...) needs a command; a null handle binds nothing");
    }
    return command;
}

/// the circumradius of the outline the robot is planned with: the farthest
/// vertex of the resolved footprint (Java and Python measure the same
/// footprint), or the clearance radius for a config the core cannot outline.
double resolved_circumradius_m(const detail::RobotConfig& config) {
    double circumradius_m = 0.0;
    for (const detail::Point2d& v : detail::resolved_footprint_vertices(config)) {
        circumradius_m = std::max(circumradius_m, detail::core_hypot(v.x_m, v.y_m));
    }
    return circumradius_m > 0.0 ? circumradius_m : config.robot_radius_m;
}

/// a route coordinate must lie on the loaded pack's field, within one robot
/// circumradius of the boundary. The planner accepts any target its graph
/// can reach, so an off-field target (transposed x/y, centimetres, inches)
/// would plan, drive into the wall and report the leg complete metres away.
/// the field is the pack's coordinate bounds: [0, L] x [0, W] for an
/// alwaysBlue pack and [-L/2, L/2] x [-W/2, W/2] for a fieldCenter pack, as
/// the core's planning fence reads them. Java and Python decide the same
/// cases; the shared table is tests/fixtures/api/routeBounds.json.
/// the slack exists because a robot legitimately starts with its bumpers
/// over the line and some packs measure the playing surface, not the carpet.
/// silent when Tempo is not configured: there is no pack to measure against,
/// and freeze repeats every check that needs one.
void require_on_field(double x, double y, const char* what) {
    if (!Tempo::is_ready()) {
        return;
    }
    detail::authoring_query({{"op", "bounds"},
        {"point", {detail::authoring_number(x), detail::authoring_number(y)}}, {"what", what},
        {"radius", resolved_circumradius_m(Tempo::config())}}, Tempo::pack().handle());
}

/// the leaf as the author spelled it, not as the enum spells it.
const char* condition_leaf_name(const Condition& condition) {
    switch (condition.kind()) {
        case Condition::Kind::Always: return "always()";
        case Condition::Kind::Passed: return "passed(...)";
        case Condition::Kind::Entered: return "entered(...)";
        case Condition::Kind::Exited: return "exited(...)";
        case Condition::Kind::Inside: return "inside(...)";
        case Condition::Kind::Predicate: return "when(...)";
        case Condition::Kind::Progress: return "progress(...)";
        case Condition::Kind::MatchTime: return "match_time(...)";
        case Condition::Kind::Remaining: return "remaining(...)";
        case Condition::Kind::Near: return "near(...)";
        case Condition::Kind::And: return "and_(...)";
        case Condition::Kind::Or: return "or_(...)";
        case Condition::Kind::Not: return "not_()";
        case Condition::Kind::While: return "run_while(...)";
        case Condition::Kind::Route: return "run(...)";
    }
    return "runtime";
}

/// One shared identity for "this route mirrors"; null means "it never does".
/// two routes with different identities cannot be joined in one Setlist.
const std::shared_ptr<const void>& mirroring_frame_identity() {
    static const std::shared_ptr<const void> kIdentity = std::make_shared<const int>(0);
    return kIdentity;
}

nlohmann::json authoring_legs(const std::vector<detail::SegmentSpec>& legs) {
    auto out = nlohmann::json::array();
    for (const auto& spec : legs) {
        auto keys = nlohmann::json::array();
        for (const auto& key : spec.rotation.keyframes) keys.push_back({key.at_fraction, key.angle_rad});
        auto locks = nlohmann::json::array();
        for (const auto& marker : spec.rotation.rotation_locks) {
            locks.push_back({{"kind", marker.key ? "key" : "lock"}, {"at", marker.at_fraction}});
        }
        auto crossings = nlohmann::json::array();
        for (const auto& crossing : spec.crossings) crossings.push_back(crossing.id);
        out.push_back({
            {"rotation", {{"startHeadingRad", spec.rotation.start_heading_rad},
                {"faceTravel", spec.rotation.face_travel}, {"keyframes", keys}}},
            {"rotationLocks", locks}, {"hasAim", !spec.aims.empty()},
            {"suppliedTarget", spec.target_supplier != nullptr},
            {"differential", spec.follow_mode.is_heading_coupled()},
            {"trackM", spec.follow_mode.track_m()}, {"arriveWith", spec.arrive_with != nullptr},
            {"waypointHeading", !spec.rotation.keyframes.empty()},
            {"incomingSpeed", spec.junction_from_previous
                && spec.junction_from_previous->kind == Junction::Kind::Smooth
                ? spec.junction_from_previous->velocity_fraction : 0.0},
            {"target", {detail::authoring_number(spec.target.x_m),
                        detail::authoring_number(spec.target.y_m)}}, {"crossings", crossings}});
    }
    return out;
}

std::optional<double> static_exit_heading(const std::vector<detail::SegmentSpec>& legs) {
    const auto answer = detail::authoring_query({{"op", "headings"}, {"legs", authoring_legs(legs)}});
    return answer["exitHeading"].is_null() ? std::nullopt
        : std::optional<double>(answer["exitHeading"].get<double>());
}

} // namespace

/// a routine starts out authored for Blue and mirrored against the live
/// alliance source (Blue when none is installed), the same default as Java
/// and Python; only `origin_alliance(Neutral)` opts a routine out of
/// mirroring.
std::shared_ptr<Composer::AuthorState> Composer::fresh_author_state() {
    auto state = std::make_shared<AuthorState>();
    state->authoring_id = detail::next_freeze_authoring_id();
    state->runtime_alliance_supplier = detail::live_runtime_alliance_supplier();
    state->flip_source_state = mirroring_frame_identity();
    return state;
}

Composer::Composer() : author_state_(fresh_author_state()) {
    detail::AutoRegistry::born(this);
}

Composer::~Composer() {
    if (author_state_) detail::freeze_ahead::released(author_state_.get());
    detail::AutoRegistry::gone(this);
}

Composer::Composer(std::shared_ptr<AuthorState> state) : author_state_(std::move(state)) {
    detail::AutoRegistry::born(this);
}

// an open draft is only unsafe to move when a segment draft handle is
// outstanding, those store a raw Composer*. A leg left open by to(...) holds
// only a token and lives on the AuthorState, which the move carries wholesale,
// so it is the normal resting state of a target-first chain, not an error.
namespace {
template <typename State>
bool open_draft_is_a_leg(const State& state) {
    return state.open_leg_token && state.active_draft_token
        && *state.open_leg_token == *state.active_draft_token;
}

template <typename State>
void require_movable(const State& state, const char* direction) {
    if ((state.active_draft_token || state.active_draft) && !open_draft_is_a_leg(state)) {
        throw std::logic_error(
            std::string("cannot move ") + direction + " Composer with an open segment");
    }
}
}  // namespace

Composer::Composer(Composer&& other) {
    require_movable(*other.author_state_, "from");

    // Handles store raw pointers to `other`, so its identity must not follow
    // the state into this object. Expire it before transfer/reset instead.
    other.lifetime_.reset();
    next_draft_token_ = other.next_draft_token_;
    author_state_ = std::move(other.author_state_);
    direct_auto_ = std::move(other.direct_auto_);
    lifetime_ = std::make_shared<LifetimeSentinel>();

    other.lifetime_ = std::make_shared<LifetimeSentinel>();
    other.next_draft_token_ = 0;
    other.author_state_ = fresh_author_state();
    detail::AutoRegistry::born(this);
    detail::AutoRegistry::moved(&other, this);
}

Composer& Composer::operator=(Composer&& other) {
    if (this == &other) {
        return *this;
    }

    // validate both sides before constructing the replacement or changing this.
    require_movable(*author_state_, "into");
    require_movable(*other.author_state_, "from");

    // the move constructor centralizes source invalidation, transfer, and reset.
    // Swapping with that replacement gives this a fresh identity; destruction of
    // the temporary expires this object's prior identity and all old handles.
    Composer replacement(std::move(other));
    detail::AutoRegistry::gone(this);
    using std::swap;
    swap(lifetime_, replacement.lifetime_);
    swap(next_draft_token_, replacement.next_draft_token_);
    swap(author_state_, replacement.author_state_);
    swap(direct_auto_, replacement.direct_auto_);
    detail::AutoRegistry::moved(&replacement, this);
    return *this;
}

// routine options.

void Composer::require_start_on_field(const detail::Pose2d& pose) {
    require_on_field(pose.x_m, pose.y_m, "start pose");
}

Composer Composer::start_at(double x, double y, double heading_rad) {
    return start_at(detail::Pose2d{x, y, heading_rad});
}

Composer Composer::start_at(const detail::Pose2d& pose) {
    // a route is authored against the applied config, as in Java and Python;
    // the read throws the facade's "no config is applied yet" refusal
    (void)Tempo::config();
    require_on_field(pose.x_m, pose.y_m, "start pose");
    Composer composer;
    composer.author_state_->start_pose = pose;
    composer.author_state_->rotation_chain_heading_rad = pose.heading_rad;
    return composer;
}

Composer Composer::start_at(double x, double y, double heading_rad, const Bias& bias) {
    return start_at(detail::Pose2d{x, y, heading_rad}, bias);
}

Composer Composer::start_at(const detail::Pose2d& pose, const Bias& bias) {
    Composer composer = start_at(pose);
    composer.author_state_->start_bias = bias;
    return composer;
}

Composer Composer::startless() {
    (void)Tempo::config();  // refused before Tempo::configure, as start_at is
    Composer composer;
    composer.author_state_->starts_at_live_pose = true;
    composer.author_state_->starter_leg_pending = true;
    // the heading the route starts with is the robot's as a run starts, filled
    // in then.
    composer.author_state_->rotation_chain_heading_rad = std::numeric_limits<double>::quiet_NaN();
    return composer;
}

namespace {
// tests/fixtures/api/pointToPoint.json, messages.supplierEmpty
std::string supplier_empty(int waypoint) {
    return "[Tempo] the target supplier of waypoint " + std::to_string(waypoint)
        + " answered no target as its route started; the drive fails";
}

// tests/fixtures/api/pointToPoint.json, messages.supplierThrew
std::string supplier_threw(int waypoint, const std::string& error) {
    return "[Tempo] the target supplier of waypoint " + std::to_string(waypoint)
        + " threw as its route started (" + error + "); the drive fails";
}
}  // namespace

std::optional<std::string> detail::TargetSupplier::read(double out[3], int waypoint) const {
    double x = 0.0;
    double y = 0.0;
    double heading = std::numeric_limits<double>::quiet_NaN();
    try {
        if (pose) {
            const std::optional<detail::Pose2d> value = pose();
            if (!value) return supplier_empty(waypoint);
            x = value->x_m;
            y = value->y_m;
            heading = value->heading_rad;
        } else {
            const std::optional<detail::Point2d> value = point();
            if (!value) return supplier_empty(waypoint);
            x = value->x_m;
            y = value->y_m;
        }
    } catch (const std::exception& failure) {
        return supplier_threw(waypoint, failure.what());
    } catch (...) {
        return supplier_threw(waypoint, "an exception that is not a std::exception");
    }
    if (!std::isfinite(x) || !std::isfinite(y)) return supplier_empty(waypoint);
    out[0] = x;
    out[1] = y;
    out[2] = heading;
    return std::nullopt;
}

namespace {
// tests/fixtures/api/pointToPoint.json, messages.supplierMissing
constexpr const char* kSupplierMissing = "[Tempo] a target supplier is required; got none";
// tests/fixtures/api/pointToPoint.json, messages.resetWithoutStart
constexpr const char* kResetWithoutStart =
    "[Tempo] a Composer with no start pose starts wherever the robot is and has no pose to "
    "reset odometry to; give it a start pose or stop resetting odometry";
}  // namespace

Composer& Composer::to_supplied(std::shared_ptr<const detail::TargetSupplier> supplier) {
    close_open_leg();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const uint64_t token = open_draft(detail::Point2d{nan, nan});
    draft(token).target_supplier = std::move(supplier);
    adopt_leg(token);
    return *this;
}

Composer& Composer::to(std::function<std::optional<detail::Pose2d>()> target) & {
    if (!target) throw std::invalid_argument(kSupplierMissing);
    auto supplier = std::make_shared<detail::TargetSupplier>();
    supplier->pose = std::move(target);
    return to_supplied(std::move(supplier));
}
Composer&& Composer::to(std::function<std::optional<detail::Pose2d>()> target) && {
    static_cast<Composer&>(*this).to(std::move(target));
    return std::move(*this);
}
Composer& Composer::to(std::function<std::optional<detail::Point2d>()> target) & {
    if (!target) throw std::invalid_argument(kSupplierMissing);
    auto supplier = std::make_shared<detail::TargetSupplier>();
    supplier->point = std::move(target);
    return to_supplied(std::move(supplier));
}
Composer&& Composer::to(std::function<std::optional<detail::Point2d>()> target) && {
    static_cast<Composer&>(*this).to(std::move(target));
    return std::move(*this);
}

Composer& Composer::origin_alliance(Alliance origin) & {
    ensure_authorable();
    author_state_->origin_alliance = origin;
    const bool mirrors = origin == Alliance::Blue || origin == Alliance::Red;
    author_state_->runtime_alliance_supplier =
        mirrors ? detail::live_runtime_alliance_supplier() : nullptr;
    author_state_->flip_source_state = mirrors ? mirroring_frame_identity() : nullptr;
    return *this;
}
Composer&& Composer::origin_alliance(Alliance origin) && {
    static_cast<Composer&>(*this).origin_alliance(origin);
    return std::move(*this);
}

Composer::NamedBuilder Composer::named(std::string name) {
    return NamedBuilder(std::move(name));
}

Composer::NamedBuilder::NamedBuilder(std::string name) : name_(std::move(name)) {
    detail::AutoRegistry::require_name(name_);
}

Composer Composer::NamedBuilder::register_route(Composer composer) const {
    detail::AutoRegistry::declared(name_, composer);
    composer.author_state_->auto_name = name_;
    return composer;
}

Composer& Composer::finally_do(std::function<void()> action) & {
    ensure_authorable();
    if (!action) {
        throw std::invalid_argument("[Tempo] a run's command is required here; got none");
    }
    author_state_->finally_actions.push_back(std::move(action));
    return *this;
}
Composer&& Composer::finally_do(std::function<void()> action) && {
    static_cast<Composer&>(*this).finally_do(std::move(action));
    return std::move(*this);
}

Composer& Composer::reset_odometry(bool reset) & {
    ensure_authorable();
    author_state_->reset_odometry = reset;
    return *this;
}
Composer&& Composer::reset_odometry(bool reset) && {
    static_cast<Composer&>(*this).reset_odometry(reset);
    return std::move(*this);
}

Composer& Composer::preplan_ahead(int n) & {
    ensure_authorable();
    author_state_->preplan_ahead = n < 0 ? 0 : n;
    return *this;
}
Composer&& Composer::preplan_ahead(int n) && {
    static_cast<Composer&>(*this).preplan_ahead(n);
    return std::move(*this);
}

// the leg an option applies to. Options are written after their target, so one
// is always open; the absence of one is an authoring error and is named.
Composer::SegmentDraft& Composer::leg_draft() {
    // a step's freeze closed the open leg; undoing it gives the leg back.
    detail::freeze_ahead::undo(author_state_.get());
    if (!author_state_->open_leg_token) {
        throw std::logic_error(
            "leg options follow the leg they apply to; write .to(target) first, "
            "then the options for that leg");
    }
    return draft(*author_state_->open_leg_token);
}

void Composer::close_open_leg() {
    // a step's freeze closed the open leg; undoing it gives the leg back.
    detail::freeze_ahead::undo(author_state_.get());
    if (!author_state_->open_leg_token) return;
    uint64_t token = *author_state_->open_leg_token;
    author_state_->open_leg_token.reset();
    commit_segment(token);
}

void Composer::adopt_leg(uint64_t token) {
    SegmentDraft& value = draft(token);
    if (author_state_->open_leg_exit_junction) {
        // the previous leg said how to leave it; this leg records how it was entered.
        value.values.junction = *author_state_->open_leg_exit_junction;
        author_state_->open_leg_exit_junction.reset();
    }
    author_state_->open_leg_token = token;
    // the first leg a startless route opens is its starter's; any later one is not.
    author_state_->starter_leg_open = author_state_->starter_leg_pending;
    author_state_->starter_leg_pending = false;
}

Composer& Composer::to(const detail::Point2d& target) & {
    require_on_field(target.x_m, target.y_m, "target");
    close_open_leg();
    adopt_leg(open_draft(target));
    return *this;
}
Composer&& Composer::to(const detail::Point2d& target) && {
    static_cast<Composer&>(*this).to(target);
    return std::move(*this);
}
Composer& Composer::to(const detail::Pose2d& target) & {
    require_on_field(target.x_m, target.y_m, "target");
    require_waypoint_heading(target.heading_rad);
    close_open_leg();
    adopt_leg(open_draft(target));
    return *this;
}
Composer&& Composer::to(const detail::Pose2d& target) && {
    static_cast<Composer&>(*this).to(target);
    return std::move(*this);
}
Composer& Composer::to(double x, double y) & { return to(detail::Point2d{x, y}); }
Composer&& Composer::to(double x, double y) && {
    static_cast<Composer&>(*this).to(x, y);
    return std::move(*this);
}
Composer& Composer::to(double x, double y, double heading_rad) & {
    require_waypoint_heading(heading_rad);
    to(x, y);
    set_end_heading(*author_state_->open_leg_token, heading_rad);
    return *this;
}
Composer&& Composer::to(double x, double y, double heading_rad) && {
    static_cast<Composer&>(*this).to(x, y, heading_rad);
    return std::move(*this);
}
Composer& Composer::to(const detail::Point2d& target, const Bias& bias) & {
    to(target);
    leg_draft().bias = bias;
    return *this;
}
Composer&& Composer::to(const detail::Point2d& target, const Bias& bias) && {
    static_cast<Composer&>(*this).to(target, bias);
    return std::move(*this);
}
Composer& Composer::to(const detail::Pose2d& target, const Bias& bias) & {
    to(target);
    leg_draft().bias = bias;
    return *this;
}
Composer&& Composer::to(const detail::Pose2d& target, const Bias& bias) && {
    static_cast<Composer&>(*this).to(target, bias);
    return std::move(*this);
}
Composer& Composer::to(double x, double y, const Bias& bias) & {
    return to(detail::Point2d{x, y}, bias);
}
Composer&& Composer::to(double x, double y, const Bias& bias) && {
    static_cast<Composer&>(*this).to(x, y, bias);
    return std::move(*this);
}
Composer& Composer::to(double x, double y, double heading_rad, const Bias& bias) & {
    to(x, y, heading_rad);
    leg_draft().bias = bias;
    return *this;
}
Composer&& Composer::to(double x, double y, double heading_rad, const Bias& bias) && {
    static_cast<Composer&>(*this).to(x, y, heading_rad, bias);
    return std::move(*this);
}


// leg options, binding to the leg they follow
//
// each verb is written once against `&` and forwarded from `&&`, matching the
// rest of Composer's ref-qualified surface.
#define TEMPO_LEG_VERB(SIG, CALL)                                              \
    Composer&& Composer::SIG && {                                              \
        static_cast<Composer&>(*this).CALL;                                    \
        return std::move(*this);                                               \
    }

Composer::SegmentDraft* Composer::open_leg_or_null() {
    ensure_authorable();
    if (!author_state_->open_leg_token) return nullptr;
    return &draft(*author_state_->open_leg_token);
}

Composer& Composer::arrival(const Arrival& arrival) & {
    // Sticky: the default junction for every later leg, and, when a leg is
    // open, how that leg is left (carried onto the NEXT segment's entry).
    ensure_authorable();
    author_state_->defaults.junction = arrival.junction();
    if (author_state_->open_leg_token) {
        author_state_->open_leg_exit_junction = arrival.junction();
    }
    return *this;
}
TEMPO_LEG_VERB(arrival(const Arrival& arrival), arrival(arrival))

Composer& Composer::run_before(CommandHandle command) & {
    leg_draft().run_before.push_back(require_command(command, "run_before"));
    return *this;
}
TEMPO_LEG_VERB(run_before(CommandHandle command), run_before(command))

Composer& Composer::run(double from, double to, CommandHandle command) & {
    require_command(command, "run");
    if (!std::isfinite(from) || !std::isfinite(to) || from < 0.0 || to < from || to > 1.0)
        throw std::invalid_argument("[Tempo] a run window must satisfy 0 <= from <= to <= 1");
    SegmentDraft& value = leg_draft();
    value.timed_triggers.push_back(TimedTrigger{command, from, TimedTrigger::Mode::PathProgress,
        static_cast<uint32_t>(value.timed_triggers.size() + 1), to, {}});
    return *this;
}
TEMPO_LEG_VERB(run(double from, double to, CommandHandle command), run(from, to, command))

Composer& Composer::run_after(CommandHandle command) & {
    leg_draft().run_after.push_back(require_command(command, "run_after"));
    return *this;
}
TEMPO_LEG_VERB(run_after(CommandHandle command), run_after(command))

Composer& Composer::give_up_after(double duration_s) & {
    require_positive(duration_s, "give_up_after duration");
    leg_draft().timeout_s = duration_s;
    return *this;
}
TEMPO_LEG_VERB(give_up_after(double duration_s), give_up_after(duration_s))

Composer& Composer::end_when(const Condition& check) & {
    if (check.kind() != Condition::Kind::Predicate || !check.predicate()) {
        throw std::invalid_argument("end_when requires a Condition::when check");
    }
    leg_draft().until = {check};
    return *this;
}
TEMPO_LEG_VERB(end_when(const Condition& check), end_when(check))

Composer& Composer::end_when(std::function<bool()> trigger) & {
    if (!trigger) {
        leg_draft().until.clear();
        return *this;
    }
    return end_when(Condition::when(std::move(trigger)));
}
TEMPO_LEG_VERB(end_when(std::function<bool()> trigger), end_when(std::move(trigger)))

Composer& Composer::run_on_failure(CommandHandle fallback) & {
    require_command(fallback, "run_on_failure");
    SegmentDraft& value = leg_draft();
    // the deadline is stated once, by give_up_after, so the watchdog and the
    // fallback cannot name two different times. Without one, only a stall fires it.
    value.fail_case_timeout_s = value.timeout_s;
    value.fail_case_fallback = fallback;
    return *this;
}
TEMPO_LEG_VERB(run_on_failure(CommandHandle fallback), run_on_failure(fallback))

Composer& Composer::arrive_with(CommandHandle command) & {
    SegmentDraft& value = leg_draft();
    if (command == nullptr) {
        throw std::invalid_argument("[Tempo] arriveWith needs a command; got none");
    }
    if (value.arrive_with != nullptr) {
        throw std::logic_error(
            "[Tempo] a waypoint takes one arriveWith command; this one already has one");
    }
    value.arrive_with = command;
    value.arrive_with_fraction.reset();
    return *this;
}
TEMPO_LEG_VERB(arrive_with(CommandHandle command), arrive_with(command))

Composer& Composer::arrive_with(double fraction, CommandHandle command) & {
    SegmentDraft& value = leg_draft();
    if (!(fraction >= 0.0 && fraction <= 1.0)) {
        throw std::invalid_argument(
            "[Tempo] arriveWith's fraction must be between 0 and 1; got " + shortest(fraction));
    }
    arrive_with(command);
    value.arrive_with_fraction = fraction;
    return *this;
}
TEMPO_LEG_VERB(arrive_with(double fraction, CommandHandle command), arrive_with(fraction, command))

Composer& Composer::arrive_within(double translation_m, double rotation_rad) & {
    // a negative tolerance is never met, so the leg would run to its timeout.
    if (!std::isfinite(translation_m) || translation_m < 0.0
            || !std::isfinite(rotation_rad) || rotation_rad < 0.0) {
        throw std::invalid_argument("tolerances must be finite and non-negative");
    }
    SegmentDraft& value = leg_draft();
    value.translation_tolerance_m = translation_m;
    value.rotation_tolerance_rad = rotation_rad;
    return *this;
}
TEMPO_LEG_VERB(arrive_within(double translation_m, double rotation_rad),
               arrive_within(translation_m, rotation_rad))

Composer& Composer::speed(Speed level) & {
    limits(speed_of(level, Tempo::config()));
    // resolved again against the config each runtime is built from, so a live
    // speed limit in the config reaches the leg.
    author_state_->defaults.speed_level = level;
    if (author_state_->starter_leg_open) {
        if (SegmentDraft* leg = open_leg_or_null()) leg->values.speed_level = level;
    }
    return *this;
}
TEMPO_LEG_VERB(speed(Speed level), speed(level))

Composer& Composer::limits(const TrajectoryConstraints& constraints) & {
    ensure_authorable();
    require_positive(constraints.max_velocity_mps, "max_velocity_mps");
    require_positive(constraints.max_acceleration_mps2, "max_acceleration_mps2");
    require_positive(constraints.max_centripetal_mps2, "max_centripetal_mps2");
    const auto require_non_negative = [](double value, const char* label) {
        if (!std::isfinite(value) || value < 0.0) {
            throw std::invalid_argument(std::string(label) + " must be finite and non-negative");
        }
    };
    require_non_negative(constraints.start_velocity_mps, "start_velocity_mps");
    require_non_negative(constraints.end_velocity_mps, "end_velocity_mps");
    require_non_negative(constraints.max_steer_rate_radps, "max_steer_rate_radps");
    require_non_negative(constraints.max_angular_velocity_rad_s, "max_angular_velocity_rad_s");
    require_non_negative(constraints.max_angular_acceleration_rad_s2, "max_angular_acceleration_rad_s2");
    author_state_->defaults.constraints = constraints;
    author_state_->defaults.speed_level.reset();
    if (author_state_->starter_leg_open) {
        if (SegmentDraft* leg = open_leg_or_null()) {
            leg->values.constraints = constraints;
            leg->values.speed_level.reset();
        }
    }
    return *this;
}
TEMPO_LEG_VERB(limits(const TrajectoryConstraints& constraints), limits(constraints))

Composer& Composer::limits(double velocity, double acceleration, double centripetal,
                          double angular_velocity, double angular_acceleration) & {
    return limits(TrajectoryConstraints{velocity, acceleration, centripetal,
        0.0, 0.0, 0.0, angular_velocity, angular_acceleration});
}
TEMPO_LEG_VERB(limits(double velocity, double acceleration, double centripetal,
                     double angular_velocity, double angular_acceleration),
               limits(velocity, acceleration, centripetal, angular_velocity, angular_acceleration))

Composer& Composer::limits(double max_velocity_mps, double max_acceleration_mps2,
                          double max_centripetal_mps2) & {
    return limits(TrajectoryConstraints{
        max_velocity_mps, max_acceleration_mps2, max_centripetal_mps2});
}
TEMPO_LEG_VERB(limits(double max_velocity_mps, double max_acceleration_mps2,
                      double max_centripetal_mps2),
               limits(max_velocity_mps, max_acceleration_mps2, max_centripetal_mps2))

Composer& Composer::stay_within(const Region& region) & {
    leg_draft().keep_in.push_back(region.as_keep_in());
    return *this;
}
TEMPO_LEG_VERB(stay_within(const Region& region), stay_within(region))

Composer& Composer::avoid(const Region& region) & {
    ensure_authorable();
    author_state_->custom_avoid_zones.push_back(region.as_avoid_region());
    return *this;
}
TEMPO_LEG_VERB(avoid(const Region& region), avoid(region))

Composer& Composer::run(const Condition& when, CommandHandle command) & {
    require_command(command, "run");
    switch (when.kind()) {
        case Condition::Kind::Progress: {
            SegmentDraft& value = leg_draft();
            value.timed_triggers.push_back(TimedTrigger{
                command, when.trigger_value(), TimedTrigger::Mode::PathProgress,
                static_cast<uint32_t>(value.timed_triggers.size() + 1), {}, {}});
            return *this;
        }
        // AutoSeconds is a legacy (non-explicit) mode on the wire, so it carries no
        // declaration id, the engine orders it by the auto clock, not by declaration.
        case Condition::Kind::MatchTime: {
            leg_draft().timed_triggers.push_back(TimedTrigger{
                command, when.trigger_value(), TimedTrigger::Mode::AutoSeconds, 0, {}, {}});
            return *this;
        }
        // The core evaluates the distance against the live plan. It is stored in
        // the trigger's value field, which also holds fraction and time thresholds.
        case Condition::Kind::Remaining: {
            leg_draft().timed_triggers.push_back(TimedTrigger{
                command, when.trigger_value(), TimedTrigger::Mode::Condition, 0, {}, when});
            return *this;
        }
        case Condition::Kind::Passed:
        case Condition::Kind::Entered:
        case Condition::Kind::Exited:
        case Condition::Kind::Inside:
        case Condition::Kind::Predicate:
        case Condition::Kind::Near:
        case Condition::Kind::And:
        case Condition::Kind::Or:
        case Condition::Kind::Not: {
            require_known_trigger_element(when);
            leg_draft().timed_triggers.push_back(TimedTrigger{
                command, 0.0, TimedTrigger::Mode::Condition, 0, {}, when});
            return *this;
        }
        default:
            throw std::invalid_argument(
                std::string("Condition::") + condition_leaf_name(when)
                + " cannot fire a command mid-leg; use"
                  " Condition::progress/remaining/match_time/passed/entered/exited/inside/near"
                  "/when or a combination here, or run(0, 1, ...) for a command that starts"
                  " with the leg");
    }
}
TEMPO_LEG_VERB(run(const Condition& when, CommandHandle command), run(when, command))

Composer& Composer::run_while(const Condition& condition, CommandHandle command) & {
    require_command(command, "run_while");
    const Condition watched = Condition::while_holds(condition);
    require_known_trigger_element(condition);
    leg_draft().timed_triggers.push_back(TimedTrigger{
        command, 0.0, TimedTrigger::Mode::Condition, 0, {}, watched});
    return *this;
}
TEMPO_LEG_VERB(run_while(const Condition& condition, CommandHandle command),
               run_while(condition, command))



Composer& Composer::stay_within(const Zone& zone) & {
    leg_draft().keep_in.push_back(element_region(zone.id, 0.0));
    return *this;
}
TEMPO_LEG_VERB(stay_within(const Zone& zone), stay_within(zone))

Composer& Composer::allow(const Zone& zone) & {
    ensure_authorable();
    std::string id = zone.id;
    warn_unknown_avoid_zone(id, "allow");
    author_state_->avoid_mask_ops.push_back([id](uint64_t mask) {
        return mask | Tempo::pack().avoid_zone_mask(id);
    });
    return *this;
}
TEMPO_LEG_VERB(allow(const Zone& zone), allow(zone))

Composer& Composer::ignore(const Zone& zone) & {
    ensure_authorable();
    std::string id = zone.id;
    warn_unknown_avoid_zone(id, "ignore");
    author_state_->avoid_mask_ops.push_back([id](uint64_t mask) {
        return mask & ~Tempo::pack().avoid_zone_mask(id);
    });
    return *this;
}
TEMPO_LEG_VERB(ignore(const Zone& zone), ignore(zone))

/// resolve a `.cross()` id against the loaded game pack.
///
/// a pure string lookup against a pack that is already loaded by the time
/// `cross()` can be called, so it runs at the call site rather than inside the
/// planner, where the throw would come out of the periodic loop mid-match.
/// silent when no pack is loaded yet: the freeze-time pass repeats it once
/// there is one.
void Composer::require_crossable_terrain(const std::string& id) {
    if (!Tempo::is_ready()) {
        return;
    }
    detail::authoring_query({{"op", "cross"}, {"id", id}}, Tempo::pack().handle());
}

Composer& Composer::cross(const Terrain& terrain) & {
    terrain.validate_crossing();
    require_crossable_terrain(terrain.id());
    leg_draft().crossings.push_back(detail::SegmentSpec::Crossing{
        terrain.id(), 2 * terrain.crossing_depth_m_, detail::GeometryAccess::target_point(terrain), terrain.heading_rad()});
    return *this;
}
TEMPO_LEG_VERB(cross(const Terrain& terrain), cross(terrain))

namespace {

// the live targets aim_target takes.
using PointSupplier = std::function<std::optional<detail::Point2d>()>;
using HeadingSupplier = std::function<std::optional<double>()>;

detail::Aim toward(const detail::Pose2d& pose) {
    return detail::Aim::toward(detail::Point2d{pose.x_m, pose.y_m});
}

}  // namespace

Composer& Composer::rotation_target(double fraction, double heading_rad) & {
    return add_rotation_target(fraction, heading_rad, std::nullopt);
}
TEMPO_LEG_VERB(rotation_target(double fraction, double heading_rad),
               rotation_target(fraction, heading_rad))
Composer& Composer::rotation_target(double fraction, double heading_rad, double rate_rad_s) & {
    return add_rotation_target(fraction, heading_rad, rate_rad_s);
}
TEMPO_LEG_VERB(rotation_target(double fraction, double heading_rad, double rate_rad_s),
               rotation_target(fraction, heading_rad, rate_rad_s))

Composer& Composer::aim_target(const detail::Point2d& point) & {
    return aim_whole_leg(detail::Aim::toward(point), std::nullopt);
}
TEMPO_LEG_VERB(aim_target(const detail::Point2d& point), aim_target(point))
Composer& Composer::aim_target(const detail::Point2d& point, double rate_rad_s) & {
    return aim_whole_leg(detail::Aim::toward(point), rate_rad_s);
}
TEMPO_LEG_VERB(aim_target(const detail::Point2d& point, double rate_rad_s),
               aim_target(point, rate_rad_s))
Composer& Composer::aim_target(const detail::Pose2d& pose) & {
    return aim_whole_leg(toward(pose), std::nullopt);
}
TEMPO_LEG_VERB(aim_target(const detail::Pose2d& pose), aim_target(pose))
Composer& Composer::aim_target(const detail::Pose2d& pose, double rate_rad_s) & {
    return aim_whole_leg(toward(pose), rate_rad_s);
}
TEMPO_LEG_VERB(aim_target(const detail::Pose2d& pose, double rate_rad_s),
               aim_target(pose, rate_rad_s))
Composer& Composer::aim_target(PointSupplier point) & {
    return aim_whole_leg(detail::Aim::toward(std::move(point)), std::nullopt);
}
TEMPO_LEG_VERB(aim_target(PointSupplier point),
               aim_target(std::move(point)))
Composer& Composer::aim_target(PointSupplier point, double rate_rad_s) & {
    return aim_whole_leg(detail::Aim::toward(std::move(point)), rate_rad_s);
}
TEMPO_LEG_VERB(aim_target(PointSupplier point, double rate_rad_s),
               aim_target(std::move(point), rate_rad_s))
Composer& Composer::aim_target(HeadingSupplier heading_rad) & {
    return aim_whole_leg(detail::Aim::heading(std::move(heading_rad)),
        std::nullopt);
}
TEMPO_LEG_VERB(aim_target(HeadingSupplier heading_rad),
               aim_target(std::move(heading_rad)))
Composer& Composer::aim_target(HeadingSupplier heading_rad, double rate_rad_s) & {
    return aim_whole_leg(detail::Aim::heading(std::move(heading_rad)),
        rate_rad_s);
}
TEMPO_LEG_VERB(aim_target(HeadingSupplier heading_rad, double rate_rad_s),
               aim_target(std::move(heading_rad), rate_rad_s))

Composer& Composer::aim_target(double fraction, const detail::Point2d& point) & {
    return aim_from(fraction, detail::Aim::toward(point), std::nullopt);
}
TEMPO_LEG_VERB(aim_target(double fraction, const detail::Point2d& point), aim_target(fraction, point))
Composer& Composer::aim_target(double fraction, const detail::Point2d& point, double rate_rad_s) & {
    return aim_from(fraction, detail::Aim::toward(point), rate_rad_s);
}
TEMPO_LEG_VERB(aim_target(double fraction, const detail::Point2d& point, double rate_rad_s),
               aim_target(fraction, point, rate_rad_s))
Composer& Composer::aim_target(double fraction, const detail::Pose2d& pose) & {
    return aim_from(fraction, toward(pose), std::nullopt);
}
TEMPO_LEG_VERB(aim_target(double fraction, const detail::Pose2d& pose), aim_target(fraction, pose))
Composer& Composer::aim_target(double fraction, const detail::Pose2d& pose, double rate_rad_s) & {
    return aim_from(fraction, toward(pose), rate_rad_s);
}
TEMPO_LEG_VERB(aim_target(double fraction, const detail::Pose2d& pose, double rate_rad_s),
               aim_target(fraction, pose, rate_rad_s))
Composer& Composer::aim_target(double fraction, PointSupplier point) & {
    return aim_from(fraction, detail::Aim::toward(std::move(point)),
        std::nullopt);
}
TEMPO_LEG_VERB(aim_target(double fraction, PointSupplier point),
               aim_target(fraction, std::move(point)))
Composer& Composer::aim_target(double fraction, PointSupplier point, double rate_rad_s) & {
    return aim_from(fraction, detail::Aim::toward(std::move(point)),
        rate_rad_s);
}
TEMPO_LEG_VERB(aim_target(double fraction, PointSupplier point, double rate_rad_s),
               aim_target(fraction, std::move(point), rate_rad_s))
Composer& Composer::aim_target(double fraction, HeadingSupplier heading_rad) & {
    return aim_from(fraction, detail::Aim::heading(std::move(heading_rad)),
        std::nullopt);
}
TEMPO_LEG_VERB(aim_target(double fraction, HeadingSupplier heading_rad),
               aim_target(fraction, std::move(heading_rad)))
Composer& Composer::aim_target(double fraction, HeadingSupplier heading_rad, double rate_rad_s) & {
    return aim_from(fraction, detail::Aim::heading(std::move(heading_rad)),
        rate_rad_s);
}
TEMPO_LEG_VERB(aim_target(double fraction, HeadingSupplier heading_rad, double rate_rad_s),
               aim_target(fraction, std::move(heading_rad), rate_rad_s))

Composer& Composer::aim_target(double from, double to, const detail::Point2d& point) & {
    return aim_window(from, to, detail::Aim::toward(point), std::nullopt);
}
TEMPO_LEG_VERB(aim_target(double from, double to, const detail::Point2d& point),
               aim_target(from, to, point))
Composer& Composer::aim_target(double from, double to, const detail::Point2d& point, double rate_rad_s) & {
    return aim_window(from, to, detail::Aim::toward(point), rate_rad_s);
}
TEMPO_LEG_VERB(aim_target(double from, double to, const detail::Point2d& point, double rate_rad_s),
               aim_target(from, to, point, rate_rad_s))
Composer& Composer::aim_target(double from, double to, const detail::Pose2d& pose) & {
    return aim_window(from, to, toward(pose), std::nullopt);
}
TEMPO_LEG_VERB(aim_target(double from, double to, const detail::Pose2d& pose), aim_target(from, to, pose))
Composer& Composer::aim_target(double from, double to, const detail::Pose2d& pose, double rate_rad_s) & {
    return aim_window(from, to, toward(pose), rate_rad_s);
}
TEMPO_LEG_VERB(aim_target(double from, double to, const detail::Pose2d& pose, double rate_rad_s),
               aim_target(from, to, pose, rate_rad_s))
Composer& Composer::aim_target(double from, double to, PointSupplier point) & {
    return aim_window(from, to, detail::Aim::toward(std::move(point)),
        std::nullopt);
}
TEMPO_LEG_VERB(aim_target(double from, double to, PointSupplier point),
               aim_target(from, to, std::move(point)))
Composer& Composer::aim_target(double from, double to, PointSupplier point, double rate_rad_s) & {
    return aim_window(from, to, detail::Aim::toward(std::move(point)),
        rate_rad_s);
}
TEMPO_LEG_VERB(aim_target(double from, double to, PointSupplier point, double rate_rad_s),
               aim_target(from, to, std::move(point), rate_rad_s))
Composer& Composer::aim_target(double from, double to, HeadingSupplier heading_rad) & {
    return aim_window(from, to, detail::Aim::heading(std::move(heading_rad)),
        std::nullopt);
}
TEMPO_LEG_VERB(aim_target(double from, double to, HeadingSupplier heading_rad),
               aim_target(from, to, std::move(heading_rad)))
Composer& Composer::aim_target(double from, double to, HeadingSupplier heading_rad, double rate_rad_s) & {
    return aim_window(from, to, detail::Aim::heading(std::move(heading_rad)),
        rate_rad_s);
}
TEMPO_LEG_VERB(aim_target(double from, double to, HeadingSupplier heading_rad, double rate_rad_s),
               aim_target(from, to, std::move(heading_rad), rate_rad_s))

Composer& Composer::aim_target(const Condition& condition, const detail::Point2d& point) & {
    return aim_when(condition, detail::Aim::toward(point), std::nullopt);
}
TEMPO_LEG_VERB(aim_target(const Condition& condition, const detail::Point2d& point),
               aim_target(condition, point))
Composer& Composer::aim_target(const Condition& condition, const detail::Point2d& point, double rate_rad_s) & {
    return aim_when(condition, detail::Aim::toward(point), rate_rad_s);
}
TEMPO_LEG_VERB(aim_target(const Condition& condition, const detail::Point2d& point, double rate_rad_s),
               aim_target(condition, point, rate_rad_s))
Composer& Composer::aim_target(const Condition& condition, const detail::Pose2d& pose) & {
    return aim_when(condition, toward(pose), std::nullopt);
}
TEMPO_LEG_VERB(aim_target(const Condition& condition, const detail::Pose2d& pose),
               aim_target(condition, pose))
Composer& Composer::aim_target(const Condition& condition, const detail::Pose2d& pose, double rate_rad_s) & {
    return aim_when(condition, toward(pose), rate_rad_s);
}
TEMPO_LEG_VERB(aim_target(const Condition& condition, const detail::Pose2d& pose, double rate_rad_s),
               aim_target(condition, pose, rate_rad_s))
Composer& Composer::aim_target(const Condition& condition, PointSupplier point) & {
    return aim_when(condition, detail::Aim::toward(std::move(point)),
        std::nullopt);
}
TEMPO_LEG_VERB(aim_target(const Condition& condition, PointSupplier point),
               aim_target(condition, std::move(point)))
Composer& Composer::aim_target(const Condition& condition, PointSupplier point, double rate_rad_s) & {
    return aim_when(condition, detail::Aim::toward(std::move(point)),
        rate_rad_s);
}
TEMPO_LEG_VERB(aim_target(const Condition& condition, PointSupplier point, double rate_rad_s),
               aim_target(condition, std::move(point), rate_rad_s))
Composer& Composer::aim_target(const Condition& condition, HeadingSupplier heading_rad) & {
    return aim_when(condition, detail::Aim::heading(std::move(heading_rad)),
        std::nullopt);
}
TEMPO_LEG_VERB(aim_target(const Condition& condition, HeadingSupplier heading_rad),
               aim_target(condition, std::move(heading_rad)))
Composer& Composer::aim_target(const Condition& condition, HeadingSupplier heading_rad, double rate_rad_s) & {
    return aim_when(condition, detail::Aim::heading(std::move(heading_rad)),
        rate_rad_s);
}
TEMPO_LEG_VERB(aim_target(const Condition& condition, HeadingSupplier heading_rad, double rate_rad_s),
               aim_target(condition, std::move(heading_rad), rate_rad_s))

Composer& Composer::add_rotation_target(double fraction, double heading_rad,
                                        std::optional<double> turn_rate_rad_s) {
    require_target_position(fraction);
    require_target_heading(heading_rad);
    require_turn_rate(turn_rate_rad_s);
    SegmentDraft& value = leg_draft();
    value.keyframes.push_back({fraction, heading_rad, turn_rate_rad_s});
    value.has_rotation_target = true;
    return *this;
}

Composer& Composer::aim_whole_leg(detail::Aim aim, std::optional<double> turn_rate_rad_s) {
    require_live_target(aim);
    require_turn_rate(turn_rate_rad_s);
    if (turn_rate_rad_s) aim = aim.turning_at(*turn_rate_rad_s);
    add_aim(aim.from(0.0), true);
    return *this;
}

Composer& Composer::aim_from(double fraction, detail::Aim aim,
                             std::optional<double> turn_rate_rad_s) {
    require_aim_position(fraction);
    require_live_target(aim);
    require_turn_rate(turn_rate_rad_s);
    if (turn_rate_rad_s) aim = aim.turning_at(*turn_rate_rad_s);
    add_aim(aim.from(fraction), false);
    return *this;
}

Composer& Composer::aim_window(double from, double to, detail::Aim aim,
                               std::optional<double> turn_rate_rad_s) {
    require_aim_position(from);
    require_aim_position(to);
    if (!(from < to)) {
        throw std::invalid_argument("[Tempo] an aim target's window must start before it ends; got "
                                    + shortest(from) + " to " + shortest(to));
    }
    require_live_target(aim);
    require_turn_rate(turn_rate_rad_s);
    if (turn_rate_rad_s) aim = aim.turning_at(*turn_rate_rad_s);
    // a window that runs to the end of the leg is the same aim as one armed at `from`.
    aim = aim.from(from);
    add_aim(to < 1.0 ? aim.until(to) : aim, false);
    return *this;
}

Composer& Composer::aim_when(const Condition& condition, detail::Aim aim,
                             std::optional<double> turn_rate_rad_s) {
    require_aim_condition(condition);
    // same id policy as run: an aim gated on an id that names no zone is a
    // rotation that never arms, so the id is resolved here.
    require_known_trigger_element(condition);
    require_live_target(aim);
    require_turn_rate(turn_rate_rad_s);
    if (turn_rate_rad_s) aim = aim.turning_at(*turn_rate_rad_s);
    add_aim(aim.when(condition), false);
    return *this;
}

namespace {
double lock_position(double position) {
    if (!(position >= 0.0 && position <= 1.0)) {
        throw std::invalid_argument(
            "[Tempo] a Rotation Lock or Key position must be a fraction from 0 to 1; got "
            + shortest(position));
    }
    return position;
}
}  // namespace

Composer& Composer::rotation_lock(double position) & {
    auto& draft = leg_draft();
    draft.rotation_locks.push_back({lock_position(position), false});
    return *this;
}
TEMPO_LEG_VERB(rotation_lock(double position), rotation_lock(position))

Composer& Composer::rotation_key(double position) & {
    auto& draft = leg_draft();
    draft.rotation_locks.push_back({lock_position(position), true});
    return *this;
}
TEMPO_LEG_VERB(rotation_key(double position), rotation_key(position))

Composer& Composer::facing_travel() & {
    leg_draft().face_travel = true;
    return *this;
}
TEMPO_LEG_VERB(facing_travel(), facing_travel())

Composer& Composer::control(const Control& mode) & {
    SegmentDraft* leg = open_leg_or_null();
    author_state_->defaults.follow = mode;
    if (leg) leg->values.follow = mode;
    return *this;
}
TEMPO_LEG_VERB(control(const Control& mode), control(mode))

Composer& Composer::gains(const FollowerGains& value) & {
    SegmentDraft* leg = open_leg_or_null();
    author_state_->defaults.gains = value;
    if (leg) leg->values.gains = value;
    return *this;
}
TEMPO_LEG_VERB(gains(const FollowerGains& gains), gains(gains))

Composer& Composer::gains(const PidConstants& translation, const PidConstants& rotation) & {
    return gains(FollowerGains{translation, rotation});
}
TEMPO_LEG_VERB(gains(const PidConstants& translation, const PidConstants& rotation),
               gains(translation, rotation))

Composer& Composer::gains(std::nullopt_t) & {
    SegmentDraft* leg = open_leg_or_null();
    author_state_->defaults.gains.reset();
    if (leg) leg->values.gains.reset();
    return *this;
}
TEMPO_LEG_VERB(gains(std::nullopt_t value), gains(value))

Composer& Composer::replanning(const ReplanSettings& settings) & {
    SegmentDraft* leg = open_leg_or_null();
    author_state_->defaults.replan = settings;
    author_state_->defaults.replan_config.reset();
    if (leg) {
        leg->values.replan = settings;
        leg->values.replan_config.reset();
    }
    return *this;
}
TEMPO_LEG_VERB(replanning(const ReplanSettings& settings), replanning(settings))

Composer& Composer::replanning(const ReplanningConfigs& config) & {
    SegmentDraft* leg = open_leg_or_null();
    auto kept = std::make_shared<const ReplanningConfigs>(config);
    author_state_->defaults.replan = config.unread_settings();
    author_state_->defaults.replan_config = kept;
    if (leg) {
        leg->values.replan = config.unread_settings();
        leg->values.replan_config = kept;
    }
    return *this;
}
TEMPO_LEG_VERB(replanning(const ReplanningConfigs& config), replanning(config))

Composer& Composer::replanning(std::nullopt_t) & {
    SegmentDraft* leg = open_leg_or_null();
    author_state_->defaults.replan.reset();
    author_state_->defaults.replan_config.reset();
    if (leg) {
        leg->values.replan.reset();
        leg->values.replan_config.reset();
    }
    return *this;
}
TEMPO_LEG_VERB(replanning(std::nullopt_t value), replanning(value))

Composer& Composer::no_replanning() & {
    return replanning(ReplanSettings::defaults().disabled());
}
TEMPO_LEG_VERB(no_replanning(), no_replanning())

Composer& Composer::curve(CurveStyle style) & {
    SegmentDraft* leg = open_leg_or_null();
    author_state_->defaults.curve = style;
    if (leg) leg->values.curve = style;
    return *this;
}
TEMPO_LEG_VERB(curve(CurveStyle style), curve(style))

Composer& Composer::extension(RobotExtension value) & {
    SegmentDraft* leg = open_leg_or_null();
    author_state_->defaults.extension = value;
    if (leg) leg->values.extension = value;
    return *this;
}
TEMPO_LEG_VERB(extension(RobotExtension extension), extension(extension))

#undef TEMPO_LEG_VERB

uint64_t Composer::open_draft(const detail::Point2d& target) {
    ensure_authorable();
    const uint64_t token = ++next_draft_token_;
    author_state_->active_draft_token = token;
    author_state_->active_draft.emplace(SegmentDraft{target, author_state_->defaults});
    author_state_->active_draft_open = true;
    author_state_->active_draft_lifetime = lifetime_;
    return token;
}

uint64_t Composer::open_draft(const detail::Pose2d& target_pose) {
    const uint64_t token = open_draft(detail::Point2d{target_pose.x_m, target_pose.y_m});
    set_end_heading(token, target_pose.heading_rad);
    return token;
}

bool Composer::is_frozen() const {
    // a freeze a step ahead of a pick made is not robot code's.
    return author_state_ && author_state_->frozen != nullptr &&
           !detail::freeze_ahead::is_ahead(author_state_.get());
}

void Composer::ensure_authorable() const {
    detail::auto_pose_changed();
    // a freeze a step ahead of a pick made is undone: robot code never asked for it.
    if (author_state_ && author_state_->frozen &&
        !detail::freeze_ahead::undo(author_state_.get())) {
        throw std::logic_error("Composer definition is frozen and cannot be modified");
    }
}

namespace {
// one console line, the first time this route freezes, when a leg asks for more than
// the drivetrain's Speed::Full (internal/LimitsCheck.h). Each leg is compared at its
// speed level resolved against the active config, as a runtime built now drives it.
void warn_limits_above_full(bool& checked, const std::string& route_name,
                            const std::vector<std::optional<Speed>>& levels,
                            const std::vector<detail::SegmentSpec>& legs) {
    if (checked) return;
    checked = true;
    const detail::RobotConfig& config = Tempo::config();
    const TrajectoryConstraints full = speed_of(Speed::Full, config);
    std::vector<detail::limits_check::Limits> limits;
    for (std::size_t i = 0; i < legs.size(); ++i) {
        const TrajectoryConstraints c = i < levels.size() && levels[i]
            ? speed_of(*levels[i], config) : legs[i].constraints;
        limits.push_back({c.max_velocity_mps, c.max_acceleration_mps2, c.max_centripetal_mps2});
    }
    const std::optional<std::string> name = route_name.empty()
        ? std::nullopt : std::optional<std::string>(route_name);
    if (auto line = detail::limits_check::line(
            name, {full.max_velocity_mps, full.max_acceleration_mps2, full.max_centripetal_mps2},
            limits)) {
        // a step ahead of a pick holds it for robot code's first use.
        if (detail::freeze_ahead::hold(*line)) return;
        ::tempo::detail::console_err(*line);
    }
}
}  // namespace

std::shared_ptr<const Composer::Definition> Composer::prepare_definition(
        const std::shared_ptr<AuthorState>& state) {
    // a leg left open by to(...) is committed here rather than refused: it is the
    // resting state of a target-first chain, and freezing happens off the shared
    // AuthorState, so a Setlist can capture a Composer and have more legs added to
    // it before the list is frozen. An outstanding segment draft is still an error.
    if (open_draft_is_a_leg(*state)) {
        commit_segment_on(*state, *state->open_leg_token);
        state->open_leg_token.reset();
    }
    if (state->active_draft_open) {
        if (!state->active_draft_lifetime.expired()) {
            throw std::logic_error("cannot freeze while a Composer segment is open");
        }
        state->active_draft_open = false;
        state->active_draft_lifetime.reset();
    }
    auto legs = authoring_legs(state->segments);
    for (std::size_t i = 0; i < state->rotation_calls.size(); ++i) {
        legs[i]["rotationRequested"] = state->rotation_calls[i].first;
        legs[i]["aimRequested"] = state->rotation_calls[i].second;
    }
    nlohmann::json request = {{"op", "route"}, {"legs", legs},
        {"liveStart", state->starts_at_live_pose}, {"reset", state->reset_odometry},
        {"trackM", Tempo::is_ready() ? Tempo::config().track_width_m : 0.0},
        {"radius", Tempo::is_ready() ? resolved_circumradius_m(Tempo::config()) : 0.0}};
    if (state->start_pose) request["start"] = {detail::authoring_number(state->start_pose->x_m),
        detail::authoring_number(state->start_pose->y_m)};
    if (state->start_bias) {
        request["startBias"] = {detail::authoring_number(state->start_bias->dx_m()),
            detail::authoring_number(state->start_bias->dy_m())};
    }
    detail::authoring_query(request, Tempo::is_ready() ? Tempo::pack().handle() : nullptr);
    uint64_t avoid_mask = Tempo::pack().default_avoid_mask();
    for (const auto& op : state->avoid_mask_ops) {
        avoid_mask = op(avoid_mask);
    }
    // a leg's ReplanningConfigs reads its suppliers here, on the robot loop, and
    // the route keeps those values; legs of one `replanning` call read them once
    // and hold one value. What a leg does not state comes from the robot's
    // config, here and again each time the route is serialized.
    std::vector<std::shared_ptr<const ReplanningConfigs>> leg_replanning(state->segments.size());
    std::map<const ReplanningConfigs*, std::shared_ptr<const ReplanningConfigs>> read_once;
    for (std::size_t i = 0; i < state->segments.size(); ++i) {
        detail::SegmentSpec& spec = state->segments[i];
        if (!spec.replan_config) continue;
        std::shared_ptr<const ReplanningConfigs>& read = read_once[spec.replan_config.get()];
        if (!read) {
            read = std::make_shared<const ReplanningConfigs>(
                spec.replan_config->with_suppliers_read());
        }
        spec.replan_settings = Tempo::is_ready()
            ? read->resolve_against(Tempo::config().replan)
            : read->unread_settings();
        leg_replanning[i] = read;
    }
    auto layout = std::make_shared<const detail::TreeSlotLayout>(state->segments);
    for (const auto& spec : state->segments) prepare_hooks(spec);
    auto definition = std::make_shared<Definition>();
    definition->tree_layout_ = std::move(layout);
    definition->start_pose_ = state->start_pose.value_or(detail::Pose2d{});
    definition->start_bias_ = state->start_bias;
    definition->starts_at_live_pose_ = state->starts_at_live_pose;
    definition->reads_targets_at_start_ = std::any_of(
        state->segments.begin(), state->segments.end(),
        [](const detail::SegmentSpec& spec) { return spec.target_supplier != nullptr; });
    definition->origin_alliance_ = state->origin_alliance;
    definition->runtime_alliance_supplier_ = state->runtime_alliance_supplier;
    definition->reset_odometry_ = state->reset_odometry;
    definition->finally_actions_ = state->finally_actions;
    definition->preplan_ahead_ = state->preplan_ahead
        ? *state->preplan_ahead : Tempo::config().preplan_ahead;
    definition->authored_segments_ = state->segments;
    definition->speed_levels_ = state->speed_levels;
    definition->segments_ = state->segments;
    // the frozen route keeps the numbers read above and none of the suppliers,
    // so a build on a helper thread cannot reach a team's callable
    for (auto* frozen : {&definition->authored_segments_, &definition->segments_}) {
        for (std::size_t i = 0; i < frozen->size(); ++i) {
            (*frozen)[i].replan_config = leg_replanning[i];
        }
    }
    infer_segment_extensions(definition->segments_, Tempo::commands());
    warn_limits_above_full(state->limits_checked, state->auto_name, state->speed_levels,
                           definition->segments_);
    definition->avoid_mask_ = avoid_mask;
    definition->custom_avoid_zones_ = state->custom_avoid_zones;
    definition->native_hooks_ = state->native_hooks;
    definition->exit_through_fraction_ =
        state->defaults.junction.kind == Junction::Kind::Smooth
            ? state->defaults.junction.velocity_fraction : 0.0;
    const detail::SegmentSpec& last = definition->segments_.back();
    definition->route_ = RouteSection{
        definition->start_pose_, last.target, static_exit_heading(definition->segments_),
        state->origin_alliance,
        state->flip_source_state, state.get()};
    return definition;
}

std::shared_ptr<const Composer::Definition> Composer::freeze() {
    if (author_state_->frozen) {
        const bool ahead = detail::freeze_ahead::is_ahead(author_state_.get());
        detail::freeze_ahead::reached(author_state_);
        // robot code's first freeze of it: compared and built as a freeze is.
        if (ahead && !detail::freeze_ahead::is_ahead(author_state_.get())) {
            detail::AutoRegistry::frozen(*this);
        }
        return author_state_->frozen;
    }
    // a step's freeze keeps the open leg it closes, to give it back.
    detail::freeze_ahead::preparing(author_state_);
    close_open_leg();
    detail::FreezeTransaction transaction;
    auto prepared = transaction.prepare_composer(author_state_);
    transaction.seal();
    transaction.commit();
    lifetime_.reset();
    lifetime_ = std::make_shared<LifetimeSentinel>();
    detail::AutoRegistry::frozen(*this);
    return prepared;
}

std::unique_ptr<TempoAuto> Composer::Definition::new_runtime(
        std::optional<bool> reset_override, std::optional<Alliance> fallback_alliance) const {
    const bool reset = reset_override.value_or(reset_odometry_);
    auto source = runtime_alliance_supplier_;
    if (source && fallback_alliance) {
        source = [live_source = source, fallback = *fallback_alliance] {
            const auto live = live_source();
            return live == Alliance::Neutral ? fallback : live;
        };
    }
    auto result = std::unique_ptr<TempoAuto>(new TempoAuto(
        start_pose_, origin_alliance_, std::move(source), reset, segments_,
        avoid_mask_, custom_avoid_zones_, tree_layout_));
    result->set_preplan_ahead(preplan_ahead_);
    result->speed_levels_ = speed_levels_;
    result->connector_route_ = connector_route_;
    result->connector_config_ = connector_config_;
    result->connector_planning_mode_ = connector_planning_mode_;
    result->route_slot_ = route_slot_.slot;
    result->route_slot_preplan_ = result->preplan_ahead();
    result->start_bias_ = start_bias_;
    result->starts_at_live_pose_ = starts_at_live_pose_;
    return result;
}

std::unique_ptr<TempoAuto> Composer::new_runtime(
        std::optional<bool> reset_override) {
    return freeze()->new_runtime(reset_override);
}

void Composer::schedule() {
    if (!detail::direct_scheduler_is_configured()) {
        throw std::logic_error(detail::kSetlistUnconfigured);
    }
    // the one-route auto's Setlist, which the adapter runs as the command
    // start() schedules on a robot whose starts schedule.
    std::shared_ptr<detail::DirectAuto> target = direct_auto();
    detail::schedule_direct(detail::auto_definition(*target), detail::RunnableKind::Setlist,
                            detail::OccurrenceResetPolicy::Authored);
    detail::note_scheduled_auto(*target);
}

void Composer::prepare_hooks(const detail::SegmentSpec& spec) {
    // a Setlist hook freezes its Setlist and reads what it requires here, before
    // anything reads the hook's requirements, and refuses a Setlist that drives.
    for (CommandHandle hook : spec.run_before) detail::prepare_native_hook(hook);
    for (CommandHandle hook : spec.run_during) detail::prepare_native_hook(hook);
    for (const TimedTrigger& trigger : spec.timed_triggers) {
        detail::prepare_native_hook(trigger.command);
    }
    for (CommandHandle hook : spec.run_after) detail::prepare_native_hook(hook);
}

CommandHandle Composer::adopt_hook(detail::OwnedHook hook) {
    // undone first, so giving the route back its authoring keeps this hook.
    detail::freeze_ahead::undo(author_state_.get());
    author_state_->native_hooks.push_back(std::move(hook.owner));
    return hook.handle;
}

std::shared_ptr<detail::DirectAuto> Composer::direct_auto() {
    // the one-route auto of a freeze since undone runs that freeze's route.
    if (direct_auto_ && (!author_state_->frozen ||
                         author_state_->one_route_of.lock() != author_state_->frozen)) {
        direct_auto_.reset();
    }
    // one made already is used as it stands; a new one's freeze uses the route
    // as it publishes.
    if (direct_auto_) detail::freeze_ahead::used(author_state_.get());
    if (!direct_auto_) {
        // a route on its own runs as a one-route auto, as a Setlist with this
        // route alone would, under the name it was given. It never registers.
        const std::string& name = author_state_->auto_name;
        Setlist auto_of_one = detail::SetlistAccess::unregistered(name.empty() ? "Route" : name);
        auto_of_one.drive(*this);
        direct_auto_ = detail::make_direct_auto(detail::SetlistAccess::freeze(auto_of_one));
        author_state_->one_route_of = author_state_->frozen;
        detail::freeze_ahead::keeps_root(author_state_.get(),
                                         detail::auto_definition(*direct_auto_));
    }
    return direct_auto_;
}

void Composer::start() { detail::start_auto(direct_auto()); }

bool Composer::is_finished() const {
    return direct_auto_ && detail::auto_finished(*direct_auto_);
}

std::optional<detail::Pose2d> Composer::start_pose_value() const {
    return detail::ComposerAccess::poses(*author_state_).start;
}

std::optional<detail::Pose2d> Composer::end_pose_value() const {
    return detail::ComposerAccess::poses(*author_state_).end;
}

const detail::AutoPoseCache& detail::ComposerAccess::poses(const AuthorState& state) {
    const auto* config = &Tempo::config();
    const auto* pack = &Tempo::pack();
    const auto generation = detail::config_generation();
    const auto revision = auto_pose_revision.load(std::memory_order_relaxed);
    const Alliance alliance = detail::live_alliance();
    auto& cached = state.cached_poses;
    if (!cached.matches(config, pack, generation, revision, alliance)) {
        cached = {config, pack, generation, revision, alliance,
                  start_pose(state, alliance), end_pose(state, alliance)};
    }
    return cached;
}

std::optional<detail::Pose2d> detail::ComposerAccess::end_pose(
        const AuthorState& state, Alliance current, bool first_route) {
    auto authored = state.segments;
    if (state.active_draft) authored.push_back(Composer::snapshot(state, *state.active_draft));
    if (authored.empty()) return std::nullopt;
    const auto& last = authored.back();
    if (last.target_supplier || last.arrive_with || !last.until.empty() || !last.aims.empty()
        || (last.rotation.keyframes.empty() && last.follow_mode.is_heading_coupled())) return std::nullopt;
    auto headings = authoring_legs(authored);
    for (std::size_t i = 0; i < authored.size(); ++i) {
        const auto& spec = authored[i];
        const auto& rotation = spec.rotation;
        const bool free = rotation.free_heading && (Tempo::config().mecanum
            || (i == 0 && !(first_route && state.reset_odometry)));
        const bool travel = rotation.keyframes.empty() && (rotation.face_travel
            || spec.follow_mode.is_heading_coupled() || !spec.crossings.empty());
        if (free || travel || spec.target_supplier || !spec.aims.empty()
            || spec.arrive_with || !spec.until.empty()) {
            // an unknown exit carries through holds until a fixed rotation target
            auto& leg = headings[i];
            leg["hasAim"] = true;
            leg["differential"] = false;
            leg["rotation"]["faceTravel"] = false;
            leg["rotation"]["keyframes"] = nlohmann::json::array();
        }
    }
    const auto answer = authoring_query({{"op", "headings"}, {"legs", std::move(headings)}});
    if (answer["exitHeading"].is_null()) return std::nullopt;
    const Pose2d pose{last.target.x_m, last.target.y_m,
                      mirror_wrap_pi(answer["exitHeading"].get<double>())};
    return resolve_alliance_frame(state.origin_alliance,
        state.runtime_alliance_supplier ? current : state.origin_alliance).pose(pose);
}

void Composer::warmup() { detail::warmup_auto(direct_auto()); }

void Composer::cancel() {
    if (!direct_auto_) return;
    detail::cancel_auto(direct_auto_);
    if (detail::direct_scheduler_is_configured()) {
        detail::cancel_direct(detail::auto_definition(*direct_auto_).get());
    }
}

bool Composer::is_scheduled() const {
    if (!direct_auto_) return false;
    return detail::is_scheduled_direct(detail::auto_definition(*direct_auto_).get());
}

void Composer::validate_draft(uint64_t token) const {
    ensure_authorable();
    if (!author_state_->active_draft_token || !author_state_->active_draft || *author_state_->active_draft_token != token) {
        throw std::logic_error("Composer builder refers to a stale or committed segment");
    }
}

Composer::SegmentDraft& Composer::draft(uint64_t token) {
    validate_draft(token);
    return *author_state_->active_draft;
}

/// the waypoint heading: a keyframe at the end of the leg, which replaces a
/// whole-leg aim.
void Composer::set_end_heading(uint64_t token, double heading_rad) {
    SegmentDraft& value = draft(token);
    clear_reactive_end(value);
    value.end_angle_rad = heading_rad;
    value.end_turn_rate_rad_s.reset();
}

/// add a reactive aim to the open leg, evaluated per tick. A whole-leg aim
/// replaces the previous one and the waypoint heading rather than stacking,
/// so `.aim_target(a).aim_target(b)` means b.
void Composer::add_aim(detail::Aim aim, bool whole_leg) {
    SegmentDraft& value = leg_draft();
    if (whole_leg) {
        clear_reactive_end(value);
        value.end_angle_rad.reset();
        value.end_turn_rate_rad_s.reset();
        value.reactive_end = value.aims.size();
    }
    value.aims.push_back(std::move(aim));
    value.has_aim_target = true;
}

void Composer::clear_reactive_end(SegmentDraft& value) {
    if (!value.reactive_end) {
        return;
    }
    value.aims.erase(
        value.aims.begin() + static_cast<std::ptrdiff_t>(*value.reactive_end));
    value.reactive_end.reset();
}

void Composer::commit_segment(uint64_t token) {
    validate_draft(token);
    commit_segment_on(*author_state_, token);
}

detail::HeadingSpec Composer::draft_rotation(const SegmentDraft& value, double start_heading) {
    std::vector<detail::HeadingSpec::Keyframe> keyframes = value.keyframes;
    if (value.end_angle_rad) {
        keyframes.push_back({1.0, *value.end_angle_rad, value.end_turn_rate_rad_s});
    }
    std::stable_sort(keyframes.begin(), keyframes.end(),
        [](const detail::HeadingSpec::Keyframe& a, const detail::HeadingSpec::Keyframe& b) {
            return a.at_fraction < b.at_fraction;
        });
    detail::HeadingSpec rotation(start_heading, value.face_travel, keyframes);
    rotation.rotation_locks = value.rotation_locks;
    // a waypoint that names no heading leaves the leg's heading to the core
    rotation.free_heading = keyframes.empty() && !value.reactive_end && !value.face_travel;
    return rotation;
}

detail::SegmentSpec Composer::snapshot(const AuthorState& state, const SegmentDraft& value) {
    const auto rotation = draft_rotation(value, state.rotation_chain_heading_rad);

    detail::SegmentSpec spec;
    spec.target = value.target;
    // an unstated leg speed is Speed::Full, a fraction of the robot's
    // configured limits, resolved here rather than at Composer construction.
    spec.constraints = value.values.constraints
        ? *value.values.constraints
        : speed_of(Speed::Full, Tempo::config());
    spec.rotation = rotation;
    spec.aims = value.aims;
    spec.timeout_s = value.timeout_s;
    spec.run_before = value.run_before;
    spec.run_during = value.run_during;
    spec.run_after = value.run_after;
    spec.timed_triggers = value.timed_triggers;
    spec.fail_case_timeout_s = value.fail_case_timeout_s;
    spec.fail_case_fallback = value.fail_case_fallback;
    spec.translation_tolerance_m = value.translation_tolerance_m;
    spec.rotation_tolerance_rad = value.rotation_tolerance_rad;
    spec.junction_from_previous = state.segments.empty()
        ? std::nullopt
        : std::optional<Junction>(value.values.junction);
    spec.keep_in = value.keep_in;
    spec.follow_mode = value.values.follow;
    spec.follower_gains = value.values.gains;
    spec.until = value.until;
    spec.curve_style = value.values.curve;
    spec.extension = value.values.extension;
    spec.replan_settings = value.values.replan;
    spec.replan_config = value.values.replan_config;
    spec.crossings = value.crossings;
    spec.arrive_with = value.arrive_with;
    spec.arrive_with_fraction = value.arrive_with_fraction;
    spec.bias = value.bias;
    spec.target_supplier = value.target_supplier;
    return spec;
}

void Composer::commit_segment_on(AuthorState& state, uint64_t token) {
    (void) token;
    SegmentDraft& value = *state.active_draft;
    auto spec = snapshot(state, value);
    state.segments.push_back(std::move(spec));
    const auto& keyframes = state.segments.back().rotation.keyframes;
    state.speed_levels.push_back(
        value.values.constraints ? value.values.speed_level : std::optional<Speed>(Speed::Full));
    state.rotation_calls.push_back({value.has_rotation_target, value.has_aim_target});

    if (!keyframes.empty()) {
        state.rotation_chain_heading_rad = keyframes.back().angle_rad;
    }
    state.active_draft.reset();
    state.active_draft_token.reset();
    state.active_draft_open = false;
    state.active_draft_lifetime.reset();
}

KeepIn Composer::element_region(const std::string& id, double margin) {
    auto bounds = Tempo::pack().element_bounds(id);
    if (!bounds) {
        throw std::runtime_error("tempo: no field element named '" + id + "' in the game pack");
    }
    const auto& b = *bounds;
    return KeepIn::rectangle(
        b[0] - margin, b[1] - margin, b[2] + margin, b[3] + margin);
}

/// resolve a trigger's pack id at authoring time.
///
/// the runtime's lookup reports "not there yet" and "no such element" as the
/// same false, forever, so an unresolvable id in
/// run(Condition::passed("centerLine"), shoot) is a silently dead trigger
/// with nothing in the log to explain it. Resolved here rather than at build()
/// for the same reason cross() is: the throw names the line that made the typo.
///
/// the wrong-bucket half follows cross()'s policy: entered/exited/inside
/// resolve against [[regions]] and nothing else, so entered("hub") on a pack
/// whose hub is an [[obstacles]] entry is rejected with the bucket it was
/// found in. passed takes any of the four, because it projects a bounding box
/// and every bucket has one.
void Composer::require_known_trigger_element(const Condition& condition) {
    if (!Tempo::is_ready()) {
        // no pack to resolve against (the testing seam); the runtime still
        // treats an unknown id as "never fires" downstream.
        return;
    }
    for (const Condition& when : condition.leaves()) require_known_leaf_element(when);
}

void Composer::require_known_leaf_element(const Condition& when) {
    const char* leaf = nullptr;
    switch (when.kind()) {
        case Condition::Kind::Passed: leaf = "passed"; break;
        case Condition::Kind::Entered: leaf = "entered"; break;
        case Condition::Kind::Exited: leaf = "exited"; break;
        case Condition::Kind::Inside: leaf = "inside"; break;
        default: return;
    }
    const std::string& id = when.event_name();
    auto found = Tempo::pack().element_kind(id);
    if (!found) {
        throw std::invalid_argument(
            std::string("Condition::") + leaf + "(\"" + id + "\") can never fire; no"
            " element in the loaded game pack has that id. A trigger id must name an"
            " [[obstacles]], [[terrain]] or [[regions]] entry"
            " (entered/exited/inside resolve against [[regions]] entries with no effect"
            " only). Check it against the pack you load in Tempo::configure(...)");
    }
    if (when.kind() == Condition::Kind::Passed || *found == GamePack::ElementKind::Region) {
        return;
    }
    const char* table = "an [[obstacles]] entry";
    switch (*found) {
        case GamePack::ElementKind::Obstacle: table = "an [[obstacles]] entry"; break;
        case GamePack::ElementKind::Terrain: table = "a [[terrain]] entry"; break;
        case GamePack::ElementKind::Region: table = "a [[regions]] entry"; break;
        case GamePack::ElementKind::AvoidZone:
            table = "a [[regions]] entry with effect = \"avoid\"";
            break;
    }
    throw std::invalid_argument(
        std::string("Condition::") + leaf + "(\"" + id + "\") can never fire; the pack"
        " declares " + id + " as " + table + ", and entered/exited/inside only ever"
        " see [[regions]] entries with no effect. Declare a region with that shape, or use"
        " Condition::passed(\"" + id + "\"), which takes any pack element");
}

} // namespace tempo
