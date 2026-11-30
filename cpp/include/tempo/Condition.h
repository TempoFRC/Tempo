#pragma once

// Condition: the moment a route leg fires a command (`Composer::run`), the
// state a `Composer::run_while` command runs in, or what arms an aim
// (`Composer::aim_target(condition, ...)`). progress, remaining and match_time
// time a command; passed, entered, exited and inside read named pack elements;
// near(...) reads the robot's distance to a point; when(...) polls a host
// predicate; always() arms an aim at once. and_, or_ and not_ combine states:
// inside, near, match_time, when and their combinations. Each consumer rejects
// the leaves it cannot evaluate at authoring time.
//
// immutable value type; copy is cheap (a shared_ptr to an internal node).

#include <cmath>
#include <concepts>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "tempo/Bias.h"
#include "tempo/detail/Geometry.h"

// windows.h defines `near` as an empty macro, which turns Condition::near into
// a static constructor and fails to compile. Code that includes windows.h
// before this header gets `near` back as an identifier; the macro has had no
// effect since 16-bit Windows.
#ifdef near
#  undef near
#endif

namespace tempo {

/// one moment along a route, or a state the robot is in, shared by the places a
/// route waits on something: firing a command mid-leg with `Composer::run`,
/// running one while a state holds with `Composer::run_while`, and starting an
/// aim inside a segment (`.aim_target(Condition::entered("shootingZone"), kHub)`).
///
/// `run` takes `progress`, `remaining`, `match_time`, `passed`, `entered`,
/// `exited`, `inside`, `near`, `when` and their combinations. `run_while` takes
/// the states: `inside`, `near`, `match_time`, `when` and their combinations.
/// `aim_target(condition, ...)` takes `passed`, `entered`, `exited`, `inside`,
/// `near`, `when`, `always` and the combinations. `and_`, `or_` and `not_` (or
/// `&&`, `||` and `!`) combine states; a moment on one leg in a combination
/// throws `std::invalid_argument`. Mirrors Java `com.tempo.Condition`.
class Condition {
public:
    /// which factory made a condition.
    enum class Kind {
        /// `always()`.
        Always,
        /// `passed(marker_name)`.
        Passed,
        /// `entered(zone_name)`.
        Entered,
        /// `exited(zone_name)`.
        Exited,
        /// `inside(zone_name)`.
        Inside,
        /// `when(predicate)`.
        Predicate,
        /// `progress(fraction)`.
        Progress,
        /// `match_time(seconds)`.
        MatchTime,
        /// `remaining(meters)`.
        Remaining,
        /// `near(point, meters)`.
        Near,
        /// `and_`, or `&&`.
        And,
        /// `or_`, or `||`.
        Or,
        /// `not_`, or `!`.
        Not,
        /// a run_while's state as its leg carries it: the core starts the
        /// command each time the state comes to hold and ends it each time it
        /// stops, until the route ends.
        While,
        /// a Setlist run's own state trigger as its first leg carries it: the
        /// core fires it once, the first time the state holds while the route
        /// drives.
        Route,
    };

    // tests/fixtures/api/commandWorkflow.json, messages.notAState
    /// the message refusing a condition that is not a state in `and_`, `or_` or `not_`.
    static constexpr const char* kNotAState =
        "[Tempo] and, or and not combine conditions that hold or not at any moment: near,"
        " inside, matchTime, when and their combinations; got {kind} condition";
    // tests/fixtures/api/commandWorkflow.json, messages.runWhileState
    /// the message refusing a condition that is not a state in `run_while`.
    static constexpr const char* kRunWhileState =
        "[Tempo] runWhile needs a condition that holds or not at any moment: near, inside,"
        " matchTime, when or a combination of them; got {kind} condition";
    // tests/fixtures/api/commandWorkflow.json, messages.nearDistance
    /// the message refusing a `near` distance that is not finite and positive.
    static constexpr const char* kNearDistance =
        "[Tempo] a near distance must be finite and positive; got {value}";

    // leaf factories

    /// True once the robot has covered `fraction` of the distance along the current leg's planned
    /// path: 0 leaving the previous waypoint, 1 arriving.
    ///
    /// The robot's place is its foot point on the active plan. A replan back onto the planned path
    /// keeps reading along that path, the stretch its connector skips read while the robot drives
    /// the connector; a replan to a new path reads against the new plan, keeping the distance
    /// already covered. A command it fired is not fired again. Rotation targets, aims and the
    /// editor's markers place fractions the same way.
    ///
    /// @param fraction fraction of distance along the leg's planned path, 0 to 1; outside that
    ///     throws `std::invalid_argument`
    /// @return a progress condition
    static Condition progress(double fraction);
    /// True once `seconds` have passed on the auto's clock. A Setlist's clock starts on the auto's
    /// first loop and every route in it, nested Setlists included, counts from that moment; a route
    /// run on its own counts from its own first loop. Whole-auto, not per-leg. A moment that passed
    /// before its route started fires on that route's first tick.
    ///
    /// @param seconds time on the auto's clock, in seconds; negative or not finite throws
    ///     `std::invalid_argument`
    /// @return a match-time condition
    static Condition match_time(double seconds);
    /// True once the robot is within `meters` of the current leg's target. Distance is the travel
    /// left along the planned path, never less than the straight line, so a route that detours
    /// around an obstacle does not fire while the target is close across it but far to drive. The
    /// plan is re-read every tick, so a replan moves the moment with the path. A leg that starts
    /// within the distance fires on its first tick.
    ///
    /// @param meters travel left along the planned path to the leg's target, in meters; not finite
    ///     and positive throws `std::invalid_argument`
    /// @return a remaining condition
    static Condition remaining(double meters);

    /// unconditionally true: an aim gated on it arms at the start of its leg.
    ///
    /// @return an always condition
    static Condition always();
    /// True once the robot passes a named pack element: an obstacle, terrain, region or avoid zone.
    /// The element's bounding-box center is projected onto the leg's straight line, from where the
    /// leg started to its target, and the condition holds once the robot's own projection reaches
    /// it or the leg arrives, whichever comes first. An element that projects behind the leg's
    /// start holds on the leg's first tick; one at or past the leg's end holds only from the
    /// arrival.
    ///
    /// A robot that arrives within tolerance stops short of its target, so the arrival is what
    /// reaches an element in the last stretch of the leg or past its end. A `Composer::run` trigger
    /// fires once, in declaration order with the triggers that fire with it, and before the leg's
    /// `run_after` commands. Building the route's runtime prints a `[Tempo]` line for each trigger
    /// the arrival may fire. An aim target armed by a condition on an element arms when a trigger
    /// on the same element fires, so it steers while another required trigger holds the leg past
    /// its arrival.
    ///
    /// A standalone `Replanner` sees no arrival. There an aim on an element at or past the end, or
    /// closer to it than the config's default translation tolerance, arms once the robot's
    /// projection comes within that tolerance of the end.
    ///
    /// @param marker_name id of an obstacle, terrain, region or avoid zone in the loaded pack
    /// @return a passed condition
    static Condition passed(const std::string& marker_name);
    /// fires when the robot crosses into a named zone. A leg starting inside the zone does not fire
    /// it; `inside()` tests containment from tick zero.
    ///
    /// @param zone_name id of a `[[regions]]` entry in the loaded pack
    /// @return an entered condition
    static Condition entered(const std::string& zone_name);
    /// fires on the tick the robot LEAVES a named zone. The mirror of `entered()`: a leg that
    /// begins outside the zone and never enters it never fires this.
    ///
    /// @param zone_name id of a `[[regions]]` entry in the loaded pack
    /// @return an exited condition
    static Condition exited(const std::string& zone_name);
    /// True on every tick the robot is INSIDE a named zone, including the very first one: the state
    /// test next to `entered()`'s crossing test.
    ///
    /// @param zone_name id of a `[[regions]]` entry in the loaded pack
    /// @return an inside condition
    static Condition inside(const std::string& zone_name);
    /// True while an arbitrary robot-side predicate is true, polled on the robot every control
    /// tick.
    ///
    /// @param predicate robot-code check read every control tick; an empty one throws
    ///     `std::invalid_argument`
    /// @return a when condition
    static Condition when(std::function<bool()> predicate);

    /// True while the robot's center is within `meters` of the point (`x_m`, `y_m`), a straight
    /// line on the field. The point is written as the route is authored and mirrors with the route
    /// when it runs for the other alliance, as waypoints do.
    ///
    /// Once held, it stops holding beyond the distance plus 5 cm or 5 percent of the distance,
    /// whichever is more.
    ///
    /// @param x_m x of the point, in meters, in the route's authored frame
    /// @param y_m y of the point, in meters, in the route's authored frame
    /// @param meters straight-line radius around the point, in meters; a point that is not finite
    ///     or a distance that is not finite and positive throws `std::invalid_argument`
    /// @return a near condition
    static Condition near(double x_m, double y_m, double meters);
    /// `near` at a WPILib translation, `meters` away.
    ///
    /// @param point field position (`Translation2d`), in the route's authored frame
    /// @param meters straight-line radius around `point`, in meters; a point that is not finite or
    ///     a distance that is not finite and positive throws `std::invalid_argument`
    /// @return a near condition
    template <detail::TranslationLike T>
    static Condition near(const T& point, double meters) {
        const auto at = detail::point_of(point);
        return near(at.x_m, at.y_m, meters);
    }
    /// `near` at a WPILib pose's position, `meters` away.
    ///
    /// @param point field pose (`Pose2d`) whose translation is the center; its rotation is ignored
    /// @param meters straight-line radius around the pose's position, in meters; a point that is
    ///     not finite or a distance that is not finite and positive throws `std::invalid_argument`
    /// @return a near condition
    template <detail::PoseLike P>
    static Condition near(const P& point, double meters) {
        const auto at = detail::pose_of(point);
        return near(at.x_m, at.y_m, meters);
    }
#if TEMPO_BIAS_UNITS_SEASON > 0
    /// `near` at a WPILib translation, any length unit away (`2_m`).
    ///
    /// @param point field position (`Translation2d`), in the route's authored frame
    /// @param distance straight-line radius around `point`, any length unit; a point that is not
    ///     finite or a distance that is not finite and positive throws `std::invalid_argument`
    /// @return a near condition
    template <detail::TranslationLike T>
    static Condition near(const T& point, Bias::meter_t distance) {
        return near(point, static_cast<double>(distance.value()));
    }
    /// `near` at a WPILib pose's position, any length unit away.
    ///
    /// @param point field pose (`Pose2d`) whose translation is the center; its rotation is ignored
    /// @param distance straight-line radius around the pose's position, any length unit; a point
    ///     that is not finite or a distance that is not finite and positive throws
    ///     `std::invalid_argument`
    /// @return a near condition
    template <detail::PoseLike P>
    static Condition near(const P& point, Bias::meter_t distance) {
        return near(point, static_cast<double>(distance.value()));
    }
#endif

    /// True while this condition and `other` both hold. Both must be states: inside, near,
    /// match_time, when or a combination; another condition throws `std::invalid_argument`.
    ///
    /// @param other a state: near, inside, match_time, when or a combination of them; another
    ///     condition throws `std::invalid_argument`
    /// @return a new combined condition
    Condition and_(const Condition& other) const;
    /// True while this condition holds and `check` returns true.
    ///
    /// @param check robot-code check read every control tick, as `when`; an empty one throws
    ///     `std::invalid_argument`
    /// @return a new combined condition
    Condition and_(std::function<bool()> check) const { return and_(when(std::move(check))); }
    /// True while this condition or `other` holds. Both must be states.
    ///
    /// @param other a state: near, inside, match_time, when or a combination of them; another
    ///     condition throws `std::invalid_argument`
    /// @return a new combined condition
    Condition or_(const Condition& other) const;
    /// True while this condition holds or `check` returns true.
    ///
    /// @param check robot-code check read every control tick, as `when`; an empty one throws
    ///     `std::invalid_argument`
    /// @return a new combined condition
    Condition or_(std::function<bool()> check) const { return or_(when(std::move(check))); }
    /// True while this condition does not hold. This condition must be a state; another throws
    /// `std::invalid_argument`.
    ///
    /// @return a new negated condition
    Condition not_() const;
    /// `and_(other)`: true while both hold.
    ///
    /// @param other a state: near, inside, match_time, when or a combination of them; another
    ///     condition throws `std::invalid_argument`
    /// @return a new combined condition
    Condition operator&&(const Condition& other) const { return and_(other); }
    /// `or_(other)`: true while either holds.
    ///
    /// @param other a state: near, inside, match_time, when or a combination of them; another
    ///     condition throws `std::invalid_argument`
    /// @return a new combined condition
    Condition operator||(const Condition& other) const { return or_(other); }
    /// `not_()`: true while this condition does not hold.
    ///
    /// @return a new negated condition
    Condition operator!() const { return not_(); }

    /// `state` as a run_while's leg carries it; refuses a condition that is not a state with
    /// `std::invalid_argument`.
    ///
    /// @param state the state the run_while watches
    /// @return a while condition wrapping `state`
    static Condition while_holds(const Condition& state);

    /// `state` as a Setlist run's own once-trigger, carried by its first leg.
    ///
    /// @param state the state the trigger waits for
    /// @return a route-wide condition wrapping `state`
    static Condition route_wide(const Condition& state);

    /// `state` as a Setlist run's run_while on its route's first leg, continuing the watch its
    /// connecting drive kept: the core's first test reports a state that does not hold, so a
    /// command the connecting drive left running ends. `held` answers whether the connecting
    /// drive's watch held as it handed over; the core starts the tree's near latches there.
    ///
    /// @param state the state the run_while watches; one that is not a state throws
    ///     `std::invalid_argument`
    /// @param held whether the connecting drive's watch held as it handed over
    /// @return a resumed while condition
    static Condition resumed_while(const Condition& state, std::function<bool()> held);
    /// whether this run_while continues the watch of its run's connecting drive.
    ///
    /// @return true for a condition made by `resumed_while`
    bool resumes() const;
    /// a resumed run_while's held check, as a `when` condition; nullptr for any other condition.
    ///
    /// @return the held check, owned by this condition, or nullptr
    const Condition* resume_check() const;

    /// whether this condition holds or not at any moment rather than marking one moment on a leg:
    /// inside, near, match_time, when and combinations.
    ///
    /// @return true for a state
    bool is_state() const;
    /// whether this condition reaches the core only as a tree: a near, which has no leaf kind of
    /// its own on the wire, and the and, or and not combinations.
    ///
    /// @return true for a near or a combination
    bool needs_tree() const;
    /// what tells this condition object apart: copies share it, so a `when` read in several trees
    /// of a route answers in one slot.
    ///
    /// @return the identity copies of this condition share
    const void* identity() const { return node_.get(); }
    /// whether the core tests this condition as a tree: near, a combination, a run_while's state or
    /// a Setlist run's own state trigger.
    ///
    /// @return true when tested as a tree
    bool is_tree() const;
    /// whether the core keeps this tree armed to the end of the route.
    ///
    /// @return true for a run_while's state or a Setlist run's own state trigger
    bool route_wide_tree() const;
    /// whether this is a run_while's condition.
    ///
    /// @return true for a `while_holds` condition
    bool is_while() const;
    /// the state a run_while or a route-wide trigger watches; this condition for any other.
    ///
    /// @return the watched state, or this condition
    Condition watched() const;
    /// this condition's leaves: itself, or the leaves of its parts.
    ///
    /// @return the leaves, in order
    std::vector<Condition> leaves() const;
    /// the kind a refusal names: the first near or inside of a combination, else this condition's
    /// own kind.
    ///
    /// @return the kind to name
    Kind refused_kind() const;
    /// the x of a near's point, in the route's authored frame.
    ///
    /// @return x in meters; 0 for any other condition
    double near_x_m() const;
    /// the y of a near's point, in the route's authored frame.
    ///
    /// @return y in meters; 0 for any other condition
    double near_y_m() const;
    /// the parts of a combination or a run_while condition.
    ///
    /// @return the parts; empty for a leaf
    const std::vector<Condition>& parts() const;

    // accessors

    /// which factory made this condition.
    ///
    /// @return this condition's kind
    Kind kind() const;
    /// marker or zone name; only meaningful for the field-event leaves.
    ///
    /// @return the name given to `passed`, `entered`, `exited` or `inside`; empty otherwise
    const std::string& event_name() const;
    /// the robot-side predicate, only meaningful when `kind()` is Predicate.
    ///
    /// @return the predicate; empty for any other kind
    const std::function<bool()>& predicate() const;
    /// True for the leaves AimEvaluator knows how to arm on. progress, remaining and match_time
    /// time a command on a leg and have no latching state inside a segment's rotation, so
    /// aim_target(...) rejects them at authoring time.
    ///
    /// @return true when an aim can be gated on this condition
    bool arms_rotation() const;
    /// the number a Progress, MatchTime, Remaining or Near condition carries.
    ///
    /// @return fraction of the leg's distance along the path for Progress, auto-clock seconds for
    ///     MatchTime, meters to the target for Remaining, the radius in meters for Near; 0 for any
    ///     other kind
    double trigger_value() const;

private:
    // defined below the class as Condition::Node.
    struct Node;

    explicit Condition(std::shared_ptr<const Node> node) : node_(std::move(node)) {}

    std::shared_ptr<const Node> node_;
};

// Every member after `kind` has a default, so a factory's brace initializer
// names only the leading members it sets.
struct Condition::Node {
    Kind kind;
    std::string name{};
    double value = 0.0;
    std::function<bool()> predicate{};
    // the point of a near, in the route's authored frame.
    double x_m = 0.0;
    double y_m = 0.0;
    // the parts of a combination or a run_while condition.
    std::vector<Condition> parts{};
    // a run_while that continues the watch of its run's connecting drive, and
    // its held check, one `when` condition.
    bool resume = false;
    std::vector<Condition> resume_check{};
};

namespace detail {
/// `value` as Java spells a double in a message: 2.0, -1.5, NaN.
inline std::string java_double(double value) {
    if (std::isnan(value)) return "NaN";
    if (std::isinf(value)) return value > 0 ? "Infinity" : "-Infinity";
    char text[32];
    for (int digits = 1; digits <= 17; ++digits) {
        std::snprintf(text, sizeof text, "%.*g", digits, value);
        if (std::strtod(text, nullptr) == value) break;
    }
    std::string spelled = text;
    if (spelled.find_first_of(".e") == std::string::npos) spelled += ".0";
    return spelled;
}

/// "a progress", "an entered": a condition kind as the combination messages name it.
inline std::string state_words(Condition::Kind kind) {
    const char* word = "when";
    switch (kind) {
        case Condition::Kind::Always: word = "always"; break;
        case Condition::Kind::Passed: word = "passed"; break;
        case Condition::Kind::Entered: word = "entered"; break;
        case Condition::Kind::Exited: word = "exited"; break;
        case Condition::Kind::Inside: word = "inside"; break;
        case Condition::Kind::Predicate: word = "when"; break;
        case Condition::Kind::Progress: word = "progress"; break;
        case Condition::Kind::MatchTime: word = "matchTime"; break;
        case Condition::Kind::Remaining: word = "remaining"; break;
        case Condition::Kind::Near: word = "near"; break;
        case Condition::Kind::And: word = "and"; break;
        case Condition::Kind::Or: word = "or"; break;
        case Condition::Kind::Not: word = "not"; break;
        case Condition::Kind::While: word = "while"; break;
        case Condition::Kind::Route: word = "while"; break;
    }
    const std::string text(word);
    return (text.find_first_of("aeiou") == 0 ? "an " : "a ") + text;
}

inline std::string fill_kind(const char* message, Condition::Kind kind) {
    std::string text(message);
    const auto at = text.find("{kind}");
    return text.replace(at, 6, state_words(kind));
}
}  // namespace detail

// leaf factories

inline Condition Condition::always() {
    return Condition(std::make_shared<const Node>(Node{Kind::Always, {}, 0.0, {}}));
}

inline Condition Condition::progress(double fraction) {
    if (!(fraction >= 0.0 && fraction <= 1.0)) {
        throw std::invalid_argument("progress must be a fraction in [0, 1]");
    }
    return Condition(std::make_shared<const Node>(Node{Kind::Progress, {}, fraction, {}}));
}

inline Condition Condition::match_time(double seconds) {
    if (!std::isfinite(seconds) || seconds < 0.0) {
        throw std::invalid_argument("match time must be finite and non-negative");
    }
    return Condition(std::make_shared<const Node>(Node{Kind::MatchTime, {}, seconds, {}}));
}

inline Condition Condition::remaining(double meters) {
    if (!std::isfinite(meters) || meters <= 0.0) {
        throw std::invalid_argument("remaining distance must be finite and positive");
    }
    return Condition(std::make_shared<const Node>(Node{Kind::Remaining, {}, meters, {}}));
}

inline Condition Condition::passed(const std::string& marker_name) {
    return Condition(std::make_shared<const Node>(Node{Kind::Passed, marker_name, 0.0, {}}));
}

inline Condition Condition::entered(const std::string& zone_name) {
    return Condition(std::make_shared<const Node>(Node{Kind::Entered, zone_name, 0.0, {}}));
}

inline Condition Condition::exited(const std::string& zone_name) {
    return Condition(std::make_shared<const Node>(Node{Kind::Exited, zone_name, 0.0, {}}));
}

inline Condition Condition::inside(const std::string& zone_name) {
    return Condition(std::make_shared<const Node>(Node{Kind::Inside, zone_name, 0.0, {}}));
}

inline Condition Condition::when(std::function<bool()> predicate) {
    if (!predicate) {
        throw std::invalid_argument("[Tempo] a when condition needs a predicate; got none");
    }
    return Condition(std::make_shared<const Node>(
        Node{Kind::Predicate, {}, 0.0, std::move(predicate)}));
}

inline Condition Condition::near(double x_m, double y_m, double meters) {
    if (!std::isfinite(x_m) || !std::isfinite(y_m)) {
        throw std::invalid_argument("[Tempo] a near point must be finite; got ("
            + detail::java_double(x_m) + ", " + detail::java_double(y_m) + ")");
    }
    if (!std::isfinite(meters) || meters <= 0.0) {
        std::string text(kNearDistance);
        text.replace(text.find("{value}"), 7, detail::java_double(meters));
        throw std::invalid_argument(text);
    }
    Node node{Kind::Near, {}, meters, {}};
    node.x_m = x_m;
    node.y_m = y_m;
    return Condition(std::make_shared<const Node>(std::move(node)));
}

inline bool Condition::is_while() const { return node_->kind == Kind::While; }
inline bool Condition::route_wide_tree() const {
    return node_->kind == Kind::While || node_->kind == Kind::Route;
}
inline bool Condition::is_tree() const { return needs_tree() || route_wide_tree(); }
inline Condition Condition::watched() const {
    return route_wide_tree() ? node_->parts.front() : *this;
}
inline double Condition::near_x_m() const { return node_->x_m; }
inline double Condition::near_y_m() const { return node_->y_m; }
inline const std::vector<Condition>& Condition::parts() const { return node_->parts; }

inline bool Condition::is_state() const {
    switch (node_->kind) {
        case Kind::Inside:
        case Kind::Predicate:
        case Kind::MatchTime:
        case Kind::Near:
        case Kind::And:
        case Kind::Or:
        case Kind::Not:
            return true;
        default:
            return false;
    }
}

inline bool Condition::needs_tree() const {
    switch (node_->kind) {
        case Kind::Near:
        case Kind::And:
        case Kind::Or:
        case Kind::Not:
            return true;
        default:
            return false;
    }
}

inline Condition Condition::and_(const Condition& other) const {
    for (const Condition* part : {this, &other}) {
        if (!part->is_state()) {
            throw std::invalid_argument(detail::fill_kind(kNotAState, part->kind()));
        }
    }
    Node node{Kind::And, {}, 0.0, {}};
    // a chain of one combination stays one node of many parts.
    for (const Condition* part : {this, &other}) {
        if (part->kind() == Kind::And) {
            node.parts.insert(node.parts.end(), part->parts().begin(), part->parts().end());
        } else {
            node.parts.push_back(*part);
        }
    }
    return Condition(std::make_shared<const Node>(std::move(node)));
}

inline Condition Condition::or_(const Condition& other) const {
    for (const Condition* part : {this, &other}) {
        if (!part->is_state()) {
            throw std::invalid_argument(detail::fill_kind(kNotAState, part->kind()));
        }
    }
    Node node{Kind::Or, {}, 0.0, {}};
    // a chain of one combination stays one node of many parts.
    for (const Condition* part : {this, &other}) {
        if (part->kind() == Kind::Or) {
            node.parts.insert(node.parts.end(), part->parts().begin(), part->parts().end());
        } else {
            node.parts.push_back(*part);
        }
    }
    return Condition(std::make_shared<const Node>(std::move(node)));
}

inline Condition Condition::not_() const {
    if (!is_state()) throw std::invalid_argument(detail::fill_kind(kNotAState, kind()));
    Node node{Kind::Not, {}, 0.0, {}};
    node.parts = {*this};
    return Condition(std::make_shared<const Node>(std::move(node)));
}

inline Condition Condition::while_holds(const Condition& state) {
    if (!state.is_state()) {
        throw std::invalid_argument(detail::fill_kind(kRunWhileState, state.kind()));
    }
    Node node{Kind::While, {}, 0.0, {}};
    node.parts = {state};
    return Condition(std::make_shared<const Node>(std::move(node)));
}

inline Condition Condition::resumed_while(const Condition& state, std::function<bool()> held) {
    Node node = *while_holds(state).node_;
    node.resume = true;
    node.resume_check = {Condition::when(std::move(held))};
    return Condition(std::make_shared<const Node>(std::move(node)));
}

inline bool Condition::resumes() const { return node_->resume; }

inline const Condition* Condition::resume_check() const {
    return node_->resume_check.empty() ? nullptr : &node_->resume_check.front();
}

inline Condition Condition::route_wide(const Condition& state) {
    Node node{Kind::Route, {}, 0.0, {}};
    node.parts = {state};
    return Condition(std::make_shared<const Node>(std::move(node)));
}

inline std::vector<Condition> Condition::leaves() const {
    if (node_->parts.empty()) return {*this};
    std::vector<Condition> all;
    for (const Condition& part : node_->parts) {
        for (Condition& leaf : part.leaves()) all.push_back(std::move(leaf));
    }
    return all;
}

inline Condition::Kind Condition::refused_kind() const {
    for (const Condition& leaf : leaves()) {
        if (leaf.kind() == Kind::Near || leaf.kind() == Kind::Inside) return leaf.kind();
    }
    return kind();
}

// accessors

inline Condition::Kind Condition::kind() const { return node_->kind; }

inline const std::string& Condition::event_name() const { return node_->name; }

inline const std::function<bool()>& Condition::predicate() const { return node_->predicate; }

inline double Condition::trigger_value() const { return node_->value; }

inline bool Condition::arms_rotation() const {
    switch (node_->kind) {
        case Kind::Always:
        case Kind::Predicate:
        case Kind::Passed:
        case Kind::Entered:
        case Kind::Exited:
        case Kind::Inside:
        case Kind::Near:
        case Kind::And:
        case Kind::Or:
        case Kind::Not:
            return true;
        default:
            return false;
    }
}

} // namespace tempo
