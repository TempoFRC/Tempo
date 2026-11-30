#include "AutoFingerprint.h"

#include <memory>
#include <sstream>
#include <string>
#include <utility>

#include "CommandOps.h"
#include "CalibrationAccess.h"
#include "ComposerAccess.h"
#include "NativeHooks.h"
#include "SetlistAccess.h"
#include "tempo/Composer.h"
#include "tempo/Setlist.h"
#include "tempo/TempoAuto.h"

namespace tempo::detail {
namespace {

using Access = SetlistAccess;
using NodeKind = Access::NodeKind;

std::string number(double value) {
    std::ostringstream out;
    out.precision(17);
    out << value;
    return out.str();
}

std::string address(const void* where) {
    std::ostringstream out;
    out << where;
    return out.str();
}

/// a hook or step command: a native hook of captureless lambdas by their
/// types, any other hook or command by its own handle, so two that may differ
/// never match.
std::string hook_key(CommandHandle command) {
    if (command == nullptr) return "none";
    std::string native = native_hook_key(command);
    if (!native.empty()) return native;
    return "command@" + address(command);
}

/// a check or end condition held as a std::function, by where it is held:
/// what it captured cannot be read, so two are never taken for the same.
template <typename Callable>
std::string callable_key(const Callable& callable) {
    return callable ? "fn@" + address(&callable) : std::string("none");
}

/// a condition, with its predicate by the node every copy of it shares.
std::string condition_key(const Condition& condition) {
    std::string out = std::to_string(static_cast<int>(condition.kind())) + "/" +
                      number(condition.trigger_value());
    if (condition.kind() == Condition::Kind::Predicate) {
        out += "/" + callable_key(condition.predicate());
    }
    return out;
}

/// a frozen route: what the core receives, then each hook.
std::optional<std::string> route_fingerprint(const std::shared_ptr<const void>& definition) {
    auto runtime = ComposerAccess::new_runtime(definition, OccurrenceResetPolicy::Authored);
    // a start or a target a run reads stands in as the origin; what reads it is keyed below
    ComposerAccess::stand_in_live_inputs(*runtime);
    std::optional<std::string> route = ComposerAccess::route_json(*runtime);
    if (!route) return std::nullopt;
    std::string out = "route{" + *route;
    out += ";reset=" + std::string(ComposerAccess::resets_odometry(definition) ? "1" : "0");
    for (const auto& action : ComposerAccess::finally_actions(definition)) {
        out += ";finally=" + callable_key(action);
    }
    const auto& legs = ComposerAccess::segments(definition);
    for (std::size_t leg = 0; leg < legs.size(); ++leg) {
        const detail::SegmentSpec& spec = legs[leg];
        for (const auto& check : spec.until) out += ";until@" + std::to_string(leg) + "=" + condition_key(check);
        if (spec.target_supplier) {
            out += ";to@" + std::to_string(leg) + "=" + address(spec.target_supplier.get());
        }
        for (const TimedTrigger& trigger : spec.timed_triggers) {
            if (trigger.condition) {
                out += ";when@" + std::to_string(leg) + "=" + condition_key(*trigger.condition);
            }
        }
    }
    for (const auto& hook : ComposerAccess::hooks(definition)) {
        out += ";" + std::string(hook.kind) + "@" + std::to_string(hook.leg) + "=" +
               hook_key(hook.command);
    }
    return out + "}";
}

void scope_fingerprint(const RunScope& scope, std::string& out) {
    for (CommandHandle command : scope.run_before) out += "before=" + hook_key(command) + ";";
    for (const RunTrigger& trigger : scope.triggers) {
        out += "at" + (trigger.end_fraction ? std::to_string(*trigger.end_fraction) : "") + "=" +
               condition_key(trigger.condition) + "/" + hook_key(trigger.command) + ";";
    }
    for (CommandHandle command : scope.run_after) out += "after=" + hook_key(command) + ";";
    if (scope.run_on_failure) out += "failure=" + hook_key(scope.run_on_failure) + ";";
    if (scope.end_when) out += "endWhen=" + condition_key(*scope.end_when) + ";";
    if (scope.give_up_after_s) out += "giveUp=" + number(*scope.give_up_after_s) + ";";
}

std::optional<std::string> node_fingerprint(const Access::Node& node) {
    std::string out;
    switch (Access::kind(node)) {
        case NodeKind::Composer: {
            auto route = route_fingerprint(Access::composer(node));
            if (!route) return std::nullopt;
            out = "drive{" + *route + "|whole:";
            const RunCommands& run = Access::run(node);
            scope_fingerprint(run.whole(), out);
            for (const auto& [leg, scope] : run.legs()) {
                out += "|leg" + std::to_string(leg) + ":";
                scope_fingerprint(scope, out);
            }
            return out + "}";
        }
        case NodeKind::Opaque:
            return "step{" + hook_key(const_cast<void*>(Access::opaque(node).identity)) + "}";
        case NodeKind::Wait: return "wait{" + number(Access::wait_seconds(node)) + "}";
        case NodeKind::When:
            out = Access::check_predicate(node)
                      ? "when{check=" + callable_key(Access::check_predicate(node))
                      : "when{matchTime=" + number(Access::check_match_time_s(node));
            break;
        case NodeKind::Nested: out = "nested{"; break;
        case NodeKind::Sequence: out = "sequence{"; break;
        case NodeKind::Parallel: out = "parallel{"; break;
        case NodeKind::Race: out = "race{"; break;
        case NodeKind::Deadline: out = "deadline{"; break;
    }
    for (const auto& child : Access::children(node)) {
        auto inner = node_fingerprint(*child);
        if (!inner) return std::nullopt;
        out += *inner + ",";
    }
    return out + "}";
}

}  // namespace

std::optional<std::string> auto_fingerprint(Auto& routine) {
    if (auto* setlist = dynamic_cast<Setlist*>(&routine)) {
        const auto definition = Access::freeze(*setlist);
        auto tree = node_fingerprint(*Access::root(*definition));
        if (!tree) return std::nullopt;
        return "setlist{" + *tree + "}";
    }
    if (auto* route = dynamic_cast<Composer*>(&routine)) {
        return route_fingerprint(ComposerAccess::freeze(*route));
    }
    if (auto* calibration = dynamic_cast<TempoCalibration::Routine*>(&routine)) {
        return CalibrationAccess::fingerprint(*calibration);
    }
    return std::nullopt;
}

bool auto_frozen(const Auto& routine) {
    if (const auto* setlist = dynamic_cast<const Setlist*>(&routine)) {
        return Access::frozen(*setlist);
    }
    if (const auto* route = dynamic_cast<const Composer*>(&routine)) {
        return ComposerAccess::frozen(*route);
    }
    return false;
}

}  // namespace tempo::detail
