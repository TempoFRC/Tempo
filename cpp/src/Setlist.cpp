#include "tempo/Setlist.h"
#include "internal/ConsoleLines.h"
#include "tempo/detail/Console.h"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cmath>
#include <limits>
#include <cstdio>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "internal/AutoRegistry.h"
#include "internal/AllianceSource.h"
#include "internal/CommandOps.h"
#include "internal/ComposerAccess.h"
#include "internal/BuildInputs.h"
#include "internal/DirectRuns.h"
#include "internal/DirectScheduler.h"
#include "internal/FreezeAhead.h"
#include "internal/FreezeTransaction.h"
#include "internal/NativeHooks.h"
#include "internal/RouteSteps.h"
#include "internal/SetlistAccess.h"
#include "internal/TreeAssembly.h"
#include "tempo/Facade.h"

namespace tempo {
namespace {

using Access = detail::SetlistAccess;
using Node = Access::Node;
using NodeKind = Access::NodeKind;
using Metadata = Access::Metadata;

/// a condition kind as the messages name it: "a progress", "an entered".
std::string condition_words(Condition::Kind kind) {
    const char* word = "when";
    switch (kind) {
        case Condition::Kind::Always: word = "always"; break;
        case Condition::Kind::Passed: word = "passed"; break;
        case Condition::Kind::Entered: word = "entered"; break;
        case Condition::Kind::Exited: word = "exited"; break;
        case Condition::Kind::Inside: word = "inside"; break;
        case Condition::Kind::Predicate: word = "when"; break;
        case Condition::Kind::Progress: word = "progress"; break;
        case Condition::Kind::MatchTime: word = "match time"; break;
        case Condition::Kind::Remaining: word = "remaining"; break;
        case Condition::Kind::Near: word = "near"; break;
        case Condition::Kind::And: word = "and"; break;
        case Condition::Kind::Or: word = "or"; break;
        case Condition::Kind::Not: word = "not"; break;
        case Condition::Kind::While: word = "while"; break;
        case Condition::Kind::Route: word = "while"; break;
    }
    const std::string text(word);
    const bool vowel = text.find_first_of("aeiou") == 0;
    return (vowel ? "an " : "a ") + text;
}

/// the conditions measured along one leg, which only a leg's commands can use.
bool leg_only(Condition::Kind kind) {
    switch (kind) {
        case Condition::Kind::Progress:
        case Condition::Kind::Remaining:
        case Condition::Kind::Passed:
        case Condition::Kind::Entered:
        case Condition::Kind::Exited:
            return true;
        case Condition::Kind::Always:
        case Condition::Kind::Predicate:
        case Condition::Kind::MatchTime:
        case Condition::Kind::Inside:
        case Condition::Kind::Near:
        case Condition::Kind::And:
        case Condition::Kind::Or:
        case Condition::Kind::Not:
        case Condition::Kind::While:
        case Condition::Kind::Route:
            return false;
    }
    return false;
}

/// a null command handle binds nothing, so a run's command needs a real one.
CommandHandle require_command(CommandHandle command) {
    if (command == nullptr) {
        throw std::invalid_argument("[Tempo] a run's command is required here; got none");
    }
    return command;
}

Metadata union_metadata(const std::vector<std::shared_ptr<const Node>>& children) {
    Metadata result = Access::make_metadata();
    Access::set_requirements(result, std::vector<const void*>{});
    for (const auto& child : children) {
        const Metadata& child_metadata = Access::metadata(*child);
        Access::set_route_bearing(
            result, Access::route_bearing(result) || Access::route_bearing(child_metadata));
        auto& identities = Access::mutable_identities(result);
        identities.insert(identities.end(), Access::identities(child_metadata).begin(),
                          Access::identities(child_metadata).end());
        for (const auto& [requirement, owner] : Access::owners(child_metadata)) {
            Access::add_owner(result, requirement, owner);
        }
        if (!Access::requirements(child_metadata)) {
            Access::set_requirements(result, std::nullopt);
        } else if (Access::requirements(result)) {
            auto requirements = *Access::requirements(result);
            requirements.insert(requirements.end(),
                Access::requirements(child_metadata)->begin(),
                Access::requirements(child_metadata)->end());
            Access::set_requirements(result, std::move(requirements));
        }
        Access::set_runs_when_disabled(
            result, Access::runs_when_disabled(result) &&
                        Access::runs_when_disabled(child_metadata));
        if (Access::interruption(child_metadata) ==
            detail::InterruptionBehavior::CancelIncoming) {
            Access::set_interruption(result, detail::InterruptionBehavior::CancelIncoming);
        }
    }
    return result;
}

/// the step or hook inside a subtree that holds `requirement`.
std::string owner_of(const Metadata& metadata, const void* requirement) {
    for (const auto& [held, owner] : Access::owners(metadata)) {
        if (held == requirement) return owner;
    }
    return "a step";
}

std::string requirement_name(const void* requirement) {
    const auto ops = detail::installed_command_ops();
    if (ops && ops->requirement_name) return ops->requirement_name(requirement);
    return requirement == Access::drive_requirement_token() ? "the drivetrain" : "a subsystem";
}

void validate_concurrent(const std::vector<std::shared_ptr<const Node>>& children) {
    for (std::size_t i = 0; i < children.size(); ++i) {
        const Metadata& left_metadata = Access::metadata(*children[i]);
        if (!Access::requirements(left_metadata)) {
            throw std::invalid_argument(
                "concurrent Setlist step is missing requirement metadata");
        }
        for (std::size_t j = i + 1; j < children.size(); ++j) {
            const Metadata& right_metadata = Access::metadata(*children[j]);
            if (!Access::requirements(right_metadata)) {
                throw std::invalid_argument(
                    "concurrent Setlist step is missing requirement metadata");
            }
            std::vector<std::pair<std::string, const void*>> shared;
            for (const void* left : *Access::requirements(left_metadata)) {
                if (std::find(Access::requirements(right_metadata)->begin(),
                              Access::requirements(right_metadata)->end(), left)
                    != Access::requirements(right_metadata)->end()) {
                    shared.emplace_back(requirement_name(left), left);
                }
            }
            if (!shared.empty()) {
                // named in one order in every binding, whatever order the
                // requirements were declared in, and each subsystem once even
                // where two share a name. The drivetrain's token stands beside
                // the drivetrain's subsystem and is not listed next to it.
                const void* drive = Access::drive_requirement_token();
                const auto token = std::find_if(shared.begin(), shared.end(),
                    [drive](const auto& entry) { return entry.second == drive; });
                if (token != shared.end() &&
                    std::any_of(shared.begin(), shared.end(), [&](const auto& entry) {
                        return entry.second != drive && entry.first == token->first;
                    })) {
                    shared.erase(token);
                }
                std::stable_sort(shared.begin(), shared.end(),
                                 [](const auto& a, const auto& b) { return a.first < b.first; });
                const void* first = shared.front().second;
                std::string names;
                for (const auto& entry : shared) {
                    if (!names.empty()) names += ", ";
                    names += entry.first;
                }
                throw std::invalid_argument(
                    "concurrent Setlist steps share a requirement: " +
                    owner_of(left_metadata, first) + " and " +
                    owner_of(right_metadata, first) + " both require " + names);
            }
            for (const void* left : Access::identities(left_metadata)) {
                if (std::find(Access::identities(right_metadata).begin(),
                              Access::identities(right_metadata).end(), left)
                    != Access::identities(right_metadata).end()) {
                    throw std::invalid_argument(
                        "concurrent Setlist steps share underlying identity");
                }
            }
        }
    }
}

/// a route's metadata: the drivetrain it drives plus every hook and
/// whole-run command's requirements, which run as part of it. Requirements
/// come from the command operations the WPILib adapter installs; without them
/// a route holds the drivetrain alone.
void describe_route(Node& node, const std::shared_ptr<const void>& definition,
                    const detail::RunScope& whole) {
    Metadata& metadata = Access::mutable_metadata(node);
    const void* drive = Access::drive_requirement_token();
    std::vector<const void*> requirements{drive};
    Access::add_owner(metadata, drive, detail::route_name(definition));
    const auto ops = detail::installed_command_ops();
    if (ops && ops->requirements) {
        detail::require_hooks_off_the_drivetrain(definition, *ops, whole);
        std::vector<detail::ComposerAccess::Hook> hooks = detail::ComposerAccess::hooks(definition);
        for (const auto& hook : detail::whole_run_hooks(whole)) hooks.push_back(hook);
        for (const auto& hook : hooks) {
            Access::mutable_identities(metadata).push_back(hook.command);
            for (const void* requirement : ops->requirements(hook.command)) {
                if (std::find(requirements.begin(), requirements.end(), requirement) ==
                    requirements.end()) {
                    requirements.push_back(requirement);
                }
                Access::add_owner(metadata, requirement,
                                  detail::hook_name(hook, definition, *ops));
            }
        }
    }
    Access::set_requirements(metadata, std::move(requirements));
    Access::set_runs_when_disabled(metadata, false);
    Access::set_interruption(metadata, detail::InterruptionBehavior::CancelSelf);
}

/// a run's recovery and one of its after commands in the same scope that share
/// subsystems, each such pair named on stderr at freeze; the auto runs as
/// written. A leg's recovery starts as the leg fails, and the leg's after
/// command, starting as the leg ends, takes the subsystems from it, as on a
/// path's own leg. The run's recovery starts at the first failure, which may be
/// mid-run, and the run's after command takes the subsystems from it only if it
/// is still running when the drive ends.
void notice_recoveries_after_shared(const std::shared_ptr<const void>& definition,
                                    const detail::RunCommands& run) {
    const auto ops = detail::installed_command_ops();
    if (!ops || !ops->requirements || !ops->name) return;
    auto notice = [&](const detail::RunScope& scope, const std::string& where) {
        if (!scope.run_on_failure) return;
        const auto recovery = ops->requirements(scope.run_on_failure);
        for (CommandHandle after : scope.run_after) {
            std::vector<std::string> names;
            for (const void* token : ops->requirements(after)) {
                if (std::find(recovery.begin(), recovery.end(), token) != recovery.end()) {
                    names.push_back(requirement_name(token));
                }
            }
            if (names.empty()) continue;
            std::sort(names.begin(), names.end());
            std::string shared;
            for (const std::string& name : names) {
                if (!shared.empty()) shared += ", ";
                shared += name;
            }
            const std::string when = where == "the whole drive"
                ? std::string("if the recovery is still running when the drive ends, the after"
                              " command interrupts it")
                : "if " + where + " fails, the after command interrupts the recovery as that"
                  " part of the drive ends";
            const std::string line = "[Tempo] the recovery '" + ops->name(scope.run_on_failure) +
                "' and the after command '" + ops->name(after) + "' on " + where + " of " +
                detail::route_name(definition) + " both require " + shared + "; " + when;
            // a step ahead of a pick holds it for robot code's first use.
            if (detail::freeze_ahead::hold(line)) continue;
            ::tempo::detail::console_err(line);
        }
    };
    notice(run.whole(), "the whole drive");
    for (const auto& [leg, scope] : run.legs()) {
        notice(scope, "the way to waypoint " + std::to_string(leg));
    }
}

std::shared_ptr<const Node> resolve_node(const std::shared_ptr<const Node>& authored,
                                         detail::FreezeTransaction& transaction) {
    auto node = Access::copy_node(*authored);
    auto& opaque = Access::mutable_opaque(*node);
    if (Access::kind(*node) == NodeKind::Opaque) {
        if (opaque.refused_check) throw std::invalid_argument(detail::kCheckStep);
        detail::OpaqueMetadata resolved{
            opaque.requirements, opaque.drive_owning,
            opaque.runs_when_disabled, opaque.interruption};
        if (opaque.resolve_metadata) {
            resolved = opaque.resolve_metadata();
        }
        if (!resolved.requirements || !resolved.drive_owning) {
            throw std::invalid_argument("opaque runnable metadata could not be resolved");
        }
        opaque.requirements = resolved.requirements;
        opaque.drive_owning = resolved.drive_owning;
        opaque.runs_when_disabled = resolved.runs_when_disabled;
        opaque.interruption = resolved.interruption;
        opaque.resolve_metadata = {};
        Metadata& metadata = Access::mutable_metadata(*node);
        Access::set_requirements(metadata, resolved.requirements);
        Access::set_runs_when_disabled(metadata, resolved.runs_when_disabled);
        Access::set_interruption(metadata, resolved.interruption);
        const std::string owner = opaque.name.empty()
            ? std::string("a step") : "the command '" + opaque.name + "'";
        for (const void* requirement : *resolved.requirements) {
            Access::add_owner(metadata, requirement, owner);
        }
        return node;
    }
    if (Access::kind(*node) == NodeKind::Composer) {
        auto owner = std::static_pointer_cast<detail::ComposerAccess::AuthorState>(
            Access::participant_owner(*node));
        const detail::RunCommands& run = Access::run(*node);
        // the run's own Setlist hooks freeze their Setlists and read what they
        // require before anything reads it, as a route's own hooks do.
        for (CommandHandle hook : run.whole().commands()) detail::prepare_native_hook(hook);
        for (const auto& [leg, scope] : run.legs()) {
            for (CommandHandle hook : scope.commands()) detail::prepare_native_hook(hook);
        }
        auto definition = transaction.prepare_composer(std::move(owner));
        const int leg_count = detail::ComposerAccess::route_section(definition).leg_count;
        for (const auto& [leg, commands] : run.legs()) {
            if (leg > leg_count) {
                throw std::invalid_argument(
                    "[Tempo] .at(" + std::to_string(leg) + ") is not a waypoint of " +
                    detail::route_name(definition) + ", which has " +
                    std::to_string(leg_count) + (leg_count == 1 ? " waypoint" : " waypoints"));
            }
        }
        // the run's own commands merge into a separate occurrence; the path's
        // own definition is untouched.
        auto occurrence = detail::ComposerAccess::occurrence(definition, run);
        Access::set_composer(*node, occurrence);
        describe_route(*node, occurrence, run.whole());
        notice_recoveries_after_shared(occurrence, run);
        return node;
    }
    if (Access::kind(*node) == NodeKind::Nested) {
        auto owner = std::static_pointer_cast<Access::AuthorState>(
            Access::nested_owner(*node));
        // a step lets go of the Setlist it names only as it closes a loop of
        // nesting, so a step holding none is that loop met again.
        if (!owner) throw std::logic_error("cyclic Setlist nesting is not allowed");
        if (transaction.setlist_visit(owner.get()) ==
            detail::FreezeTransaction::Visit::Visiting) {
            // this step closes a loop of Setlists run inside each other, which
            // can never freeze. It lets go of the Setlist it names, so the
            // Setlists on the loop free each other once nothing else holds them.
            Access::release_nested(*authored);
            throw std::logic_error("cyclic Setlist nesting is not allowed");
        }
        auto definition = Access::prepare(owner, transaction);
        // a nested Setlist compiles into its parent's run, so its prepared
        // steps are taken as they are.
        const auto& steps = Access::children(*Access::root(*definition));
        Access::clear_children(*node);
        Access::reserve_children(*node, steps.size());
        for (const auto& child : steps) {
            Access::add_child(*node, child);
        }
        Access::mutable_metadata(*node) = Access::metadata(*definition);
        Access::set_finally_actions(*node, Access::finally_actions(*definition));
        return node;
    }
    if (Access::kind(*node) == NodeKind::Wait) {
        Access::set_runs_when_disabled(Access::mutable_metadata(*node), true);
        Access::set_interruption(
            Access::mutable_metadata(*node), detail::InterruptionBehavior::CancelSelf);
        return node;
    }

    Access::clear_children(*node);
    Access::reserve_children(*node, Access::children(*authored).size());
    for (const auto& child : Access::children(*authored)) {
        Access::add_child(*node, resolve_node(child, transaction));
    }
    // a branch runs one side, so its sides are never concurrent; it holds the
    // requirements of both.
    if (Access::kind(*node) == NodeKind::Parallel ||
        Access::kind(*node) == NodeKind::Race ||
        Access::kind(*node) == NodeKind::Deadline) {
        validate_concurrent(Access::children(*node));
    }
    Access::mutable_metadata(*node) = union_metadata(Access::children(*node));
    return node;
}

void collect_routes(const std::shared_ptr<const Node>& node,
                    std::vector<std::shared_ptr<const void>>& routes) {
    if (Access::kind(*node) == NodeKind::Composer) {
        routes.push_back(Access::composer(*node));
        return;
    }
    for (const auto& child : Access::children(*node)) collect_routes(child, routes);
}

/// mirroring routes and routes that never flip cannot share an auto: which of
/// them meet would differ between alliances.
void require_one_frame(const std::shared_ptr<const Node>& root) {
    std::vector<std::shared_ptr<const void>> routes;
    collect_routes(root, routes);
    for (std::size_t i = 1; i < routes.size(); ++i) {
        const auto& first = detail::ComposerAccess::route_section(routes.front());
        if (detail::ComposerAccess::route_section(routes[i]).flip_source_identity.get() !=
            first.flip_source_identity.get()) {
            const bool first_fixed = first.origin_alliance == Alliance::Neutral;
            const auto& flipping = first_fixed ? routes[i] : routes.front();
            const auto& fixed = first_fixed ? routes.front() : routes[i];
            // tests/fixtures/api/setlistMessages.json, freeze.mixedFrames
            throw std::invalid_argument(
                "[Tempo] " + detail::route_name(flipping) + " flips with the alliance, and "
                + detail::route_name(fixed)
                + " has a neutral origin alliance and never flips; give every route of one"
                  " auto a blue or red origin alliance, or make every one neutral");
        }
    }
}

enum class RouteOrder { First, Last, All };

/// collect candidate first routes (First), candidate last routes (Last), or
/// every route (All), ignoring non-drive steps. A null candidate in Last means
/// a race member or deadline companion can be interrupted before its route ends.
/// For All, `preceded` records route nodes that may have an earlier route in the
/// same run; `prior` carries that possibility into nested nodes. First and Last
/// return whether every path starts a route, while All returns whether any path
/// does. A branch guarantees a route only when both sides do, and a race member
/// or deadline companion may be cut off before starting one.
bool collect_routes(const std::shared_ptr<const Node>& node, std::vector<const Node*>& out,
                    std::unordered_set<const Access::AuthorState*>& visiting,
                    RouteOrder order, bool cut_off,
                    std::unordered_set<const Node*>* preceded = nullptr, bool prior = false);

bool collect_sequence(const std::vector<std::shared_ptr<const Node>>& children,
                      std::vector<const Node*>& out,
                      std::unordered_set<const Access::AuthorState*>& visiting,
                      RouteOrder order, bool cut_off,
                      std::unordered_set<const Node*>* preceded, bool prior) {
    bool drives = false;
    for (std::size_t i = 0; i < children.size(); ++i) {
        const auto index = order == RouteOrder::Last ? children.size() - i - 1 : i;
        drives |= collect_routes(children[index], out, visiting, order, cut_off, preceded, prior || drives);
        if (drives && order != RouteOrder::All) return true;
    }
    return drives;
}

bool collect_routes(const std::shared_ptr<const Node>& node, std::vector<const Node*>& out,
                    std::unordered_set<const Access::AuthorState*>& visiting,
                    RouteOrder order, bool cut_off,
                    std::unordered_set<const Node*>* preceded, bool prior) {
    const auto& children = Access::children(*node);
    switch (Access::kind(*node)) {
        case NodeKind::Composer:
            if (preceded && prior) preceded->insert(node.get());
            out.push_back(order == RouteOrder::Last && cut_off ? nullptr : node.get());
            return true;
        case NodeKind::Opaque:
        case NodeKind::Wait:
            return false;
        case NodeKind::Nested: {
            if (children.empty()) {
                auto owner = std::static_pointer_cast<Access::AuthorState>(Access::nested_owner(*node));
                if (!owner || !visiting.insert(owner.get()).second) {
                    throw std::logic_error("cyclic Setlist nesting is not allowed");
                }
                const bool drives = collect_sequence(owner->children, out, visiting, order, cut_off, preceded, prior);
                visiting.erase(owner.get());
                return drives;
            }
            return collect_sequence(children, out, visiting, order, cut_off, preceded, prior);
        }
        case NodeKind::Sequence:
            return collect_sequence(children, out, visiting, order, cut_off, preceded, prior);
        case NodeKind::Parallel:
        case NodeKind::Race: {
            const bool race = Access::kind(*node) == NodeKind::Race;
            bool drives = false;
            for (const auto& child : children) {
                drives |= collect_routes(child, out, visiting, order, cut_off || race, preceded, prior);
            }
            return (order == RouteOrder::All || !race) && drives;
        }
        case NodeKind::Deadline: {
            bool drives = collect_routes(children.front(), out, visiting, order, cut_off, preceded, prior);
            for (std::size_t i = 1; i < children.size(); ++i) {
                const bool companion = collect_routes(children[i], out, visiting, order, true,
                                                      preceded, prior);
                if (order == RouteOrder::All) drives |= companion;
            }
            return drives;
        }
        case NodeKind::When: {
            const bool yes = collect_routes(children.front(), out, visiting, order, cut_off, preceded, prior);
            const bool no = children.size() > 1
                && collect_routes(children[1], out, visiting, order, cut_off, preceded, prior);
            return order == RouteOrder::All ? yes || no : yes && no;
        }
    }
    return false;
}

/// add to `out` every route of `node` that could be the first of its run to
/// start, and return whether `node`, run to its end, always starts a route. A
/// race member or deadline companion can be cut off before its route starts,
/// and a branch starts a route only when both of its sides do.
bool collect_first_routes(const std::shared_ptr<const Node>& node,
                          std::vector<const Node*>& out) {
    std::unordered_set<const Access::AuthorState*> visiting;
    return collect_routes(node, out, visiting, RouteOrder::First, false);
}

Alliance authored_alliance(const std::vector<const Node*>& routes, Alliance current) {
    if (current != Alliance::Neutral) return current;
    detail::AuthoredAllianceFrame frame;
    for (const Node* node : routes) {
        auto owner = std::static_pointer_cast<detail::ComposerAccess::AuthorState>(
            Access::participant_owner(*node));
        frame.add_path(owner->origin_alliance);
    }
    return frame.fallback().value_or(current);
}

std::optional<detail::Pose2d> endpoint(const std::shared_ptr<const Node>& root,
                                     Alliance current, RouteOrder order,
                                     const std::unordered_set<const Node*>& preceded) {
    std::vector<const Node*> candidates;
    std::unordered_set<const Access::AuthorState*> visiting;
    if (!collect_routes(root, candidates, visiting, order, false)) return std::nullopt;
    std::optional<detail::Pose2d> result;
    for (const Node* node : candidates) {
        if (!node) return std::nullopt;
        auto owner = std::static_pointer_cast<detail::ComposerAccess::AuthorState>(
            Access::participant_owner(*node));
        const auto pose = order == RouteOrder::First
            ? detail::ComposerAccess::start_pose(*owner, current)
            : detail::ComposerAccess::end_pose(*owner, current, !preceded.contains(node));
        if (!pose || (result && (result->x_m != pose->x_m || result->y_m != pose->y_m
                                || result->heading_rad != pose->heading_rad))) return std::nullopt;
        result = pose;
    }
    return result;
}

}  // namespace

namespace detail {

std::vector<CommandHandle> RunScope::commands() const {
    std::vector<CommandHandle> all = run_before;
    for (const RunTrigger& trigger : triggers) all.push_back(trigger.command);
    for (const RunTrigger& trigger : whiles) all.push_back(trigger.command);
    all.insert(all.end(), run_after.begin(), run_after.end());
    if (run_on_failure) all.push_back(run_on_failure);
    return all;
}

bool RunScope::empty() const {
    return run_before.empty() && run_after.empty() && triggers.empty() && whiles.empty() &&
           !end_when && !give_up_after_s && run_on_failure == nullptr;
}

void RunCommands::at(int n) {
    if (n < 1) {
        throw std::invalid_argument("[Tempo] .at(n) counts waypoints from 1; got " +
                                    std::to_string(n));
    }
    legs_.try_emplace(n);
    scope_ = n;
}

void RunCommands::run_before(CommandHandle command) {
    scope().run_before.push_back(require_command(command));
}

void RunCommands::run(double from, double to, CommandHandle command) {
    if (!std::isfinite(from) || !std::isfinite(to) || from < 0.0 || to < from || to > 1.0)
        throw std::invalid_argument("[Tempo] a run window must satisfy 0 <= from <= to <= 1");
    scope().triggers.push_back(RunTrigger{Condition::progress(from), require_command(command), to});
}

void RunCommands::run_after(CommandHandle command) {
    scope().run_after.push_back(require_command(command));
}

void RunCommands::run(const Condition& when, CommandHandle command) {
    require_command(command);
    if (when.kind() == Condition::Kind::Always) {
        throw std::invalid_argument("[Tempo] an always condition has no moment to run a command at");
    }
    if (scope_ == 0 && when.kind() != Condition::Kind::Progress && leg_only(when.kind())) {
        throw std::invalid_argument("[Tempo] " + condition_words(when.kind()) +
                                    " condition is measured along the drive to one waypoint;"
                                    " pick the waypoint with .at(n) first");
    }
    ComposerAccess::require_known_trigger_element(when);
    scope().triggers.push_back(RunTrigger{when, command, {}});
}

void RunCommands::run_while(const Condition& condition, CommandHandle command) {
    require_command(command);
    // refuses a condition that is not a state, worded as Composer::run_while words it.
    const Condition watched = Condition::while_holds(condition);
    ComposerAccess::require_known_trigger_element(condition);
    if (scope_ == 0) {
        scope().whiles.push_back(RunTrigger{watched, command, {}});
    } else {
        scope().triggers.push_back(RunTrigger{watched, command, {}});
    }
}

void RunCommands::end_when(const Condition& check) {
    if (check.kind() != Condition::Kind::Predicate || !check.predicate()) {
        throw std::invalid_argument("end_when requires a Condition::when check");
    }
    scope().end_when = check;
}

void RunCommands::end_when(std::function<bool()> check) {
    if (!check) throw std::invalid_argument("[Tempo] an end check is required here; got none");
    end_when(Condition::when(std::move(check)));
}

void RunCommands::give_up_after(double seconds) {
    if (!std::isfinite(seconds) || seconds <= 0.0) {
        throw std::invalid_argument("[Tempo] a give-up time must be positive and finite");
    }
    scope().give_up_after_s = seconds;
}

void RunCommands::run_on_failure(CommandHandle command) {
    scope().run_on_failure = require_command(command);
}

}  // namespace detail

// each verb is written once against `&` and forwarded from `&&`. The `&&` form
// hands the builder back by value, so one built in a single expression can be
// held with `auto&&` without referring to a temporary.
#define TEMPO_RUN_VERB(TYPE, SIG, CALL)                                        \
    TYPE TYPE::SIG && {                                                        \
        static_cast<TYPE&>(*this).CALL;                                        \
        return std::move(*this);                                               \
    }

detail::RunCommands& DriveStep::commands() {
    if (locked_) {
        throw std::logic_error(
            "[Tempo] this step is already part of an auto; start a new Step.drive");
    }
    return commands_;
}

DriveStep& DriveStep::at(int n) & { commands().at(n); return *this; }
TEMPO_RUN_VERB(DriveStep, at(int n), at(n))
DriveStep& DriveStep::run_before(CommandHandle command) & {
    commands().run_before(command);
    return *this;
}
TEMPO_RUN_VERB(DriveStep, run_before(CommandHandle command), run_before(command))
DriveStep& DriveStep::run(double from, double to, CommandHandle command) & {
    commands().run(from, to, command);
    return *this;
}
TEMPO_RUN_VERB(DriveStep, run(double from, double to, CommandHandle command), run(from, to, command))
DriveStep& DriveStep::run(const Condition& when, CommandHandle command) & {
    commands().run(when, command);
    return *this;
}
TEMPO_RUN_VERB(DriveStep, run(const Condition& when, CommandHandle command),
               run(when, command))
DriveStep& DriveStep::run_after(CommandHandle command) & {
    commands().run_after(command);
    return *this;
}
TEMPO_RUN_VERB(DriveStep, run_after(CommandHandle command), run_after(command))
DriveStep& DriveStep::end_when(const Condition& check) & {
    commands().end_when(check);
    return *this;
}
TEMPO_RUN_VERB(DriveStep, end_when(const Condition& check), end_when(check))

DriveStep& DriveStep::end_when(std::function<bool()> check) & {
    commands().end_when(std::move(check));
    return *this;
}
TEMPO_RUN_VERB(DriveStep, end_when(std::function<bool()> check), end_when(std::move(check)))
DriveStep& DriveStep::give_up_after(double seconds) & {
    commands().give_up_after(seconds);
    return *this;
}
TEMPO_RUN_VERB(DriveStep, give_up_after(double seconds), give_up_after(seconds))
DriveStep& DriveStep::run_on_failure(CommandHandle command) & {
    commands().run_on_failure(command);
    return *this;
}
TEMPO_RUN_VERB(DriveStep, run_on_failure(CommandHandle command), run_on_failure(command))
DriveStep& DriveStep::run_while(const Condition& condition, CommandHandle command) & {
    commands().run_while(condition, command);
    return *this;
}
TEMPO_RUN_VERB(DriveStep, run_while(const Condition& condition, CommandHandle command),
               run_while(condition, command))


DriveStep Step::drive(Composer& path) { return DriveStep(detail::ComposerAccess::retain(path)); }
DriveStep Step::drive(Composer&& path) { return DriveStep(detail::ComposerAccess::retain(path)); }
DriveStep Step::to(double x, double y) { return drive(Composer::startless().to(x, y)); }
DriveStep Step::to(double x, double y, double heading_rad) {
    return drive(Composer::startless().to(x, y, heading_rad));
}
DriveStep Step::to(double x, double y, const Bias& bias) {
    return drive(Composer::startless().to(x, y, bias));
}
DriveStep Step::to(double x, double y, double heading_rad, const Bias& bias) {
    return drive(Composer::startless().to(x, y, heading_rad, bias));
}

Setlist Setlist::named(std::string name) { return Setlist(std::move(name), true); }

Setlist::Setlist() : Setlist("Setlist", false) {}

Setlist::Setlist(std::string name, bool declared) {
    if (name.empty() || std::all_of(name.begin(), name.end(), [](char ch) {
            return std::isspace(static_cast<unsigned char>(ch)) != 0;
        })) {
        throw std::invalid_argument("Setlist name must be non-blank");
    }
    state_ = std::make_shared<AuthorState>();
    state_->name = std::move(name);
    state_->authoring_id = detail::next_freeze_authoring_id();
    if (declared) detail::AutoRegistry::declared(state_->name, *this);
    detail::AutoRegistry::born(this);
}

Setlist::Setlist(std::shared_ptr<AuthorState> state) : state_(std::move(state)) {
    detail::AutoRegistry::born(this);
}

Setlist::~Setlist() { detail::AutoRegistry::gone(this); }

Setlist::Setlist(Setlist&& other) noexcept : state_(std::move(other.state_)) {
    other.state_ = std::make_shared<AuthorState>();
    detail::AutoRegistry::born(this);
    detail::AutoRegistry::moved(&other, this);
}

Setlist& Setlist::operator=(Setlist&& other) noexcept {
    if (this != &other) {
        detail::AutoRegistry::gone(this);
        state_ = std::move(other.state_);
        other.state_ = std::make_shared<AuthorState>();
        detail::AutoRegistry::moved(&other, this);
    }
    return *this;
}

void Setlist::ensure_authorable() const {
    detail::auto_pose_changed();
    // a freeze a step ahead of a pick made is undone: robot code never asked for it.
    if (!state_ || (state_->frozen && !detail::freeze_ahead::undo(state_.get()))) {
        throw std::logic_error("Setlist definition is frozen and cannot be modified");
    }
    // the constructor refuses a blank name, so an unnamed state is the one a
    // move left behind. Authoring on it would publish a Definition with no
    // name and an authoring id of 0, which sorts ahead of every real participant.
    if (state_->name.empty()) {
        throw std::logic_error("Setlist has been moved from and cannot be authored");
    }
}

Setlist& Setlist::append(std::shared_ptr<const Node> node) {
    ensure_authorable();
    state_->children.push_back(std::move(node));
    state_->open_run.reset();
    state_->open_when = false;
    return *this;
}

detail::RunCommands& Setlist::run_commands() {
    ensure_authorable();
    if (!state_->open_run) {
        throw std::logic_error(
            "[Tempo] a run's commands follow .drive(path); write .drive(path) first");
    }
    return *state_->open_run;
}

void Setlist::require_open_when() const {
    if (!state_->open_when) {
        throw std::logic_error("[Tempo] .otherwise(...) follows .when(...) directly");
    }
}

void Setlist::require_check(const std::function<bool()>& check) {
    if (!check) throw std::invalid_argument("[Tempo] .when(...) needs a check; got none");
}

void Setlist::refuse_missing_step() {
    throw std::invalid_argument("[Tempo] a Setlist step is a Composer path, a command, an"
                                " action, a Setlist or Step.drive(path); got null");
}

void Setlist::refuse_missing_run() {
    throw std::invalid_argument("[Tempo] a command or a Setlist is required here; got none");
}

std::pair<std::function<bool()>, std::optional<double>> Setlist::branch_check(
        const Condition& check) {
    if (check.kind() == Condition::Kind::MatchTime) return {{}, check.trigger_value()};
    if (check.kind() == Condition::Kind::Predicate) {
        require_check(check.predicate());
        return {check.predicate(), std::nullopt};
    }
    throw std::invalid_argument(
        "[Tempo] .when(...) checks its condition once, off any path, so it takes a match"
        " time or a when condition; got " + condition_words(check.refused_kind())
        + " condition");
}

Setlist& Setlist::append_when(std::function<bool()> predicate,
                              std::optional<double> match_time_s,
                              std::shared_ptr<const Node> step) {
    auto node = std::make_shared<Node>();
    node->kind = NodeKind::When;
    node->children.push_back(std::move(step));
    node->check_predicate = std::move(predicate);
    node->check_match_time_s = match_time_s.value_or(0.0);
    node->metadata = union_metadata(node->children);
    append(node);
    state_->open_when = true;
    return *this;
}

Setlist& Setlist::complete_when(std::shared_ptr<const Node> otherwise) {
    auto node = std::make_shared<Node>(*state_->children.back());
    node->children.push_back(std::move(otherwise));
    node->metadata = union_metadata(node->children);
    state_->children.back() = std::move(node);
    state_->open_when = false;
    return *this;
}

std::shared_ptr<const Setlist::Node> Setlist::make_node(Composer& composer) {
    auto owner = detail::ComposerAccess::retain(composer);
    auto node = std::make_shared<Node>();
    node->kind = NodeKind::Composer;
    node->participant_owner = owner;
    node->metadata.requirements = std::vector<const void*>{
        detail::SetlistAccess::drive_requirement_token()};
    node->metadata.identities = {owner.get()};
    node->metadata.route_bearing = true;
    node->metadata.runs_when_disabled = false;
    return node;
}

std::shared_ptr<const Setlist::Node> Setlist::make_node(Composer&& composer) {
    return make_node(composer);
}

std::shared_ptr<const Setlist::Node> Setlist::make_node(const DriveStep& step) {
    auto node = std::make_shared<Node>();
    node->kind = NodeKind::Composer;
    node->participant_owner = step.path_;
    node->run = std::make_shared<const detail::RunCommands>(step.commands_);
    node->metadata.requirements = std::vector<const void*>{
        detail::SetlistAccess::drive_requirement_token()};
    node->metadata.identities = {step.path_.get()};
    node->metadata.route_bearing = true;
    node->metadata.runs_when_disabled = false;
    return node;
}

std::shared_ptr<const Setlist::Node> Setlist::make_node(Setlist& setlist) {
    auto node = std::make_shared<Node>();
    node->kind = NodeKind::Nested;
    node->nested_owner = setlist.state_;
    node->metadata.route_bearing = true;
    return node;
}

std::shared_ptr<const Setlist::Node> Setlist::make_node(Setlist&& setlist) {
    return make_node(setlist);
}

namespace detail {

OpaqueRunnable native_step(OwnedHook hook) {
    OpaqueRunnable step;
    step.definition = std::move(hook.owner);
    step.identity = hook.handle;
    step.requirements = std::vector<const void*>{};
    step.drive_owning = false;
    step.runs_when_disabled = false;
    step.interruption = InterruptionBehavior::CancelSelf;
    step.name = effective_command_ops().name(hook.handle);
    return step;
}

}  // namespace detail

std::shared_ptr<const Setlist::Node> Setlist::make_node(detail::OpaqueRunnable opaque) {
    if (!opaque.definition || !opaque.identity) {
        throw std::invalid_argument("opaque runnable requires owned definition and identity");
    }
    auto node = std::make_shared<Node>();
    node->kind = NodeKind::Opaque;
    node->opaque = std::move(opaque);
    node->metadata.requirements = node->opaque.requirements;
    node->metadata.identities = {node->opaque.identity};
    node->metadata.runs_when_disabled = node->opaque.runs_when_disabled;
    node->metadata.interruption = node->opaque.interruption;
    return node;
}

Setlist& Setlist::drive(Composer& path) & {
    ensure_authorable();
    auto commands = std::make_shared<detail::RunCommands>();
    auto node = std::const_pointer_cast<Node>(make_node(path));
    node->run = commands;
    append(node);
    state_->open_run = std::move(commands);
    return *this;
}
TEMPO_RUN_VERB(Setlist, drive(Composer& path), drive(path))
Setlist& Setlist::drive(Composer&& path) & { return drive(path); }
TEMPO_RUN_VERB(Setlist, drive(Composer&& path), drive(path))

Setlist& Setlist::to(double x, double y) & { return drive(Composer::startless().to(x, y)); }
TEMPO_RUN_VERB(Setlist, to(double x, double y), to(x, y))
Setlist& Setlist::to(double x, double y, double heading_rad) & {
    return drive(Composer::startless().to(x, y, heading_rad));
}
TEMPO_RUN_VERB(Setlist, to(double x, double y, double heading_rad), to(x, y, heading_rad))
Setlist& Setlist::to(double x, double y, const Bias& bias) & {
    return drive(Composer::startless().to(x, y, bias));
}
TEMPO_RUN_VERB(Setlist, to(double x, double y, const Bias& bias), to(x, y, bias))
Setlist& Setlist::to(double x, double y, double heading_rad, const Bias& bias) & {
    return drive(Composer::startless().to(x, y, heading_rad, bias));
}
TEMPO_RUN_VERB(Setlist, to(double x, double y, double heading_rad, const Bias& bias),
               to(x, y, heading_rad, bias))

Setlist& Setlist::at(int n) & { run_commands().at(n); return *this; }
TEMPO_RUN_VERB(Setlist, at(int n), at(n))
Setlist& Setlist::run_before(CommandHandle command) & {
    run_commands().run_before(command);
    return *this;
}
TEMPO_RUN_VERB(Setlist, run_before(CommandHandle command), run_before(command))
Setlist& Setlist::run(double from, double to, CommandHandle command) & {
    run_commands().run(from, to, command);
    return *this;
}
TEMPO_RUN_VERB(Setlist, run(double from, double to, CommandHandle command), run(from, to, command))
Setlist& Setlist::run(const Condition& when, CommandHandle command) & {
    run_commands().run(when, command);
    return *this;
}
TEMPO_RUN_VERB(Setlist, run(const Condition& when, CommandHandle command),
               run(when, command))
Setlist& Setlist::run_after(CommandHandle command) & {
    run_commands().run_after(command);
    return *this;
}
TEMPO_RUN_VERB(Setlist, run_after(CommandHandle command), run_after(command))
Setlist& Setlist::end_when(const Condition& check) & {
    run_commands().end_when(check);
    return *this;
}
TEMPO_RUN_VERB(Setlist, end_when(const Condition& check), end_when(check))

Setlist& Setlist::end_when(std::function<bool()> check) & {
    run_commands().end_when(std::move(check));
    return *this;
}
TEMPO_RUN_VERB(Setlist, end_when(std::function<bool()> check), end_when(std::move(check)))
Setlist& Setlist::give_up_after(double seconds) & {
    run_commands().give_up_after(seconds);
    return *this;
}
TEMPO_RUN_VERB(Setlist, give_up_after(double seconds), give_up_after(seconds))
Setlist& Setlist::run_on_failure(CommandHandle command) & {
    run_commands().run_on_failure(command);
    return *this;
}
TEMPO_RUN_VERB(Setlist, run_on_failure(CommandHandle command), run_on_failure(command))
Setlist& Setlist::run_while(const Condition& condition, CommandHandle command) & {
    run_commands().run_while(condition, command);
    return *this;
}
TEMPO_RUN_VERB(Setlist, run_while(const Condition& condition, CommandHandle command),
               run_while(condition, command))
Setlist& Setlist::finally_do(std::function<void()> action) & {
    ensure_authorable();
    if (!action) {
        throw std::invalid_argument("[Tempo] a run's command is required here; got none");
    }
    state_->finally_actions.push_back(std::move(action));
    state_->open_run.reset();
    state_->open_when = false;
    return *this;
}
TEMPO_RUN_VERB(Setlist, finally_do(std::function<void()> action), finally_do(std::move(action)))

Setlist& Setlist::then(Setlist& nested) & {
    ensure_authorable();
    return append(make_node(nested));
}
TEMPO_RUN_VERB(Setlist, then(Setlist& nested), then(nested))
Setlist& Setlist::then(Setlist&& nested) & { return then(nested); }
TEMPO_RUN_VERB(Setlist, then(Setlist&& nested), then(nested))

Setlist& Setlist::wait_for(double seconds) {
    ensure_authorable();
    if (!std::isfinite(seconds) || seconds < 0.0) {
        throw std::invalid_argument("wait duration must be finite and non-negative");
    }
    auto node = std::make_shared<Node>();
    node->kind = NodeKind::Wait;
    node->wait_seconds = seconds;
    node->metadata.requirements = std::vector<const void*>{};
    return append(node);
}

#undef TEMPO_RUN_VERB

Setlist& Setlist::append_group(NodeKind kind,
        std::vector<std::shared_ptr<const Node>> nodes) {
    auto node = std::make_shared<Node>();
    node->kind = kind;
    node->children = std::move(nodes);
    node->metadata = union_metadata(node->children);
    return append(node);
}

std::shared_ptr<const Setlist::Definition> Setlist::freeze() {
    if (state_->frozen) {
        const bool ahead = detail::freeze_ahead::is_ahead(state_.get());
        detail::freeze_ahead::reached(state_);
        // robot code's first freeze of it: compared and built as a freeze is.
        if (ahead && !detail::freeze_ahead::is_ahead(state_.get())) {
            detail::AutoRegistry::frozen(*this);
        }
        return state_->frozen;
    }
    detail::FreezeTransaction transaction;
    auto definition = prepare(state_, transaction);
    transaction.seal();
    transaction.commit();
    detail::AutoRegistry::frozen(*this);
    return definition;
}

std::shared_ptr<const Setlist::Definition> Setlist::prepare(
        const std::shared_ptr<AuthorState>& state,
        detail::FreezeTransaction& transaction) {
    detail::freeze_ahead::reached(state);
    if (state->frozen) return state->frozen;
    const auto visit = transaction.setlist_visit(state.get());
    if (visit == detail::FreezeTransaction::Visit::Visiting) {
        throw std::logic_error("cyclic Setlist nesting is not allowed");
    }
    if (visit == detail::FreezeTransaction::Visit::Prepared) {
        return transaction.prepared_setlist(state.get());
    }
    transaction.begin_setlist(state.get());
    if (state->children.empty()) throw std::logic_error("Setlist requires at least one step");
    auto root = std::make_shared<Node>();
    root->kind = NodeKind::Sequence;
    root->children.reserve(state->children.size());
    {
        const detail::freeze_ahead::Freezing scope(state.get());
        for (const auto& child : state->children) {
            root->children.push_back(resolve_node(child, transaction));
        }
    }
    root->metadata = union_metadata(root->children);
    require_one_frame(root);
    auto definition = std::shared_ptr<Definition>(new Definition());
    definition->name_ = state->name;
    definition->metadata_ = root->metadata;
    definition->finally_ = state->finally_actions;
    collect_first_routes(root, definition->first_candidates_);
    definition->root_ = std::move(root);
    transaction.add_setlist(state, definition);
    return definition;
}

std::optional<detail::Pose2d> Setlist::start_pose_value() const {
    return detail::SetlistAccess::poses(*state_).start;
}

std::optional<detail::Pose2d> Setlist::end_pose_value() const {
    return detail::SetlistAccess::poses(*state_).end;
}

const detail::AutoPoseCache& detail::SetlistAccess::poses(const AuthorState& state) {
    const auto* config = &Tempo::config();
    const auto* pack = &Tempo::pack();
    const auto generation = config_generation();
    const auto revision = auto_pose_revision.load(std::memory_order_relaxed);
    const Alliance alliance = live_alliance();
    auto& cached = state.cached_poses;
    if (cached.matches(config, pack, generation, revision, alliance)) return cached;
    auto root = std::make_shared<Node>();
    root->kind = NodeKind::Sequence;
    root->children = state.children;
    std::vector<const Node*> routes;
    std::unordered_set<const Node*> preceded;
    std::unordered_set<const AuthorState*> visiting;
    collect_routes(root, routes, visiting, RouteOrder::All, false, &preceded);
    const Alliance current = authored_alliance(routes, alliance);
    cached = {config, pack, generation, revision, alliance,
              endpoint(root, current, RouteOrder::First, preceded),
              endpoint(root, current, RouteOrder::Last, preceded)};
    return cached;
}

void Setlist::schedule() {
    if (!detail::direct_scheduler_is_configured()) {
        throw std::logic_error(detail::kSetlistUnconfigured);
    }
    // on a robot whose starts schedule, the adapter runs the command start()
    // schedules, so the root pre-planning warms is the one that runs.
    std::shared_ptr<detail::DirectAuto> target = direct_auto();
    detail::schedule_direct(detail::auto_definition(*target), detail::RunnableKind::Setlist,
                            detail::OccurrenceResetPolicy::Authored);
    detail::note_scheduled_auto(*target);
}

CommandHandle Setlist::adopt_hook(detail::OwnedHook hook) {
    run_commands().keep(std::move(hook.owner));
    return hook.handle;
}

CommandHandle DriveStep::adopt_hook(detail::OwnedHook hook) {
    commands().keep(std::move(hook.owner));
    return hook.handle;
}

std::shared_ptr<detail::DirectAuto> Setlist::direct_auto() {
    // frozen first: a registered auto's first freeze makes this auto and builds
    // its routes ahead (AutoRegistry::frozen), so a first pick warms the
    // routes already being built.
    auto definition = freeze();
    if (!state_->direct) state_->direct = detail::make_direct_auto(std::move(definition));
    return state_->direct;
}

void Setlist::start() { detail::start_auto(direct_auto()); }

bool Setlist::is_finished() const {
    return state_->direct && detail::auto_finished(*state_->direct);
}

void Setlist::warmup() { detail::warmup_auto(direct_auto()); }

void Setlist::cancel() {
    if (state_->direct) detail::cancel_auto(state_->direct);
    if (state_->frozen && detail::direct_scheduler_is_configured()) {
        detail::cancel_direct(state_->frozen.get());
    }
}
bool Setlist::is_scheduled() const {
    return state_->frozen && detail::is_scheduled_direct(state_->frozen.get());
}

}  // namespace tempo

namespace tempo::detail {
namespace {

// tests/fixtures/api/commandWorkflow.json, messages.hookDrives
constexpr const char* kHookDrives =
    "[Tempo] the Setlist given to {hook} drives ({what}); a hook runs while its route drives"
    " and cannot drive itself. Give it a Setlist with no drive, or make the Setlist its own"
    " step with .then(...)";

/// the first step of `node` that drives, described for `kHookDrives`, or empty.
std::string driving_step(const std::shared_ptr<const SetlistAccess::Node>& node) {
    switch (SetlistAccess::kind(*node)) {
        case SetlistAccess::NodeKind::Composer:
            return "a drive of " + route_name(SetlistAccess::composer(*node));
        case SetlistAccess::NodeKind::Opaque: {
            const OpaqueRunnable& step = SetlistAccess::opaque(*node);
            if (step.drive_owning.value_or(false)) {
                return "the step '" + step.name + "' requires the drivetrain";
            }
            return {};
        }
        default:
            break;
    }
    for (const auto& child : SetlistAccess::children(*node)) {
        std::string found = driving_step(child);
        if (!found.empty()) return found;
    }
    return {};
}

/// a drive-free Setlist run as a hook of a route, in place of a command: each
/// time it starts it compiles a fresh tree of the Setlist's steps, with
/// Tempo's own groups, and runs it to its end, its match_time checks counting
/// from the start of the auto that runs it; its finally_do actions run as it
/// ends. It requires what the Setlist's steps require. It freezes the Setlist
/// as its route freezes and refuses one with a drive, or a step that requires
/// the drivetrain, since the route drives.
class SetlistHook final : public CustomHook {
public:
    SetlistHook(std::string hook, std::shared_ptr<SetlistAccess::AuthorState> state)
        : hook_(std::move(hook)), state_(std::move(state)) {}

    void prepare() override {
        // the Setlist reached again by its route's freeze, which contains it
        // inside a step; robot code's use of it stands whether that freeze
        // publishes or not, as the hook's own freeze does. A freeze of it
        // undone since is prepared again.
        if (freeze_ahead::in_step()) {
            freeze_ahead::reached_hook(state_);
        } else {
            freeze_ahead::used(state_.get());
        }
        if (definition_ && definition_ == state_->frozen) return;
        std::shared_ptr<const SetlistAccess::Definition> frozen = state_->frozen;
        if (!frozen) {
            FreezeTransaction transaction;
            frozen = SetlistAccess::prepare(state_, transaction);
            transaction.seal();
            transaction.commit();
        }
        const std::string what = driving_step(SetlistAccess::root(*frozen));
        if (!what.empty()) {
            std::string text(kHookDrives);
            text.replace(text.find("{hook}"), 6, hook_);
            text.replace(text.find("{what}"), 6, what);
            throw std::invalid_argument(text);
        }
        definition_ = std::move(frozen);
    }
    void bind_auto_start(double auto_start_s) override { auto_start_s_ = auto_start_s; }
    void initialize() override {
        prepare();
        const CommandOps ops = effective_command_ops();
        const std::function<double()> clock = drive_clock();
        RouteCompiler::IoFactory make_io = [clock] {
            RouteIo io;
            io.clock = clock;
            return io;
        };
        auto assembled = assemble_tree(*definition_, ops, make_io,
                                       scheduler_free_parts(ops, clock));
        assembled.run->mark_start(std::isnan(auto_start_s_) ? clock() : auto_start_s_);
        auto_start_s_ = std::numeric_limits<double>::quiet_NaN();
        run_ = std::move(assembled.run);
        tree_ = std::move(assembled.tree);
        tree_->initialize();
    }
    void execute() override {
        if (tree_) tree_->execute();
    }
    bool is_finished() override { return !tree_ || tree_->is_finished(); }
    void end(bool interrupted) override {
        auto tree = std::move(tree_);
        if (tree) tree->end(interrupted);
        run_.reset();
    }
    std::vector<const void*> requirements() const override {
        if (!definition_) return {};
        const auto& tokens = SetlistAccess::requirements(SetlistAccess::metadata(*definition_));
        return tokens.value_or(std::vector<const void*>{});
    }
    std::string name() const override { return state_->name; }

private:
    std::string hook_;
    std::shared_ptr<SetlistAccess::AuthorState> state_;
    std::shared_ptr<const SetlistAccess::Definition> definition_;
    double auto_start_s_ = std::numeric_limits<double>::quiet_NaN();
    std::shared_ptr<AutoRun> run_;
    std::unique_ptr<RouteStep> tree_;
};

}  // namespace

OwnedHook setlist_hook(const char* hook, const Setlist& setlist) {
    if (!setlist.state_ || setlist.state_->name.empty()) {
        throw std::invalid_argument("[Tempo] a command or a Setlist is required here; got none");
    }
    return make_custom(std::make_shared<SetlistHook>(hook, setlist.state_));
}

}  // namespace tempo::detail
