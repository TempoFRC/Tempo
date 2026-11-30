#pragma once

// one run's command tree for a frozen Setlist, assembled from its nodes in
// order: route leaves through a `RouteCompiler`, each a step that decides as
// its drive starts whether it is the run's first route; native steps as
// `CommandLeafCore`s of the run; waits; branches; and parallel, race, deadline
// and sequence groups. What each part is built as is the caller's: WPILib
// commands in the adapter, stand-in steps in tests.

#include <functional>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "AutoRun.h"
#include "CommandOps.h"
#include "RouteSteps.h"
#include "SetlistAccess.h"

namespace tempo::detail {

/// how each kind of node is built.
template <class Built>
struct TreeParts {
    /// a route step and the requirement tokens its hook and whole-run commands
    /// hold beside the drivetrain (`run_requirements`).
    std::function<Built(std::unique_ptr<RouteStep>, const std::vector<const void*>&)> route;
    /// a native step, run as a `CommandLeafCore` of `run`.
    std::function<Built(const OpaqueRunnable&, const std::shared_ptr<AutoRun>&)> leaf;
    std::function<Built(double seconds)> wait;
    /// a group of `kind` over its children in order; a deadline's first child
    /// is its deadline. Any kind other than parallel, race and deadline is a
    /// sequence.
    std::function<Built(SetlistAccess::NodeKind kind, std::vector<Built> children)> group;
    /// a branch: `yes` when `check`, made once as the auto reaches it, holds,
    /// else `no`, which may be absent. Built over `BranchCore` of `run`.
    std::function<Built(std::function<bool()> check, Built yes, std::optional<Built> no,
                        const std::shared_ptr<AutoRun>& run)>
        branch;
    /// `inner` with `actions` run in order as it ends, however it ends: a
    /// Setlist's `finally_do` actions. Left empty, a tree runs none.
    std::function<Built(Built inner, std::vector<std::function<void()>> actions)> finally_do;
};

/// one run's tree, the run its steps share, and its route commands in compile order.
template <class Built>
struct AssembledTree {
    Built tree;
    std::shared_ptr<AutoRun> run;
    std::vector<RouteCommandCore*> routes;
    /// the Setlist's own finally_do actions, for a root that runs them as it
    /// ends; empty where the tree runs them itself.
    std::vector<std::function<void()>> finally_actions;
};

/// the route step a built subtree starts on as it starts and the one it ends
/// on as it ends, null where it starts or ends on anything else: a sequence
/// starts its first member as it starts and ends as its last member ends, so a
/// route before or after it links to that member as to a route beside it.
struct RouteEnds {
    RunStepCore* first = nullptr;
    RunStepCore* last = nullptr;
    /// the finally_do actions of the nested Setlists `first` starts inside,
    /// outermost first
    std::vector<std::vector<std::function<void()>>> scopes;
};

template <class Built>
Built assemble_node(const std::shared_ptr<const SetlistAccess::Node>& node,
                    const SetlistAccess::Definition& definition, RouteCompiler& compiler,
                    const CommandOps& ops, const TreeParts<Built>& parts,
                    RouteEnds* ends = nullptr) {
    using Kind = SetlistAccess::NodeKind;
    switch (SetlistAccess::kind(*node)) {
        case Kind::Composer: {
            const auto& route = SetlistAccess::composer(*node);
            const RunScope& whole = SetlistAccess::run(*node).whole();
            std::unique_ptr<RouteStep> step = compiler.compile(
                route, whole, SetlistAccess::first_candidate(definition, node.get()));
            if (ends != nullptr) {
                ends->first = dynamic_cast<RunStepCore*>(step.get());
                ends->last = ends->first;
            }
            return parts.route(std::move(step), run_requirements(route, whole, ops));
        }
        case Kind::Opaque:
            return parts.leaf(SetlistAccess::opaque(*node), compiler.run());
        case Kind::Wait:
            return parts.wait(SetlistAccess::wait_seconds(*node));
        case Kind::When: {
            const auto& sides = SetlistAccess::children(*node);
            Built yes = assemble_node(sides.front(), definition, compiler, ops, parts);
            std::optional<Built> no;
            if (sides.size() > 1) no = assemble_node(sides[1], definition, compiler, ops, parts);
            return parts.branch(
                compiler.branch_check(SetlistAccess::check_predicate(*node),
                                      SetlistAccess::check_match_time_s(*node)),
                std::move(yes), std::move(no), compiler.run());
        }
        default:
            break;
    }
    std::vector<Built> children;
    children.reserve(SetlistAccess::children(*node).size());
    const Kind kind = SetlistAccess::kind(*node);
    const bool sequence = kind != Kind::Parallel && kind != Kind::Race && kind != Kind::Deadline;
    // a member of a sequence that ends on a route step starts the route step
    // the member after it starts on, on the loop it ends, and may end moving
    // into it (`RunStepCore::link_next`), through nested Setlists and
    // sequences alike
    RunStepCore* previous = nullptr;
    RouteEnds own;
    bool first_member = true;
    for (const auto& child : SetlistAccess::children(*node)) {
        RouteEnds member;
        children.push_back(assemble_node(child, definition, compiler, ops, parts, &member));
        if (!sequence) continue;
        if (first_member) {
            own.first = member.first;
            own.scopes = member.scopes;
        }
        first_member = false;
        if (previous != nullptr && member.first != nullptr && previous != member.first) {
            previous->link_next(*member.first, member.scopes);
        }
        previous = member.last;
    }
    if (sequence) own.last = previous;
    Built group = parts.group(kind, std::move(children));
    const auto& actions = SetlistAccess::finally_actions(*node);
    // the actions run as the nested Setlist ends, so nothing flows out
    // through them
    if (!actions.empty()) {
        own.last = nullptr;
        own.scopes.insert(own.scopes.begin(), actions);
    }
    if (!actions.empty() && parts.finally_do) group = parts.finally_do(std::move(group), actions);
    if (ends != nullptr) *ends = own;
    return group;
}

/// a fresh run of `definition`: a fresh `AutoRun`, and a tree whose route
/// commands read `make_io`. With `root`, the Setlist's own finally_do actions
/// come back beside the tree for the root to run as it ends, after its
/// recoveries; otherwise the tree runs them as it ends.
template <class Built>
AssembledTree<Built> assemble_tree(const SetlistAccess::Definition& definition,
                                   const CommandOps& ops, RouteCompiler::IoFactory make_io,
                                   const TreeParts<Built>& parts, bool root = false) {
    auto run = std::make_shared<AutoRun>(ops);
    run->set_auto_name(SetlistAccess::name(definition));
    RouteCompiler compiler(run, ops, std::move(make_io));
    Built tree = assemble_node(SetlistAccess::root(definition), definition, compiler, ops, parts);
    const auto& actions = SetlistAccess::finally_actions(definition);
    if (root) {
        return AssembledTree<Built>{std::move(tree), std::move(run), compiler.routes(), actions};
    }
    if (!actions.empty() && parts.finally_do) {
        tree = parts.finally_do(std::move(tree), actions);
    }
    return AssembledTree<Built>{std::move(tree), std::move(run), compiler.routes(), {}};
}

}  // namespace tempo::detail
