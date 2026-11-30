#pragma once

#include <algorithm>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "CommandOps.h"
#include "DirectScheduler.h"
#include "AutoPoses.h"
#include "tempo/Setlist.h"

namespace tempo::detail { class DirectAuto; }

namespace tempo {
struct Setlist::AuthorState {
    mutable detail::AutoPoseCache cached_poses;
    AuthorState() = default;
    AuthorState(const AuthorState&) = delete;
    AuthorState& operator=(const AuthorState&) = delete;
    /// drops what `freeze_ahead` recorded of it.
    ~AuthorState();
    std::string name;
    std::uint64_t authoring_id = 0;
    std::vector<std::shared_ptr<const Node>> children;
    std::shared_ptr<const Definition> frozen;
    // the commands of the drive just written, which the per-run verbs add to;
    // null once another step follows it.
    std::shared_ptr<detail::RunCommands> open_run;
    // whether the step just written is a when(...) that otherwise(...) may complete.
    bool open_when = false;
    // the finally_do actions, in written order.
    std::vector<std::function<void()>> finally_actions;
    // what start() runs, made on the first start or warm-up.
    std::shared_ptr<detail::DirectAuto> direct;
};

namespace detail {

class FreezeTransaction;

class SetlistAccess {
public:
    using Definition = Setlist::Definition;
    using AuthorState = Setlist::AuthorState;
    static const AutoPoseCache& poses(const AuthorState& state);
    using Metadata = Setlist::Metadata;
    using Node = Setlist::Node;
    using NodeKind = Setlist::NodeKind;

    /// a Setlist that never registers as an auto: the one-route auto behind
    /// `Composer::schedule()` and `Composer::start()`, and other internal ones.
    static Setlist unregistered(std::string name) { return Setlist(std::move(name), false); }
    /// what `setlist.start()` runs, made now when it has not been yet.
    /// the auto state `setlist` keeps where it has made one, freezing nothing.
    static std::shared_ptr<DirectAuto> made_direct_auto(const Setlist& setlist) {
        return setlist.state_->direct;
    }
    static std::shared_ptr<DirectAuto> direct_auto(Setlist& setlist) {
        return setlist.direct_auto();
    }
    /// whether `setlist` has frozen.
    static bool frozen(const Setlist& setlist) { return setlist.state_->frozen != nullptr; }
    /// whether `setlist` holds what start() runs: a test seam.
    static bool compiled(const Setlist& setlist) { return setlist.state_->direct != nullptr; }
    /// the author state that identifies `setlist` to `freeze_ahead`.
    static const void* author_state(const Setlist& setlist) { return setlist.state_.get(); }
    static std::shared_ptr<const Definition> freeze(Setlist& setlist) {
        return setlist.freeze();
    }

    static std::shared_ptr<const Definition> prepare(
            const std::shared_ptr<AuthorState>& state, FreezeTransaction& transaction) {
        return Setlist::prepare(state, transaction);
    }

    static std::shared_ptr<const Definition> definition(
            const std::shared_ptr<const void>& value) {
        return std::static_pointer_cast<const Definition>(value);
    }

    static const Metadata& metadata(const Definition& definition) {
        return definition.metadata_;
    }

    static const std::shared_ptr<const Node>& root(const Definition& definition) {
        return definition.root_;
    }

    static const std::string& name(const Definition& definition) {
        return definition.name_;
    }

    /// whether `node`, a route of `definition`, may be the first of its run to start.
    static bool first_candidate(const Definition& definition, const Node* node) {
        const auto& candidates = definition.first_candidates_;
        return std::find(candidates.begin(), candidates.end(), node) != candidates.end();
    }

    /// a path run's own commands; empty for a route with none.
    static const RunCommands& run(const Node& node) {
        static const RunCommands kNone;
        return node.run ? *node.run : kNone;
    }
    static void set_run(Node& node, std::shared_ptr<const RunCommands> run) {
        node.run = std::move(run);
    }
    /// a branch's predicate; empty when it checks the auto clock.
    static const std::function<bool()>& check_predicate(const Node& node) {
        return node.check_predicate;
    }
    /// the auto-clock time a branch checks for when it has no predicate.
    static double check_match_time_s(const Node& node) { return node.check_match_time_s; }
    /// a nested Setlist's finally_do actions, run as its steps end.
    static const std::vector<std::function<void()>>& finally_actions(const Node& node) {
        return node.finally_actions;
    }
    static void set_finally_actions(Node& node, std::vector<std::function<void()>> actions) {
        node.finally_actions = std::move(actions);
    }
    /// a frozen Setlist's finally_do actions.
    static const std::vector<std::function<void()>>& finally_actions(
            const Definition& definition) {
        return definition.finally_;
    }

    static NodeKind kind(const Node& node) { return node.kind; }
    static const std::vector<std::shared_ptr<const Node>>& children(const Node& node) {
        return node.children;
    }
    static const std::shared_ptr<const void>& composer(const Node& node) {
        return node.composer;
    }
    static const std::shared_ptr<void>& participant_owner(const Node& node) {
        return node.participant_owner;
    }
    static std::shared_ptr<void> nested_owner(const Node& node) {
        return node.nested_owner;
    }
    /// drop an authored step's hold on the Setlist it runs. Authored nodes are
    /// built mutable and only shared as const.
    static void release_nested(const Node& node) {
        const_cast<Node&>(node).nested_owner.reset();
    }
    static void set_composer(Node& node, std::shared_ptr<const void> definition) {
        node.composer = std::move(definition);
    }
    static const OpaqueRunnable& opaque(const Node& node) { return node.opaque; }
    static OpaqueRunnable& mutable_opaque(Node& node) { return node.opaque; }
    static double wait_seconds(const Node& node) { return node.wait_seconds; }
    static const Metadata& metadata(const Node& node) { return node.metadata; }
    static Metadata& mutable_metadata(Node& node) { return node.metadata; }
    static std::shared_ptr<Node> copy_node(const Node& node) {
        return std::shared_ptr<Node>(new Node(node));
    }
    static std::shared_ptr<Node> make_node(NodeKind kind) {
        auto node = std::shared_ptr<Node>(new Node());
        node->kind = kind;
        return node;
    }
    static void set_participant_owner(Node& node, std::shared_ptr<void> owner) {
        node.participant_owner = std::move(owner);
    }
    static void clear_children(Node& node) { node.children.clear(); }
    static void reserve_children(Node& node, std::size_t size) {
        node.children.reserve(size);
    }
    static void add_child(Node& node, std::shared_ptr<const Node> child) {
        node.children.push_back(std::move(child));
    }

    static const std::optional<std::vector<const void*>>& requirements(
            const Metadata& metadata) {
        return metadata.requirements;
    }
    static bool runs_when_disabled(const Metadata& metadata) {
        return metadata.runs_when_disabled;
    }
    static InterruptionBehavior interruption(const Metadata& metadata) {
        return metadata.interruption;
    }
    static Metadata make_metadata() { return {}; }
    static void set_requirements(
            Metadata& metadata,
            std::optional<std::vector<const void*>> requirements) {
        metadata.requirements = std::move(requirements);
    }
    static void set_runs_when_disabled(Metadata& metadata, bool value) {
        metadata.runs_when_disabled = value;
    }
    static void set_interruption(Metadata& metadata, InterruptionBehavior value) {
        metadata.interruption = value;
    }
    static void set_route_bearing(Metadata& metadata, bool value) {
        metadata.route_bearing = value;
    }
    static bool route_bearing(const Metadata& metadata) {
        return metadata.route_bearing;
    }
    static const std::vector<const void*>& identities(const Metadata& metadata) {
        return metadata.identities;
    }
    static std::vector<const void*>& mutable_identities(Metadata& metadata) {
        return metadata.identities;
    }
    static const std::vector<std::pair<const void*, std::string>>& owners(
            const Metadata& metadata) {
        return metadata.owners;
    }
    /// record `owner` as the holder of `requirement` unless one already is.
    static void add_owner(Metadata& metadata, const void* requirement, std::string owner) {
        for (const auto& entry : metadata.owners) {
            if (entry.first == requirement) return;
        }
        metadata.owners.emplace_back(requirement, std::move(owner));
    }


    static OpaqueRunnable make_opaque(
            std::shared_ptr<const void> definition, const void* identity,
            std::optional<std::vector<const void*>> requirements,
            std::optional<bool> drive_owning,
            bool runs_when_disabled = true,
            InterruptionBehavior interruption = InterruptionBehavior::CancelSelf,
            std::function<OpaqueMetadata()> resolver = {}) {
        return {std::move(definition), identity, std::move(requirements), drive_owning,
                runs_when_disabled, interruption, std::move(resolver)};
    }

    static Setlist& run(Setlist& setlist, OpaqueRunnable opaque) {
        setlist.ensure_authorable();
        return setlist.append(Setlist::make_node(std::move(opaque)));
    }

    static const void* drive_requirement_token() {
        return detail::drive_requirement_token();
    }
};

}  // namespace detail
}  // namespace tempo
