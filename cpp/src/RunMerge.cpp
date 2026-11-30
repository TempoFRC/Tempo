// the legs one occurrence of a route drives when a Setlist run adds its own
// commands: copies of the route's legs with the run's leg commands merged in,
// and footprint inference run again over them. The route's own legs never
// change. Mirrors Java `com.tempo.RunMerge`.

#include <algorithm>
#include <array>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

#include "internal/TreeSlots.h"
#include "internal/ComposerAccess.h"
#include "tempo/ExtensionInference.h"
#include "tempo/Facade.h"

namespace tempo::detail {
namespace {

/// the path's recovery and the run's, for one leg of one run. Its address is
/// the command handle the leg's single fail-case slot holds; the route adopts
/// each member when the leg fails, and nothing ever runs the pair itself.
struct RecoveryPair {
    CommandHandle path;
    CommandHandle run;
};

/// the live pairs by address. Built once and never destroyed: an occurrence
/// that names a pair can outlive static destruction, held by a command the
/// WPILib adapter keeps alive to the end of the program.
struct PairRegistry {
    std::mutex mutex;
    std::unordered_map<const void*, std::array<CommandHandle, 2>> pairs;
};

PairRegistry& registry() {
    static PairRegistry* const instance = new PairRegistry();
    return *instance;
}

/// a pair registered for as long as the occurrence that names it lives.
std::shared_ptr<const void> make_pair(CommandHandle path, CommandHandle run) {
    auto* pair = new RecoveryPair{path, run};
    {
        std::scoped_lock lock(registry().mutex);
        registry().pairs[pair] = {path, run};
    }
    return std::shared_ptr<const void>(pair, [](const void* value) {
        {
            std::scoped_lock lock(registry().mutex);
            registry().pairs.erase(value);
        }
        delete static_cast<const RecoveryPair*>(value);
    });
}

std::vector<CommandHandle> concat(std::vector<CommandHandle> first,
                                  const std::vector<CommandHandle>& second) {
    first.insert(first.end(), second.begin(), second.end());
    return first;
}

/// `legs` with the footprint of every leg inferred again, counting `whole`'s
/// run_before commands as running before the first leg, its run commands
/// during every leg, and its run_after commands after the last.
void infer_with_run_effects(std::vector<detail::SegmentSpec>& legs, const RunScope& whole) {
    std::vector<CommandHandle> during;
    for (const RunTrigger& trigger : whole.triggers) during.push_back(trigger.command);
    for (const RunTrigger& trigger : whole.whiles) during.push_back(trigger.command);
    std::vector<detail::SegmentSpec> inference = legs;
    for (std::size_t i = 0; i < inference.size(); ++i) {
        if (i == 0) inference[i].run_before = concat(whole.run_before, inference[i].run_before);
        inference[i].run_during = concat(std::move(inference[i].run_during), during);
        if (i + 1 == inference.size()) {
            inference[i].run_after = concat(std::move(inference[i].run_after), whole.run_after);
        }
    }
    infer_segment_extensions(inference, Tempo::commands());
    for (std::size_t i = 0; i < legs.size(); ++i) legs[i].extension = inference[i].extension;
}

/// whether `whole` has commands that can change a footprint.
bool has_effects(const RunScope& whole) {
    return !whole.run_before.empty() || !whole.run_after.empty() ||
           !whole.triggers.empty() || !whole.whiles.empty();
}

/// the trigger `Composer::run` builds for `trigger`, at position `id`.
TimedTrigger timed_trigger(const RunTrigger& trigger, uint32_t id) {
    const Condition& when = trigger.condition;
    switch (when.kind()) {
        case Condition::Kind::Progress:
            return TimedTrigger{trigger.command, when.trigger_value(),
                                TimedTrigger::Mode::PathProgress, id, trigger.end_fraction, {}};
        case Condition::Kind::MatchTime:
            return TimedTrigger{trigger.command, when.trigger_value(),
                                TimedTrigger::Mode::AutoSeconds, 0, {}, {}};
        case Condition::Kind::Remaining:
            return TimedTrigger{trigger.command, when.trigger_value(),
                                TimedTrigger::Mode::Condition, 0, {}, when};
        case Condition::Kind::Passed:
        case Condition::Kind::Entered:
        case Condition::Kind::Exited:
        case Condition::Kind::Inside:
        case Condition::Kind::Predicate:
        case Condition::Kind::Near:
        case Condition::Kind::And:
        case Condition::Kind::Or:
        case Condition::Kind::Not:
        case Condition::Kind::While:
        case Condition::Kind::Route:
            return TimedTrigger{trigger.command, 0.0, TimedTrigger::Mode::Condition, 0, {},
                                when};
        case Condition::Kind::Always:
            break;
    }
    throw std::invalid_argument("[Tempo] an always condition has no moment to run a command at");
}

/// `spec` with one run's commands for it merged in; `recoveries` keeps any
/// recovery pair alive.
detail::SegmentSpec merge(detail::SegmentSpec spec, const RunScope& leg,
                  std::vector<std::shared_ptr<const void>>& recoveries) {
    spec.run_before = concat(std::move(spec.run_before), leg.run_before);
    spec.run_after = concat(std::move(spec.run_after), leg.run_after);
    for (const RunTrigger& trigger : leg.triggers) {
        // an explicit trigger's identity is its position among all the leg's
        // triggers, as Composer::run numbers them.
        spec.timed_triggers.push_back(
            timed_trigger(trigger, static_cast<uint32_t>(spec.timed_triggers.size() + 1)));
    }
    if (leg.end_when) spec.until.push_back(*leg.end_when);
    if (leg.give_up_after_s) {
        spec.timeout_s = spec.timeout_s ? std::min(*spec.timeout_s, *leg.give_up_after_s)
                                        : *leg.give_up_after_s;
    }
    if (leg.run_on_failure) {
        if (!spec.fail_case_fallback) {
            // the leg's give-up time is its failure deadline, as it is for Composer.
            spec.fail_case_fallback = leg.run_on_failure;
            spec.fail_case_timeout_s = spec.timeout_s;
        } else {
            auto pair = make_pair(spec.fail_case_fallback, leg.run_on_failure);
            spec.fail_case_fallback = const_cast<void*>(pair.get());
            recoveries.push_back(std::move(pair));
        }
    }
    return spec;
}

}  // namespace

std::vector<CommandHandle> ComposerAccess::recovery_members(CommandHandle command) {
    std::scoped_lock lock(registry().mutex);
    const auto found = registry().pairs.find(command);
    if (found == registry().pairs.end()) return {};
    return {found->second[0], found->second[1]};
}

std::shared_ptr<const void> ComposerAccess::occurrence(const std::shared_ptr<const void>& value,
                                                       const RunCommands& run) {
    const RunScope& whole = run.whole();
    if (run.legs().empty() && !has_effects(whole)) return value;
    auto frozen = std::static_pointer_cast<const Composer::Definition>(value);
    auto merged = std::make_shared<Composer::Definition>(*frozen);
    std::vector<detail::SegmentSpec> legs = frozen->authored_segments_;
    for (const auto& [number, commands] : run.legs()) {
        const std::size_t index = static_cast<std::size_t>(number - 1);
        legs[index] = merge(std::move(legs[index]), commands, merged->recoveries_);
    }
    if (!legs.empty()) {
        auto& triggers = legs.front().timed_triggers;
        for (const RunTrigger& trigger : whole.triggers) {
            const Condition& when = trigger.condition;
            if (when.kind() == Condition::Kind::Progress) {
                triggers.push_back(TimedTrigger{trigger.command, when.trigger_value(),
                    TimedTrigger::Mode::DriveProgress, static_cast<uint32_t>(triggers.size() + 1),
                    trigger.end_fraction, {}});
            } else if (when.kind() == Condition::Kind::Inside || when.is_tree()) {
                // a state the run fires once rides on its first leg, armed to the
                // route's end; a plain match time or when stays with the run's step.
                triggers.push_back(TimedTrigger{trigger.command, 0.0,
                    TimedTrigger::Mode::Condition, 0, {}, Condition::route_wide(when)});
            }
        }
        for (const RunTrigger& trigger : whole.whiles) {
            // the route's watch continues the one its connecting drive kept.
            auto held = [watching = whole.watching, command = trigger.command] {
                return *watching && (*watching)(command);
            };
            triggers.push_back(TimedTrigger{trigger.command, 0.0, TimedTrigger::Mode::Condition,
                0, {}, Condition::resumed_while(trigger.condition.watched(), std::move(held))});
        }
    }
    infer_with_run_effects(legs, whole);
    merged->tree_layout_ = std::make_shared<const TreeSlotLayout>(legs);
    merged->segments_ = std::move(legs);
    return merged;
}

ComposerAccess::Connector ComposerAccess::connector(const std::shared_ptr<const void>& value,
                                                    const detail::Pose2d& start,
                                                    const RunScope& whole) {
    Connector plain = connector(value, start);
    // the run's run_after commands start once the route has arrived, after the
    // connecting drive, so only what runs before and during it counts.
    RunScope effects;
    effects.run_before = whole.run_before;
    effects.triggers = whole.triggers;
    effects.whiles = whole.whiles;
    if (!has_effects(effects)) return plain;
    auto definition = std::make_shared<Composer::Definition>(
        *std::static_pointer_cast<const Composer::Definition>(plain.definition));
    std::vector<detail::SegmentSpec> legs = definition->authored_segments_;
    if (!legs.empty()) {
        // the connecting drive watches the run's states from its start, as the
        // run's step checks its match time and when triggers from then on.
        auto& triggers = legs.front().timed_triggers;
        for (const RunTrigger& trigger : whole.triggers) {
            const Condition& when = trigger.condition;
            if (when.kind() == Condition::Kind::Inside || when.is_tree()) {
                triggers.push_back(TimedTrigger{trigger.command, 0.0,
                    TimedTrigger::Mode::Condition, 0, {}, Condition::route_wide(when)});
            }
        }
        for (const RunTrigger& trigger : whole.whiles) {
            triggers.push_back(TimedTrigger{trigger.command, 0.0, TimedTrigger::Mode::Condition,
                                            0, {}, trigger.condition});
        }
    }
    infer_with_run_effects(legs, effects);
    definition->segments_ = std::move(legs);
    definition->connector_route_.reset();
    definition->connector_config_.reset();
    return {std::move(definition), std::move(plain.owner)};
}

}  // namespace tempo::detail
