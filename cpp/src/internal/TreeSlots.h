#pragma once

// the `when` checks a route's condition trees read, each in one slot, and the
// tree JSON the core tests. Slots are numbered as the serializer meets the
// checks: leg by leg, each leg's triggers and then its aims, each tree left to
// right, a check met before keeping its slot. A check is one `when` condition
// object: a copy of it reads the same check, a second `when` of the same
// function does not. The robot code answers slot n in bit 63 - n of a tick's
// when bits, beside the low bits that answer a leg's own when triggers, so a
// route's slots and any one leg's triggers or aims number at most 64 together.
// Java: com.tempo.TreeSlots.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "tempo/Composer.h"
#include "tempo/Condition.h"

namespace tempo::detail {

// tests/fixtures/api/commandWorkflow.json, messages.conditionBudget
inline constexpr const char* kConditionBudget =
    "[Tempo] this route reads {checks} distinct when checks and one of its legs has"
    " {triggers} run triggers or aims of its own; one loop answers at most 64 of them"
    " together. Read one check object where several conditions need it, or combine checks"
    " into one lambda";

/// the checks a route's trees have numbered so far: each one's identity and
/// predicate, by slot.
struct TreeChecks {
    std::vector<const void*> ids;
    std::vector<std::function<bool()>> predicates;

    /// the slot of `check`, a when condition, numbering it the first time.
    std::size_t slot(const Condition& check) {
        const auto found = std::find(ids.begin(), ids.end(), check.identity());
        if (found != ids.end()) return static_cast<std::size_t>(found - ids.begin());
        ids.push_back(check.identity());
        predicates.push_back(check.predicate());
        return ids.size() - 1;
    }
};

/// the tree the core tests for a near, a combination, a run_while or a
/// Setlist run's own state, in the route JSON's form; an and or an or writes
/// all its parts in one array.
inline nlohmann::json condition_tree(const Condition& condition, TreeChecks& checks) {
    nlohmann::json node = nlohmann::json::object();
    const auto& parts = condition.parts();
    switch (condition.kind()) {
        case Condition::Kind::Near:
            node["near"] = {condition.near_x_m(), condition.near_y_m()};
            node["distanceM"] = condition.trigger_value();
            break;
        case Condition::Kind::Inside: node["inside"] = condition.event_name(); break;
        case Condition::Kind::MatchTime: node["matchTime"] = condition.trigger_value(); break;
        case Condition::Kind::Predicate: node["when"] = checks.slot(condition); break;
        case Condition::Kind::And:
        case Condition::Kind::Or: {
            nlohmann::json all = nlohmann::json::array();
            for (const Condition& part : parts) all.push_back(condition_tree(part, checks));
            node[condition.kind() == Condition::Kind::And ? "and" : "or"] = std::move(all);
            break;
        }
        case Condition::Kind::Not: node["not"] = condition_tree(parts[0], checks); break;
        case Condition::Kind::While:
        case Condition::Kind::Route: return condition_tree(parts[0], checks);
        default:
            throw std::logic_error("[Tempo] this condition is not a state the core tests"
                                   " every loop");
    }
    return node;
}

/// The immutable checks and leg membership shared by every run of a frozen route.
/// Each tick asks only the checks that can matter: those of the
/// current leg's trees, of every route-wide tree armed by a leg up to it, and
/// of the leg's plain when triggers, when aims and end_when, each check once;
/// a plain when trigger or aim reading a check a tree reads takes the same
/// answer. Java: com.tempo.TreeSlots.
class TreeSlotLayout {
    friend class TreeSlots;
public:
    explicit TreeSlotLayout(const std::vector<SegmentSpec>& segments) {
        const std::size_t legs = segments.size();
        std::vector<uint64_t> own(legs, 0);
        std::vector<uint64_t> wide(legs, 0);
        for (std::size_t leg = 0; leg < legs; ++leg) {
            for (const TimedTrigger& trigger : segments[leg].timed_triggers) {
                if (!trigger.condition || !trigger.condition->is_tree()) continue;
                const uint64_t mask = slots_of(*trigger.condition);
                (trigger.condition->route_wide_tree() ? wide : own)[leg] |= mask;
            }
            for (const Aim& aim : segments[leg].aims) {
                if (aim.condition() && aim.condition()->is_tree()) {
                    own[leg] |= slots_of(*aim.condition());
                }
            }
        }
        legs_.resize(legs);
        std::size_t most = 0;
        uint64_t armed = 0;
        for (std::size_t leg = 0; leg < legs; ++leg) {
            armed |= wide[leg];
            const uint64_t mask = armed | own[leg];
            Leg& plan = legs_[leg];
            for (std::size_t slot = 0; slot < checks_.ids.size() && slot < 64; ++slot) {
                if ((mask & (uint64_t{1} << slot)) == 0) continue;
                plan.ids.push_back(checks_.ids[slot]);
                plan.checks.push_back(&checks_.predicates[slot]);
                plan.slots.push_back(static_cast<int>(slot));
            }
            for (const TimedTrigger& trigger : segments[leg].timed_triggers) {
                plan.triggers.push_back(plain(trigger.condition ? &*trigger.condition : nullptr,
                                              plan));
            }
            for (const Aim& aim : segments[leg].aims) {
                plan.aims.push_back(plain(aim.condition() ? &*aim.condition() : nullptr, plan));
            }
            for (const auto& check : segments[leg].until) {
                plan.until.push_back(plain(&check, plan));
            }
            most = std::max(most, plan.checks.size());
        }
        answer_count_ = most;
        require_budget(segments);
    }

    std::size_t check_count() const { return checks_.ids.size(); }

    TreeSlotLayout(const TreeSlotLayout&) = delete;
    TreeSlotLayout& operator=(const TreeSlotLayout&) = delete;

private:
    /// what one leg's tick asks, and where each answer goes.
    struct Leg {
        std::vector<const void*> ids;
        std::vector<const std::function<bool()>*> checks;
        std::vector<int> slots;
        std::vector<int> triggers;
        std::vector<int> aims;
        std::vector<int> until;
    };

    /// the check index of a plain when condition, adding its check; else -1.
    int plain(const Condition* condition, Leg& leg) {
        if (condition == nullptr || condition->kind() != Condition::Kind::Predicate
                || !condition->predicate()) {
            return -1;
        }
        for (std::size_t i = 0; i < leg.ids.size(); ++i) {
            if (leg.ids[i] == condition->identity()) return static_cast<int>(i);
        }
        leg.ids.push_back(condition->identity());
        // Condition copies retain the node that owns the predicate after authoring ends.
        plain_checks_.push_back(*condition);
        leg.checks.push_back(&plain_checks_.back().predicate());
        leg.slots.push_back(-1);
        return static_cast<int>(leg.checks.size()) - 1;
    }

    uint64_t slots_of(const Condition& condition) {
        (void)condition_tree(condition, checks_);
        uint64_t mask = 0;
        auto add = [&](const void* id) {
            const auto& ids = checks_.ids;
            const auto found = std::find(ids.begin(), ids.end(), id);
            // past 64 checks the route is refused, so those slots need no bit.
            if (found != ids.end() && found - ids.begin() < 64) {
                mask |= uint64_t{1} << (found - ids.begin());
            }
        };
        for (const Condition& leaf : condition.leaves()) {
            if (leaf.kind() == Condition::Kind::Predicate) add(leaf.identity());
        }
        if (const Condition* held = condition.resume_check()) {
            (void)checks_.slot(*held);
            add(held->identity());
        }
        return mask;
    }

    void require_budget(const std::vector<SegmentSpec>& segments) const {
        std::size_t most = 0;
        for (const SegmentSpec& spec : segments) {
            most = std::max({most, spec.timed_triggers.size(), spec.aims.size()});
        }
        const std::size_t checks = check_count();
        if (checks + most > 64) {
            std::string text(kConditionBudget);
            text.replace(text.find("{checks}"), 8, std::to_string(checks));
            text.replace(text.find("{triggers}"), 10, std::to_string(most));
            throw std::invalid_argument(text);
        }
    }

    TreeChecks checks_;
    std::vector<Condition> plain_checks_;
    std::vector<Leg> legs_;
    std::size_t answer_count_ = 0;
};

/// One runtime's answers to the shared layout's checks, sampled once per tick.
class TreeSlots {
public:
    explicit TreeSlots(std::shared_ptr<const TreeSlotLayout> layout)
        : layout_(std::move(layout)), answers_(layout_->answer_count_, 0) {}

    const std::shared_ptr<const TreeSlotLayout>& layout() const { return layout_; }

    /// ask each check that can matter on leg `leg` once, for this tick.
    /// Allocates nothing.
    void ask(std::size_t leg) {
        leg_ = leg < layout_->legs_.size() ? &layout_->legs_[leg] : nullptr;
        if (leg_ == nullptr) return;
        for (std::size_t i = 0; i < leg_->checks.size(); ++i) {
            const std::function<bool()>& check = *leg_->checks[i];
            answers_[i] = check && check() ? 1 : 0;
        }
    }

    /// this tick's when bits: tree slots from bit 63 down, plain triggers from bit 0 up.
    uint64_t when_bits() const {
        if (leg_ == nullptr) return 0;
        uint64_t bits = 0;
        for (std::size_t i = 0; i < leg_->slots.size(); ++i) {
            if (leg_->slots[i] >= 0 && answers_[i]) bits |= uint64_t{1} << (63 - leg_->slots[i]);
        }
        const std::size_t count = std::min<std::size_t>(leg_->triggers.size(), 64);
        for (std::size_t i = 0; i < count; ++i) {
            if (leg_->triggers[i] >= 0 && answers_[static_cast<std::size_t>(leg_->triggers[i])]) {
                bits |= uint64_t{1} << i;
            }
        }
        return bits;
    }

    /// this tick's answers to the leg's plain when aims, aim i in bit i.
    uint64_t aim_bits() const {
        if (leg_ == nullptr) return 0;
        uint64_t bits = 0;
        const std::size_t count = std::min<std::size_t>(leg_->aims.size(), 64);
        for (std::size_t i = 0; i < count; ++i) {
            if (leg_->aims[i] >= 0 && answers_[static_cast<std::size_t>(leg_->aims[i])]) {
                bits |= uint64_t{1} << i;
            }
        }
        return bits;
    }

    /// this tick's answer to the leg's end_when; false for a leg with none.
    bool until() const {
        if (leg_ == nullptr) return false;
        for (int index : leg_->until) {
            if (index >= 0 && answers_[static_cast<std::size_t>(index)] != 0) return true;
        }
        return false;
    }

private:
    std::shared_ptr<const TreeSlotLayout> layout_;
    std::vector<char> answers_;
    const TreeSlotLayout::Leg* leg_ = nullptr;
};

}  // namespace tempo::detail
