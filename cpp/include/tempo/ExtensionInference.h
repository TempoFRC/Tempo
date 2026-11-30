#pragma once
#include <vector>
#include "tempo/Composer.h"
#include "tempo/CommandRegistry.h"
#include "tempo/RobotExtension.h"

namespace tempo {

// during-phase command handles: run_during + every non-null timed-trigger command (at-phase).
inline std::vector<CommandHandle> during_handles(const detail::SegmentSpec& spec) {
    std::vector<CommandHandle> v = spec.run_during;
    for (const auto& t : spec.timed_triggers) {
        if (t.command) v.push_back(t.command);  // null timed-trigger commands are skipped
    }
    return v;
}

/** Build-time footprint inference (spec §4.2): carries command effects across segments,
 *  independently of each segment's explicit extension. Mutates specs in place. */
inline void infer_segment_extensions(std::vector<detail::SegmentSpec>& specs,
                                     const CommandRegistry& registry) {
    RobotExtension sticky = RobotExtension::none();
    for (auto& spec : specs) {
        // before-phase set/clear land before the drive
        for (auto c : spec.run_before) {
            if (!c) continue;  // a null handle binds nothing
            if (auto r = registry.effect_for(c)) {
                if (r->kind == CommandEffect::Kind::Set) sticky = r->ext;
                else if (r->kind == CommandEffect::Kind::Clear) sticky = RobotExtension::none();
            }
        }
        // planning footprint = sticky ∪ during/at set|while_running
        RobotExtension command_ext = sticky;
        auto during = during_handles(spec);
        for (auto c : during) {
            if (auto r = registry.effect_for(c)) {
                if (r->kind == CommandEffect::Kind::Set || r->kind == CommandEffect::Kind::WhileRunning)
                    command_ext = command_ext.united_with(r->ext);
            }
        }
        // explicit (non-none) extension wins; else the inferred command extension
        if (spec.extension.is_none()) spec.extension = command_ext;
        // persist during/at then after set/clear (while_running never persists)
        for (auto c : during) {
            if (!c) continue;  // a null handle binds nothing
            if (auto r = registry.effect_for(c)) {
                if (r->kind == CommandEffect::Kind::Set) sticky = r->ext;
                else if (r->kind == CommandEffect::Kind::Clear) sticky = RobotExtension::none();
            }
        }
        for (auto c : spec.run_after) {
            if (!c) continue;  // a null handle binds nothing
            if (auto r = registry.effect_for(c)) {
                if (r->kind == CommandEffect::Kind::Set) sticky = r->ext;
                else if (r->kind == CommandEffect::Kind::Clear) sticky = RobotExtension::none();
            }
        }
    }
}

} // namespace tempo
