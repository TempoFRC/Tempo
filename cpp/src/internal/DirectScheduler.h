#pragma once

#include <functional>
#include <memory>

namespace tempo::detail {

enum class OccurrenceResetPolicy { Authored, ForceReset, ForceNoReset };
enum class RunnableKind { Composer, Setlist };

struct DirectSchedulerPort {
    std::function<void(std::shared_ptr<const void>, RunnableKind,
                       OccurrenceResetPolicy)> schedule;
    std::function<void(const void*)> cancel;
    std::function<bool(const void*)> is_scheduled;
    /// run an action as each scheduler loop starts; optional.
    std::function<void(std::function<void()>)> on_loop_start;
    /// make the command `schedule` runs for a Setlist definition and compile
    /// its next run, so a schedule compiles nothing; optional.
    std::function<void(std::shared_ptr<const void>)> prepare;
};

/// the refusal of a Setlist or Composer run before
/// tempo::wpi::Setlist::configure(...) bound a drivetrain; the Java and Python
/// bindings say the same in their spelling (tests/fixtures/api/setlistMessages.json).
inline constexpr const char* kSetlistUnconfigured =
    "[Tempo] tempo::wpi::Setlist::configure(...) must be called before use";

void install_direct_scheduler(DirectSchedulerPort port);
void reset_direct_scheduler_for_testing();
bool direct_scheduler_is_configured();
void schedule_direct(std::shared_ptr<const void> definition, RunnableKind kind,
                     OccurrenceResetPolicy reset_policy);
void cancel_direct(const void* definition);
bool is_scheduled_direct(const void* definition);
/// make the command `schedule_direct` runs for the Setlist `definition` ahead
/// of its schedule, where the installed port can.
void prepare_direct(std::shared_ptr<const void> definition);
/// run `action` as each scheduler loop starts, from the port installed now or
/// the next one installed. Once a port has taken it, a later call does nothing.
void on_scheduler_loop_start(std::function<void()> action);

}  // namespace tempo::detail
