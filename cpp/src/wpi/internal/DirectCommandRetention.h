#pragma once

#include <array>
#include <cstddef>

namespace tempo::wpi::internal {

enum class DirectCommandState {
    Pending,
    ObservedScheduled,
    CancelRequested,
    Completed,
    Rejected,
};

struct DirectCommandLifecycle {
    DirectCommandState state = DirectCommandState::Pending;
};

struct DirectCommandRecoveryStats {
    std::size_t execute_count = 0;
    std::size_t natural_end_count = 0;
    std::size_t interrupted_end_count = 0;
};

enum class DirectCommandCancelTraceEvent {
    Recovery,
    Lifecycle,
};

enum class DirectCommandCancelOrderForTesting {
    RecoveryFirst,
    LifecycleFirst,
};

struct DirectCommandCancelTrace {
    std::array<DirectCommandCancelTraceEvent, 8> events{};
    std::size_t size = 0;
};

std::size_t direct_command_retained_count_for_testing();
/// recovery tails the tail owner holds, running or waiting to be freed.
std::size_t recovery_tails_alive_for_testing();
/// Setlist root commands alive, wherever they are owned.
std::size_t setlist_roots_alive_for_testing();
DirectCommandRecoveryStats direct_command_recovery_stats_for_testing();
void reset_direct_command_recovery_stats_for_testing();
const void* direct_command_recovery_identity_for_testing();
DirectCommandCancelTrace direct_command_cancel_trace_for_testing();
void reset_direct_command_cancel_trace_for_testing();
void cancel_direct_commands_in_order_for_testing(
    DirectCommandCancelOrderForTesting order);

}  // namespace tempo::wpi::internal
