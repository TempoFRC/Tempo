#pragma once

#include <cstdint>
#include <optional>

#include "tempo/TempoConfig.h"

namespace tempo::detail {

/// how often the live config is sampled at most, in seconds: 5 Hz.
inline constexpr double kLivePollPeriodS = 0.2;

/// install a rebuild a helper finished, then sample the active config's suppliers
/// if `kLivePollPeriodS` has passed since the last sample on the caller's robot
/// clock `now_s` (the first call, and a clock that went back, sample too). Call
/// on the robot loop. True when a new config was installed.
///
/// Only the loop calls a supplier. When an answer changes, new follower gains
/// take effect at once (`live_follower_gains`), and a snapshot of the values goes
/// to the urgent helper, which builds the new config with no team code. A later
/// poll installs it with one swap, so a route build sees the old config or the
/// new one. One rebuild is in flight at a time, and the newest answers go next; a
/// finished rebuild that newer answers have overtaken is not installed. A route
/// start never waits for one: it starts on the active config, and the finished
/// config reaches the next route built. Where the loop waits for builds, the
/// rebuild runs in the poll. New speed limits, arrival tolerances and obstacle
/// gap reach the next route Tempo builds, and a route warmed while disabled is
/// built again.
///
/// A setting whose supplier throws or answers what its check refuses keeps its
/// value from the last installed config, and one line names the setting and
/// reason; the other settings still apply. A new reason for that setting prints
/// its own line. Answers that are each good but refused together, including ones
/// that would take away a speed level the active config can give, leave the
/// active config in place and print the reason, and are not built again until an
/// answer other than a gain changes.
bool poll_live_config(double now_s);

/// `poll_live_config` now, whatever the rate limit says.
bool poll_live_config_now();

/// the gains a running route follows: those of the newest good answers, which
/// win over any rebuild still to land, else the active config's. Call on the
/// robot loop, with Tempo configured.
const FollowerGains& live_follower_gains();

/// install a finished rebuild if there is one.
///
/// @return whether a rebuild is still in flight. Call on the robot loop.
bool live_rebuild_in_flight();

/// run live rebuilds on the helper, or in the poll, whatever the planning mode
/// says; empty goes back to it. `Tempo::reset_for_testing` clears it.
void rebuild_live_config_on_helper_for_testing(std::optional<bool> on_helper);

/// whether a route built under `a` plans as one built under `b` would: the same
/// speed limits, arrival tolerances, obstacle gap, chassis rotation limits,
/// replanning, follower lag, drive model, terrain caps and stated background
/// planning, which decides the runtime's planning mode. Follower gains are left
/// out; a running route takes those live.
bool same_planning(const detail::RobotConfig& a, const detail::RobotConfig& b);

/// the six gains compared field by field.
bool same_gains(const FollowerGains& a, const FollowerGains& b);

/// whether a runtime built under `a` is the one `b` would build, where its
/// serialized route cannot be compared: `same_planning`, and the footprint
/// (radius and vertices) and the six gains the route carries.
bool same_route_inputs(const detail::RobotConfig& a, const detail::RobotConfig& b);

/// how many times `poll_live_config` has run its sample step: a warm-up waits for
/// new planning values to hold across polls before it builds again.
uint64_t live_poll_count();

/// forget when the live config was last sampled, the poll count, and a failure
/// already said.
void reset_live_polling();

}  // namespace tempo::detail
