#pragma once

// where the core's planning mode comes from on this side of the boundary
// (`decide_planning`): a stated `PlanningConfigs::in_background(...)`, else
// robot mode on a real robot, which never reads TEMPO_PLANNING_MODE, else that
// variable. The WPILib adapter, the one part that can ask the HAL, records
// which it is. Each line it prints is said once; a test binary turns them off.
// The C++ twin of the Java `PlanningModes` and `PlanningSettings`.

#include <optional>

namespace tempo::detail {

/// the line a config that turns background planning off prints once.
inline constexpr const char* kBackgroundOffLine =
    "[Tempo] background planning is off: each plan and route build runs in the robot loop "
    "that needs it, and stalls that loop for as long as it takes";
/// the line a replay runtime outside a test prints once.
inline constexpr const char* kReplayActiveLine =
    "[Tempo] planning in replay mode: each plan is made in the tick that needs it, which "
    "stalls a robot loop for as long as the plan takes; for simulation only";
/// the line a real robot prints once where the environment asks for replay.
inline constexpr const char* kEnvironmentIgnoredLine =
    "[Tempo] TEMPO_PLANNING_MODE=replay is ignored on a real robot, which plans in robot mode";

/// a route's planning mode, as tests/fixtures/api/planningSettings.json decides
/// it for every binding: `stamp` is the `config.planningMode` the runtime is
/// built with, or none to leave the core to read TEMPO_PLANNING_MODE;
/// `loop_waits` whether a robot loop waits for each plan and build it needs;
/// `message` the one-time console line, or null.
struct PlanningDecision {
    const char* stamp = nullptr;
    bool loop_waits = false;
    const char* message = nullptr;
};

/// the decision for a config that states `in_background` (empty where it
/// leaves it unstated), in a process whose environment does or does not ask
/// for replay, on robot hardware or off it.
inline PlanningDecision decide_planning(std::optional<bool> in_background,
                                        bool environment_replays, bool real_robot) {
    if (in_background) {
        return *in_background ? PlanningDecision{"robot", false, nullptr}
                              : PlanningDecision{"replay", true, kBackgroundOffLine};
    }
    if (real_robot) {
        return {"robot", false, environment_replays ? kEnvironmentIgnoredLine : nullptr};
    }
    return environment_replays ? PlanningDecision{nullptr, true, kReplayActiveLine}
                               : PlanningDecision{nullptr, false, nullptr};
}

/// whether a start under a config that states `now` adopts a runtime built
/// ahead under one that stated `built` (each empty where unstated): only under
/// the same stated value, whatever planning mode either names, so on a real
/// robot an unstated config and a stated true, which both plan in robot mode,
/// still do not share runtimes.
inline bool adopts_planning(std::optional<bool> built, std::optional<bool> now) {
    return built == now;
}

/// whether TEMPO_PLANNING_MODE asks for replay, read once.
bool environment_replays();

/// record whether this process runs on robot hardware (the WPILib adapter).
void set_on_real_robot(bool real);

/// whether `set_on_real_robot` recorded robot hardware.
bool on_real_robot();

/// record robot hardware when the HAL this process links reports it, as a
/// `TempoAuto` is built: the adapter's own check where it is compiled into
/// this library, else the HAL's `HAL_GetRuntimeType` looked up at run time
/// in a WPILib build, and nothing in a build without WPILib.
void note_real_robot_from_hal();

/// stand in for the HAL's report in `note_real_robot_from_hal` (a test), or
/// none to ask the HAL again.
void set_hal_report_for_test(std::optional<bool> real);

/// turn the one-time planning-mode console lines on or off (a test binary).
void set_planning_notices(bool on);

/// whether a robot loop waits for the helper work it needs, so a run repeats
/// tick for tick: where the active config turns background planning off
/// (`PlanningConfigs::in_background(false)`), on a real robot too, and
/// where it leaves it unstated, in the replay planning mode
/// (`TEMPO_PLANNING_MODE=replay`) off a robot. Read as the active config says
/// at the call.
bool loop_waits_for_builds();

} // namespace tempo::detail
