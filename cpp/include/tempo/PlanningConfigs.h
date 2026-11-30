#pragma once

#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "detail/ConfigUnits.h"

namespace tempo {

namespace detail { class ConfigAssembler; }

/// where and when Tempo plans. Goes in `TempoConfig::with_planning(...)`, and is
/// robot-wide only.
///
/// ```cpp
/// tempo::PlanningConfigs{}
///     .in_background(true)         // default
///     .warm_while_disabled(true)   // default
///     .preplan_ahead(2);           // default
/// ```
///
/// `Auto::warmup()` and `TempoAutos::pre_plan(...)` still run when robot code
/// calls them, whatever this config says. A route's own
/// `Composer::preplan_ahead(n)` overrides `preplan_ahead(n)` for that route.
class PlanningConfigs {
public:
    /// plans and route builds on Tempo's helper threads, registered autos built
    /// and the chosen auto planned while disabled, and 2 planning units kept
    /// ready ahead while driving.
    PlanningConfigs() = default;

    /// whether plans and route builds run on Tempo's helper threads (true, the
    /// default) or in the robot loop that needs them (false). With false a run
    /// repeats tick for tick and its plans are the same, but each plan and build
    /// stalls the loop that waits for it for as long as it takes, tens of
    /// milliseconds on a roboRIO at a leg start or replan. A warm-up while
    /// disabled then builds and plans on the loop that asks for it. Stated
    /// either way, it applies on a real robot too; false prints one line on the
    /// console when the first route is built.
    ///
    /// @param background true to plan on helper threads, false to plan in the robot loop
    /// @return this `PlanningConfigs`, for chaining
    PlanningConfigs& in_background(bool background) & {
        background_ = background;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(PlanningConfigs, in_background, (bool background), (background))

    /// whether Tempo builds every registered auto as it is configured, as the
    /// auto is frozen and after each run, and plans the auto picked on a
    /// `TempoAutos` chooser on each disabled loop. Default true. With false
    /// Tempo does none of that on its own, and each auto's first start builds
    /// its route and plans its first leg as it starts, which holds the robot at
    /// rest until that plan is ready (29 to 164 ms a plan, measured on a
    /// roboRIO). A warm-up robot code asks for still runs: `Auto::warmup()`, and the pick of a `TempoAutos::pre_plan(...)`
    /// supplier.
    ///
    /// @param warm true to build and plan autos while disabled
    /// @return this `PlanningConfigs`, for chaining
    PlanningConfigs& warm_while_disabled(bool warm) & {
        warm_ = warm;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(PlanningConfigs, warm_while_disabled, (bool warm), (warm))

    /// how many later planning units a route keeps planned ahead while driving
    /// and while it warms up. Default 2; 0 plans each unit as it starts, which
    /// holds the robot at each one until its plan lands. Larger values cost
    /// background CPU and memory, not loop time. Throws `std::invalid_argument`
    /// for a negative count.
    ///
    /// @param units planning units kept ready ahead; 0 or more
    /// @return this `PlanningConfigs`, for chaining
    /// @throws std::invalid_argument if `units` is negative
    PlanningConfigs& preplan_ahead(int units) & {
        if (units < 0) {
            throw std::invalid_argument(kNegativePreplanAhead + std::to_string(units));
        }
        preplan_ahead_ = units;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(PlanningConfigs, preplan_ahead, (int units), (units))

private:
    // the start of the message a negative `preplan_ahead` count raises, as
    // tests/fixtures/api/planningSettings.json words it; it ends with the count.
    static constexpr const char* kNegativePreplanAhead =
        "[Tempo] the planning units kept ahead must be 0 or more; got ";

    friend class detail::ConfigAssembler;

    // empty: not stated, so a process with TEMPO_PLANNING_MODE=replay off a
    // robot still replays.
    std::optional<bool> background_;
    bool warm_ = true;
    int preplan_ahead_ = 2;
};

} // namespace tempo
