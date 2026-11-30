#pragma once

#include <cmath>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "ReplanMode.h"
#include "Sensitivity.h"
#include "Types.h"
#include "detail/ConfigUnits.h"
#include "detail/LiveValues.h"

namespace tempo {

class Composer;

namespace detail { class ConfigAssembler; }

/// when and how Tempo replans. Goes in `TempoConfig::with_replanning(...)`, and
/// `Composer::replanning(...)` scopes one to a leg, where every setting it does
/// not name comes from the robot's config (`resolve_against`).
///
/// ```cpp
/// tempo::ReplanningConfigs{}        // derived drift, <= 10 Hz, 250 ms blend
/// tempo::ReplanningConfigs::off()   // never replan
///
/// tempo::ReplanningConfigs{}
///     .drift(tempo::Sensitivity::High)    // or Sensitivity::Low, or 0.4 (meters)
///     .rate(8.0)                          // Hz; default 10
///     .blend(0.3)                         // s; default 250 ms
///     .opening_first(true)                // default false
///     .mode(tempo::ReplanMode::NewPath)   // default ReplanMode::RejoinPath
/// ```
///
/// Where planning runs, on Tempo's helper threads or in the robot loop, is
/// `PlanningConfigs::in_background`.
///
/// `drift`, `rate` and `blend` also take a callable returning a plain SI number.
/// In `TempoConfig::with_replanning(...)` Tempo samples it at 5 Hz and the next
/// route it builds uses the new value. In `Composer::replanning(...)` it is read
/// once, as the route first freezes, and the route keeps that value. One that
/// throws or answers an invalid value leaves its setting to the robot and prints
/// one line. A setting the leg does not state follows the robot's config each
/// time the route is built.
class ReplanningConfigs {
public:
    /// replan when tracking drift exceeds the derived threshold (arrival
    /// tolerance + robot size; 0.25 m for a typical robot), at most every
    /// 100 ms (10 Hz), blending old to new route over 250 ms, planning each
    /// leg whole.
    ReplanningConfigs() = default;

    /// never replan: follow the originally planned route to the end.
    ///
    /// @return a replanning config with replanning disabled
    static ReplanningConfigs off() {
        ReplanningConfigs config;
        config.settings_ = ReplanSettings::defaults().disabled();
        config.scale_ = std::nullopt;
        return config;
    }

    /// how touchy the drift trigger is: `Sensitivity::High` reroutes at half
    /// the derived threshold, `Sensitivity::Low` tolerates double.
    ///
    /// @param sensitivity the scale applied to the derived drift threshold
    /// @return this `ReplanningConfigs`, for chaining
    ReplanningConfigs& drift(Sensitivity sensitivity) & {
        scale_ = sensitivity_scale(sensitivity);
        named_ &= ~kNamedThreshold;
        drift_source_ = nullptr;
        live_.clear("replanning.drift");
        return *this;
    }
    TEMPO_DETAIL_CHAIN(ReplanningConfigs, drift, (Sensitivity sensitivity), (sensitivity))

    /// the exact drift that triggers a replan.
    ///
    /// @param meters tracking error that triggers a replan, in meters; finite and positive
    /// @return this `ReplanningConfigs`, for chaining
    /// @throws std::invalid_argument if `meters` is not finite and positive
    ReplanningConfigs& drift(double meters) & {
        require_drift(meters);
        settings_.tracking_error_threshold_m = meters;
        scale_ = std::nullopt;
        named_ |= kNamedThreshold;
        drift_source_ = nullptr;
        live_.clear("replanning.drift");
        return *this;
    }
    TEMPO_DETAIL_CHAIN(ReplanningConfigs, drift, (double meters), (meters))
    TEMPO_DETAIL_UNIT_SETTER(ReplanningConfigs, drift, meter_t)

    /// the exact drift that triggers a replan, read from `meters`.
    ///
    /// @param meters supplies the tracking error that triggers a replan, in meters
    /// @return this `ReplanningConfigs`, for chaining
    /// @throws std::invalid_argument if the supplier is empty
    ReplanningConfigs& drift(detail::NumberSupplier supplied) & {
        std::function<double()> meters = std::move(supplied).take();
        require_source(meters);
        drift_source_ = live_.tunable("replanning.drift", std::move(meters), require_drift);
        scale_ = std::nullopt;
        named_ |= kNamedThreshold;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(ReplanningConfigs, drift, (detail::NumberSupplier meters),
                       (std::move(meters)))

    /// the most replans per second. Default 10 Hz.
    ///
    /// @param hz the most replans per second, in hertz; finite and positive
    /// @return this `ReplanningConfigs`, for chaining
    /// @throws std::invalid_argument if `hz` is not finite and positive
    ReplanningConfigs& rate(double hz) & {
        require_rate(hz);
        settings_.min_interval_s = 1.0 / hz;
        named_ |= kNamedRate;
        rate_source_ = nullptr;
        live_.clear("replanning.rate");
        return *this;
    }
    TEMPO_DETAIL_CHAIN(ReplanningConfigs, rate, (double hz), (hz))
    TEMPO_DETAIL_UNIT_SETTER(ReplanningConfigs, rate, hertz_t)

    /// the most replans per second, read from `hz`.
    ///
    /// @param hz supplies the most replans per second, in hertz
    /// @return this `ReplanningConfigs`, for chaining
    /// @throws std::invalid_argument if the supplier is empty
    ReplanningConfigs& rate(detail::NumberSupplier supplied) & {
        std::function<double()> hz = std::move(supplied).take();
        require_source(hz);
        rate_source_ = live_.tunable("replanning.rate", std::move(hz), require_rate);
        named_ |= kNamedRate;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(ReplanningConfigs, rate, (detail::NumberSupplier hz), (std::move(hz)))

    /// how long the old route blends into the new one. Default 250 ms.
    ///
    /// @param seconds time over which the new route blends in, in seconds; finite and not
    ///     negative. Zero means no blend.
    /// @return this `ReplanningConfigs`, for chaining
    /// @throws std::invalid_argument if `seconds` is negative or not finite
    ReplanningConfigs& blend(double seconds) & {
        require_blend(seconds);
        settings_.blend_duration_s = seconds;
        named_ |= kNamedBlend;
        blend_source_ = nullptr;
        live_.clear("replanning.blend");
        return *this;
    }
    TEMPO_DETAIL_CHAIN(ReplanningConfigs, blend, (double seconds), (seconds))
    TEMPO_DETAIL_UNIT_SETTER(ReplanningConfigs, blend, second_t)

    /// how long the old route blends into the new one, read from `seconds`.
    ///
    /// @param seconds supplies the blend time, in seconds
    /// @return this `ReplanningConfigs`, for chaining
    /// @throws std::invalid_argument if the supplier is empty
    ReplanningConfigs& blend(detail::NumberSupplier supplied) & {
        std::function<double()> seconds = std::move(supplied).take();
        require_source(seconds);
        blend_source_ = live_.tunable("replanning.blend", std::move(seconds), require_blend);
        named_ |= kNamedBlend;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(ReplanningConfigs, blend, (detail::NumberSupplier seconds),
                       (std::move(seconds)))

    /// whether a leg whose path is longer than 8 m plans its first 3 m first,
    /// so the robot starts driving while the rest is planned and arrives as a
    /// replan. Default `false`: each leg is planned whole before it drives. The
    /// opening's plan differs from the whole leg's, so the path driven differs
    /// too. A replay runtime, such as SimRun's, and a standalone `Replanner`
    /// also take that leg's replans from a worker instead of the tick. It never
    /// moves planning onto or off the robot loop; that is
    /// `PlanningConfigs::in_background`.
    ///
    /// @param enabled true to plan a long leg's opening before the rest
    /// @return this `ReplanningConfigs`, for chaining
    ReplanningConfigs& opening_first(bool enabled) & {
        settings_.async_replan = enabled;
        named_ |= kNamedAsync;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(ReplanningConfigs, opening_first, (bool enabled), (enabled))

    /// where a replan heads after the robot is pushed off its path.
    /// `ReplanMode::RejoinPath` (the default) plans back onto the planned path
    /// at the nearest point ahead and follows it, so a path shaped on purpose,
    /// such as a sweep over game pieces, is still driven; with no clear way
    /// back it drives a new path to the leg's end and logs the `rejoin`
    /// warning. `ReplanMode::NewPath` plans a new path straight to the leg's
    /// end.
    ///
    /// @param replan_mode where a replan heads
    /// @return this `ReplanningConfigs`, for chaining
    ReplanningConfigs& mode(ReplanMode replan_mode) & {
        settings_.mode = replan_mode;
        named_ |= kNamedMode;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(ReplanningConfigs, mode, (ReplanMode replan_mode), (replan_mode))

    /// where a replan heads after the robot is pushed off its path.
    ///
    /// @return the replan mode
    ReplanMode mode() const { return settings_.mode; }

    /// whether a long leg plans its opening first.
    ///
    /// @return true if a long leg plans its opening first
    bool opening_first() const { return settings_.async_replan; }

    /// the runtime settings this config stands for, before derivation, each
    /// supplier read once. The drift threshold is 0.25 m regardless of
    /// `Sensitivity`; see `resolve_against` for a leg's settings.
    ///
    /// @return the settings as given, before derivation
    /// @throws std::invalid_argument if a supplier answers a value its setter refuses
    ReplanSettings settings() const {
        ReplanSettings out = settings_;
        if (drift_source_) out.tracking_error_threshold_m = require_drift(drift_source_());
        if (rate_source_) out.min_interval_s = 1.0 / require_rate(rate_source_());
        if (blend_source_) out.blend_duration_s = require_blend(blend_source_());
        return out;
    }

    /// what this config means on a leg of a route, resolved against the
    /// robot's resolved settings (`Tempo::config().replan`): the
    /// `Sensitivity` scale applied to the robot's derived threshold, and every
    /// setting this config does not name taken from the robot rather than
    /// reset to the defaults. A leg-level `ReplanningConfigs{}` therefore keeps the
    /// robot's threshold, rate, blend, opening-first choice and mode. Each supplier
    /// is read now; one that throws or answers an invalid value leaves its setting
    /// to the robot and prints one line.
    ///
    /// @param robot the robot's resolved replanning settings
    /// @return the settings for the leg
    ReplanSettings resolve_against(const ReplanSettings& robot) const {
        const ReplanningConfigs read = with_suppliers_read();
        ReplanSettings r = read.settings_;
        if (!(read.named_ & kNamedThreshold)) {
            r.tracking_error_threshold_m =
                robot.tracking_error_threshold_m * read.scale_.value_or(1.0);
        }
        if (!(read.named_ & kNamedRate)) r.min_interval_s = robot.min_interval_s;
        if (!(read.named_ & kNamedBlend)) r.blend_duration_s = robot.blend_duration_s;
        if (!(read.named_ & kNamedAsync)) r.async_replan = robot.async_replan;
        if (!(read.named_ & kNamedMode)) r.mode = robot.mode;
        return r;
    }

private:
    friend class Composer;
    friend class detail::ConfigAssembler;

    static void require_source(const std::function<double()>& source) {
        if (!source) throw std::invalid_argument("a live replanning setting needs a supplier");
    }

    // one rule for a plain number, a unit and a supplier's answer.
    static double require_drift(double meters) {
        if (!std::isfinite(meters) || meters <= 0.0) {
            throw std::invalid_argument("drift threshold must be finite and positive");
        }
        return meters;
    }

    static double require_rate(double hz) {
        if (!std::isfinite(hz) || hz <= 0.0) {
            throw std::invalid_argument("replan rate must be finite and positive");
        }
        return hz;
    }

    static double require_blend(double seconds) {
        if (!std::isfinite(seconds) || seconds < 0.0) {
            throw std::invalid_argument("blend duration must be finite and not negative");
        }
        return seconds;
    }

    // the settings with no supplier read: a route's authoring keeps these until
    // its freeze resolves the leg.
    const ReplanSettings& unread_settings() const { return settings_; }

    // this config with each supplier's answer in place of the supplier: what a
    // frozen route holds, safe to read on a helper. A supplier that fails leaves
    // its setting unnamed, so it comes from the robot.
    ReplanningConfigs with_suppliers_read() const {
        if (!drift_source_ && !rate_source_ && !blend_source_) return *this;
        ReplanningConfigs out = *this;
        out.drift_source_ = nullptr;
        out.rate_source_ = nullptr;
        out.blend_source_ = nullptr;
        out.live_ = detail::LiveValues{};
        if (drift_source_) {
            read_for_leg(out, kNamedThreshold, [&] {
                out.settings_.tracking_error_threshold_m = require_drift(drift_source_());
            });
        }
        if (rate_source_) {
            read_for_leg(out, kNamedRate, [&] {
                out.settings_.min_interval_s = 1.0 / require_rate(rate_source_());
            });
        }
        if (blend_source_) {
            read_for_leg(out, kNamedBlend, [&] {
                out.settings_.blend_duration_s = require_blend(blend_source_());
            });
        }
        return out;
    }

    template <class Read>
    void read_for_leg(ReplanningConfigs& into, unsigned setting, Read&& read) const {
        const char* failure = nullptr;
        std::string reason;
        try {
            read();
            return;
        } catch (const std::exception& rejected) {
            reason = rejected.what();
            failure = reason.c_str();
        } catch (...) {
            failure = "a supplier threw";
        }
        into.named_ &= ~setting;
        if (!leg_failure_said_) {
            leg_failure_said_ = true;
            detail::say_live_value_ignored(failure);
        }
    }

    // the settings a leg-scoped config names; the rest come from the robot
    static constexpr unsigned kNamedThreshold = 1u;
    static constexpr unsigned kNamedRate = 1u << 1;
    static constexpr unsigned kNamedBlend = 1u << 2;
    static constexpr unsigned kNamedAsync = 1u << 3;
    static constexpr unsigned kNamedMode = 1u << 4;

    ReplanSettings settings_ = ReplanSettings::defaults();
    // derived-threshold scaling (threshold from arrival tolerance + robot size,
    // not a constant); nullopt = the exact threshold in settings stands.
    std::optional<double> scale_ = 1.0;
    unsigned named_ = 0;
    std::function<double()> drift_source_;
    std::function<double()> rate_source_;
    std::function<double()> blend_source_;
    // the suppliers among the settings above.
    detail::LiveValues live_;
    // whether a supplier that failed on a route has printed its line.
    mutable bool leg_failure_said_ = false;
};

} // namespace tempo
