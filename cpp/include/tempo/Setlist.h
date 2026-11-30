#pragma once

#include <chrono>
#include <concepts>
#include <cstddef>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "tempo/Composer.h"
#include "tempo/detail/WpilibYear.h"

namespace tempo {

class Setlist;
class DriveStep;

namespace detail {

class SetlistAccess;
class FreezeTransaction;
class DirectAuto;

enum class InterruptionBehavior { CancelSelf, CancelIncoming };

struct OpaqueMetadata {
    std::optional<std::vector<const void*>> requirements;
    std::optional<bool> drive_owning;
    bool runs_when_disabled = true;
    InterruptionBehavior interruption = InterruptionBehavior::CancelSelf;
};

struct OpaqueRunnable {
    std::shared_ptr<const void> definition;
    const void* identity = nullptr;
    std::optional<std::vector<const void*>> requirements;
    /// false means known not to own drive; nullopt means ownership metadata is absent.
    std::optional<bool> drive_owning;
    bool runs_when_disabled = true;
    InterruptionBehavior interruption = InterruptionBehavior::CancelSelf;
    std::function<OpaqueMetadata()> resolve_metadata;
    /// the command's name, for the error that names a conflicting step.
    std::string name;
    /// a check written where a step goes, refused as the Setlist freezes.
    bool refused_check = false;
};

// tests/fixtures/api/commandWorkflow.json, messages.checkStep
inline constexpr const char* kCheckStep =
    "[Tempo] a check given as a step would run once and not wait; wait for it with "
    ".waitUntil(check)";

template <typename T>
struct SetlistStepAdapter;

/// a native hook handle as a Setlist step: it requires nothing and does not
/// drive.
OpaqueRunnable native_step(OwnedHook hook);

/// a callable as a Setlist step or group member: done once when the auto
/// reaches it. One that returns `bool` is a check, refused as the Setlist
/// freezes: waiting is `wait_until`.
template <NativeHookCallable T>
struct SetlistStepAdapter<T> {
    template <typename U>
    static OpaqueRunnable convert(U&& step) {
        if constexpr (NativeWaitCallable<T>) {
            OpaqueRunnable refused = native_step(native_once([] {}));
            refused.refused_check = true;
            return refused;
        } else {
            return native_step(native_once(std::forward<U>(step)));
        }
    }
};

template <typename T>
concept AdapterSetlistStep = requires(T&& value) {
    { SetlistStepAdapter<std::remove_cvref_t<T>>::convert(std::forward<T>(value)) }
        -> std::same_as<OpaqueRunnable>;
};

/// whether `step` holds nothing to run, as a null command does. An adapter
/// reports it through `missing`; every other step holds something.
template <typename T>
bool step_missing(const T& step) {
    using Adapter = SetlistStepAdapter<std::remove_cvref_t<T>>;
    if constexpr (requires { { Adapter::missing(step) } -> std::convertible_to<bool>; }) {
        return Adapter::missing(step);
    } else {
        return false;
    }
}

/// a `run` a run adds: when it fires, the command, and whether its
/// waypoint waits for it.
struct RunTrigger {
    Condition condition;
    CommandHandle command = nullptr;
    std::optional<double> end_fraction;
};

/// one scope of a run's commands: the whole run's, or one leg's.
struct RunScope {
    std::vector<CommandHandle> run_before;
    std::vector<CommandHandle> run_after;
    std::vector<RunTrigger> triggers;
    /// the whole run's run_while hooks: the state each watches and its command.
    /// A leg's run_while rides with its triggers, as Composer::run_while's does.
    std::vector<RunTrigger> whiles;
    /// whether a run_while command is running in the run's step now, as the
    /// route takes the watch over from the connecting drive; the step that runs
    /// the scope sets it, and copies of the scope share it.
    std::shared_ptr<std::function<bool(CommandHandle)>> watching =
        std::make_shared<std::function<bool(CommandHandle)>>();
    std::optional<Condition> end_when;
    std::optional<double> give_up_after_s;
    CommandHandle run_on_failure = nullptr;

    /// every command of this scope, in the order the kinds are named.
    std::vector<CommandHandle> commands() const;
    bool empty() const;
};

/// the commands one run of a path carries: those written before any
/// `at(n)` cover the whole run, and each `at(n)` scopes the commands after it
/// to the drive to waypoint n (counted from 1) until the next `at`. Checked as
/// each command is written; whether waypoint n exists is checked when the
/// Setlist freezes, once the path's waypoints are known. Mirrors Java `com.tempo.wpi.RunCommands`.
class RunCommands {
public:
    void at(int n);
    void run_before(CommandHandle command);
    void run(double from, double to, CommandHandle command);
    void run_after(CommandHandle command);
    void run(const Condition& when, CommandHandle command);
    void run_while(const Condition& condition, CommandHandle command);
    void end_when(std::function<bool()> check);
    void end_when(const Condition& check);
    void give_up_after(double seconds);
    void run_on_failure(CommandHandle command);

    /// hold `hook`, a native hook written on this run, for as long as these
    /// commands live.
    void keep(std::shared_ptr<const void> hook) { kept_.push_back(std::move(hook)); }

    const RunScope& whole() const { return whole_; }
    /// waypoint number (from 1) -> the commands on the drive to it, in order.
    const std::map<int, RunScope>& legs() const { return legs_; }

private:
    RunScope& scope() { return scope_ == 0 ? whole_ : legs_.at(scope_); }

    RunScope whole_;
    std::vector<std::shared_ptr<const void>> kept_;
    std::map<int, RunScope> legs_;
    // 0 while the commands cover the whole run, else the leg they follow.
    int scope_ = 0;
};

/// what a group or branch takes: a path, a Setlist or a `DriveStep`, as a
/// non-const lvalue or a temporary (the Setlist retains a path or Setlist and
/// locks a `DriveStep` passed as an lvalue, so a const one is refused at the
/// call), or a command through its adapter.
template <typename T>
concept SetlistStep =
    std::same_as<std::remove_reference_t<T>, Composer> ||
    std::same_as<std::remove_reference_t<T>, Setlist> ||
    std::same_as<std::remove_reference_t<T>, DriveStep> ||
    std::same_as<std::remove_cvref_t<T>, OpaqueRunnable> || AdapterSetlistStep<T>;

}  // namespace detail

/// a path run with its own commands, for a group or a branch of a `Setlist`,
/// made by `Step::drive(path)`. Its commands mean what they mean after
/// `Setlist::drive(path)`, and belong to this run alone. A group or branch
/// takes the step as it stands when it is passed. Once a verb has taken it as
/// an lvalue, the step is locked: it can be passed again, and every later
/// command on it throws `std::logic_error`. A verb that refuses the call leaves
/// it editable. The `&&` verbs return the step by value, so
/// `auto&& step = Step::drive(path).at(1);` holds a step rather than a
/// reference to a temporary.
class DriveStep {
public:
    /// scope the commands after this to the drive to waypoint `n` of the path, until the next `at`.
    /// Waypoints count from 1 as the path editor numbers them; the start is not one.
    ///
    /// @param n waypoint number, from 1; less than 1 throws `std::invalid_argument`, and one the
    ///     path lacks fails the freeze
    /// @return this DriveStep, for chaining
    DriveStep& at(int n) &;
    /// scope the commands after this to the drive to waypoint `n` of the path, until the next `at`.
    /// Waypoints count from 1 as the path editor numbers them; the start is not one.
    ///
    /// @param n waypoint number, from 1; less than 1 throws `std::invalid_argument`, and one the
    ///     path lacks fails the freeze
    /// @return this DriveStep by value, for chaining
    DriveStep at(int n) &&;
    /// run `command` before the run (or before waypoint n's drive), and wait for it.
    ///
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this DriveStep, for chaining
    DriveStep& run_before(CommandHandle command) &;
    /// run `command` before the run (or before waypoint n's drive), and wait for it.
    ///
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this DriveStep by value, for chaining
    DriveStep run_before(CommandHandle command) &&;
    /// run `command` once the robot has covered `fraction` of the run's path distance (after
    /// `at(n)`, of the drive to waypoint n). It runs until it finishes or the route ends. The
    /// trigger fires before its waypoint counts as reached; a drive that ends without arriving does
    /// not fire it.
    ///
    /// @param fraction fraction of the run's path distance (after `at(n)`, of the drive to waypoint
    ///     n), 0 to 1; outside that throws `std::invalid_argument`
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this DriveStep, for chaining
    DriveStep& run(double fraction, CommandHandle command) & {
        return run(Condition::progress(fraction), command);
    }
    /// run `command` once the robot has covered `fraction` of the run's path distance (after
    /// `at(n)`, of the drive to waypoint n). It runs until it finishes or the route ends. The
    /// trigger fires before its waypoint counts as reached; a drive that ends without arriving does
    /// not fire it.
    ///
    /// @param fraction fraction of the run's path distance (after `at(n)`, of the drive to waypoint
    ///     n), 0 to 1; outside that throws `std::invalid_argument`
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this DriveStep by value, for chaining
    DriveStep run(double fraction, CommandHandle command) && {
        return std::move(*this).run(Condition::progress(fraction), command);
    }
    /// call `f` once at `fraction` of the path distance, as `run(fraction, command)` runs a
    /// command.
    ///
    /// @param fraction fraction of the run's path distance (after `at(n)`, of the drive to waypoint
    ///     n), 0 to 1; outside that throws `std::invalid_argument`
    /// @param f callable with no arguments, called once; a returned `bool` is dropped
    /// @return this DriveStep, for chaining
    template <detail::NativeHookCallable F>
    DriveStep& run(double fraction, F&& f) & {
        return run(Condition::progress(fraction), std::forward<F>(f));
    }
    /// call `f` once at `fraction` of the path distance, as `run(fraction, command)` runs a
    /// command.
    ///
    /// @param fraction fraction of the run's path distance (after `at(n)`, of the drive to waypoint
    ///     n), 0 to 1; outside that throws `std::invalid_argument`
    /// @param f callable with no arguments, called once; a returned `bool` is dropped
    /// @return this DriveStep by value, for chaining
    template <detail::NativeHookCallable F>
    DriveStep run(double fraction, F&& f) && {
        return std::move(*this).run(Condition::progress(fraction), std::forward<F>(f));
    }
    /// run `command` from `from` to `to` of the run's path distance (after `at(n)`, of the drive to
    /// waypoint n), and end it, interrupted, at `to` or when the drive ends first.
    ///
    /// @param from start of the window, a fraction of the run's path distance (after `at(n)`, of
    ///     the drive to waypoint n), 0 to 1
    /// @param to end of the window, a fraction of the run's path distance (after `at(n)`, of the
    ///     drive to waypoint n), from `from` to 1; a window outside 0 <= from <= to <= 1 throws
    ///     `std::invalid_argument`
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this DriveStep, for chaining
    DriveStep& run(double from, double to, CommandHandle command) &;
    /// run `command` from `from` to `to` of the run's path distance (after `at(n)`, of the drive to
    /// waypoint n), and end it, interrupted, at `to` or when the drive ends first.
    ///
    /// @param from start of the window, a fraction of the run's path distance (after `at(n)`, of
    ///     the drive to waypoint n), 0 to 1
    /// @param to end of the window, a fraction of the run's path distance (after `at(n)`, of the
    ///     drive to waypoint n), from `from` to 1; a window outside 0 <= from <= to <= 1 throws
    ///     `std::invalid_argument`
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this DriveStep by value, for chaining
    DriveStep run(double from, double to, CommandHandle command) &&;
    /// run `command` when `when` holds during the run (or on waypoint n's drive).
    ///
    /// @param when the moment to run it; before `at(n)`, `Condition::progress` or a state
    ///     (`match_time`, `when`, `near`, `inside` or a combination); after `at(n)`, any condition
    ///     `Composer::run` takes. `Condition::always()` and a leg-only moment before `at(n)` throw
    ///     `std::invalid_argument`
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this DriveStep, for chaining
    DriveStep& run(const Condition& when, CommandHandle command) &;
    /// run `command` when `when` holds during the run (or on waypoint n's drive).
    ///
    /// @param when the moment to run it; before `at(n)`, `Condition::progress` or a state
    ///     (`match_time`, `when`, `near`, `inside` or a combination); after `at(n)`, any condition
    ///     `Composer::run` takes. `Condition::always()` and a leg-only moment before `at(n)` throw
    ///     `std::invalid_argument`
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this DriveStep by value, for chaining
    DriveStep run(const Condition& when, CommandHandle command) &&;
    /// run `command` once the run (or waypoint n's drive) arrives, and wait for it.
    ///
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this DriveStep, for chaining
    DriveStep& run_after(CommandHandle command) &;
    /// run `command` once the run (or waypoint n's drive) arrives, and wait for it.
    ///
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this DriveStep by value, for chaining
    DriveStep run_after(CommandHandle command) &&;
    /// end the run (or waypoint n's drive) early once `check` is true.
    ///
    /// @param check a `Condition::when` check; any other condition throws `std::invalid_argument`
    /// @return this DriveStep, for chaining
    DriveStep& end_when(const Condition& check) &;
    /// end the run (or waypoint n's drive) early once `check` is true.
    ///
    /// @param check a `Condition::when` check; any other condition throws `std::invalid_argument`
    /// @return this DriveStep by value, for chaining
    DriveStep end_when(const Condition& check) &&;
    /// end the run (or waypoint n's drive) early once `check` is true.
    ///
    /// @param check polled while the drive runs; an empty function throws `std::invalid_argument`
    /// @return this DriveStep, for chaining
    DriveStep& end_when(std::function<bool()> check) &;
    /// end the run (or waypoint n's drive) early once `check` is true.
    ///
    /// @param check polled while the drive runs; an empty function throws `std::invalid_argument`
    /// @return this DriveStep by value, for chaining
    DriveStep end_when(std::function<bool()> check) &&;
    /// end the run (or waypoint n's drive) once it has driven for `seconds`; it counts as a
    /// failure.
    ///
    /// @param seconds time limit in seconds; must be finite and positive, else
    ///     `std::invalid_argument`
    /// @return this DriveStep, for chaining
    DriveStep& give_up_after(double seconds) &;
    /// end the run (or waypoint n's drive) once it has driven for `seconds`; it counts as a
    /// failure.
    ///
    /// @param seconds time limit in seconds; must be finite and positive, else
    ///     `std::invalid_argument`
    /// @return this DriveStep by value, for chaining
    DriveStep give_up_after(double seconds) &&;
    /// run `command` once if the run fails: a leg fails, its route cannot be built or started,
    /// a fault stops it, or the run gives up. After `at(n)`, if the drive to waypoint n fails.
    ///
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this DriveStep, for chaining
    DriveStep& run_on_failure(CommandHandle command) &;
    /// run `command` once if the run fails: a leg fails, its route cannot be built or started,
    /// a fault stops it, or the run gives up. After `at(n)`, if the drive to waypoint n fails.
    ///
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this DriveStep by value, for chaining
    DriveStep run_on_failure(CommandHandle command) &&;
    /// before the run (or waypoint n's drive), call `f` once; or, when `f` returns `bool`, wait
    /// with the robot holding still until it returns true.
    ///
    /// @param f callable with no arguments: one returning void is called once, one returning `bool`
    ///     is a check the robot holds still for until it returns true
    /// @return this DriveStep, for chaining
    template <detail::NativeHookCallable F>
    DriveStep& run_before(F&& f) & {
        return run_before(adopt_hook(detail::native_once_or_wait(std::forward<F>(f))));
    }
    /// before the run (or waypoint n's drive), call `f` once; or, when `f` returns `bool`, wait
    /// with the robot holding still until it returns true.
    ///
    /// @param f callable with no arguments: one returning void is called once, one returning `bool`
    ///     is a check the robot holds still for until it returns true
    /// @return this DriveStep by value, for chaining
    template <detail::NativeHookCallable F>
    DriveStep run_before(F&& f) && {
        return std::move(*this).run_before(adopt_hook(detail::native_once_or_wait(std::forward<F>(f))));
    }
    /// call `f` once as the window from `from` to `to` starts.
    ///
    /// @param from start of the window, a fraction of the run's path distance (after `at(n)`, of
    ///     the drive to waypoint n), 0 to 1
    /// @param to end of the window, a fraction of the run's path distance (after `at(n)`, of the
    ///     drive to waypoint n), from `from` to 1; a window outside 0 <= from <= to <= 1 throws
    ///     `std::invalid_argument`
    /// @param f callable with no arguments, called once; a returned `bool` is dropped
    /// @return this DriveStep, for chaining
    template <detail::NativeHookCallable F>
    DriveStep& run(double from, double to, F&& f) & {
        return run(from, to, adopt_hook(detail::native_once(std::forward<F>(f))));
    }
    /// call `f` once as the window from `from` to `to` starts.
    ///
    /// @param from start of the window, a fraction of the run's path distance (after `at(n)`, of
    ///     the drive to waypoint n), 0 to 1
    /// @param to end of the window, a fraction of the run's path distance (after `at(n)`, of the
    ///     drive to waypoint n), from `from` to 1; a window outside 0 <= from <= to <= 1 throws
    ///     `std::invalid_argument`
    /// @param f callable with no arguments, called once; a returned `bool` is dropped
    /// @return this DriveStep by value, for chaining
    template <detail::NativeHookCallable F>
    DriveStep run(double from, double to, F&& f) && {
        return std::move(*this).run(from, to, adopt_hook(detail::native_once(std::forward<F>(f))));
    }
    /// call `on_start` as the window from `from` to `to` starts, with no end action: `on_end` is
    /// optional, written `nullptr` where Java passes null and Python leaves it out.
    ///
    /// @param from start of the window, a fraction of the run's path distance (after `at(n)`, of
    ///     the drive to waypoint n), 0 to 1
    /// @param to end of the window, a fraction of the run's path distance (after `at(n)`, of the
    ///     drive to waypoint n), from `from` to 1; a window outside 0 <= from <= to <= 1 throws
    ///     `std::invalid_argument`
    /// @param on_start called once as the window starts; returns void
    /// @return this DriveStep, for chaining
    template <detail::NativeHookCallable Start>
    DriveStep& run(double from, double to, Start&& on_start, std::nullptr_t) & {
        static_assert(std::is_void_v<detail::HookResult<Start>>,
                      "[Tempo] a window action returns void");
        return run(from, to, adopt_hook(detail::make_window(
            std::function<void()>(std::forward<Start>(on_start)), {},
            detail::kStatelessCallable<Start>)));
    }
    /// call `on_start` as the window from `from` to `to` starts, with no end action: `on_end` is
    /// optional, written `nullptr` where Java passes null and Python leaves it out.
    ///
    /// @param from start of the window, a fraction of the run's path distance (after `at(n)`, of
    ///     the drive to waypoint n), 0 to 1
    /// @param to end of the window, a fraction of the run's path distance (after `at(n)`, of the
    ///     drive to waypoint n), from `from` to 1; a window outside 0 <= from <= to <= 1 throws
    ///     `std::invalid_argument`
    /// @param on_start called once as the window starts; returns void
    /// @return this DriveStep by value, for chaining
    template <detail::NativeHookCallable Start>
    DriveStep run(double from, double to, Start&& on_start, std::nullptr_t) && {
        static_cast<DriveStep&>(*this).run(from, to, std::forward<Start>(on_start), nullptr);
        return std::move(*this);
    }
    /// call `on_start` as the window from `from` to `to` starts and `on_end` as it ends.
    ///
    /// @param from start of the window, a fraction of the run's path distance (after `at(n)`, of
    ///     the drive to waypoint n), 0 to 1
    /// @param to end of the window, a fraction of the run's path distance (after `at(n)`, of the
    ///     drive to waypoint n), from `from` to 1; a window outside 0 <= from <= to <= 1 throws
    ///     `std::invalid_argument`
    /// @param on_start called once as the window starts
    /// @param on_end called once as the window ends, at `to` or when the drive ends first
    /// @return this DriveStep, for chaining
    template <detail::NativeHookCallable Start, detail::NativeHookCallable End>
    DriveStep& run(double from, double to, Start&& on_start, End&& on_end) & {
        return run(from, to, adopt_hook(detail::native_window(std::forward<Start>(on_start),
                                                std::forward<End>(on_end))));
    }
    /// call `on_start` as the window from `from` to `to` starts and `on_end` as it ends.
    ///
    /// @param from start of the window, a fraction of the run's path distance (after `at(n)`, of
    ///     the drive to waypoint n), 0 to 1
    /// @param to end of the window, a fraction of the run's path distance (after `at(n)`, of the
    ///     drive to waypoint n), from `from` to 1; a window outside 0 <= from <= to <= 1 throws
    ///     `std::invalid_argument`
    /// @param on_start called once as the window starts
    /// @param on_end called once as the window ends, at `to` or when the drive ends first
    /// @return this DriveStep by value, for chaining
    template <detail::NativeHookCallable Start, detail::NativeHookCallable End>
    DriveStep run(double from, double to, Start&& on_start, End&& on_end) && {
        return std::move(*this).run(from, to, adopt_hook(detail::native_window(
            std::forward<Start>(on_start), std::forward<End>(on_end))));
    }
    /// call `f` once when `when` holds during the run (or on waypoint n's drive).
    ///
    /// @param when the moment to run it; before `at(n)`, `Condition::progress` or a state
    ///     (`match_time`, `when`, `near`, `inside` or a combination); after `at(n)`, any condition
    ///     `Composer::run` takes. `Condition::always()` and a leg-only moment before `at(n)` throw
    ///     `std::invalid_argument`
    /// @param f callable with no arguments, called once; a returned `bool` is dropped
    /// @return this DriveStep, for chaining
    template <detail::NativeHookCallable F>
    DriveStep& run(const Condition& when, F&& f) & {
        return run(when, adopt_hook(detail::native_once(std::forward<F>(f))));
    }
    /// call `f` once when `when` holds during the run (or on waypoint n's drive).
    ///
    /// @param when the moment to run it; before `at(n)`, `Condition::progress` or a state
    ///     (`match_time`, `when`, `near`, `inside` or a combination); after `at(n)`, any condition
    ///     `Composer::run` takes. `Condition::always()` and a leg-only moment before `at(n)` throw
    ///     `std::invalid_argument`
    /// @param f callable with no arguments, called once; a returned `bool` is dropped
    /// @return this DriveStep by value, for chaining
    template <detail::NativeHookCallable F>
    DriveStep run(const Condition& when, F&& f) && {
        return std::move(*this).run(when, adopt_hook(detail::native_once(std::forward<F>(f))));
    }
    /// once the run (or waypoint n's drive) arrives, call `f` once; or, when `f` returns `bool`,
    /// wait with the robot holding still until it returns true.
    ///
    /// @param f callable with no arguments: one returning void is called once, one returning `bool`
    ///     is a check the robot holds still for until it returns true
    /// @return this DriveStep, for chaining
    template <detail::NativeHookCallable F>
    DriveStep& run_after(F&& f) & {
        return run_after(adopt_hook(detail::native_once_or_wait(std::forward<F>(f))));
    }
    /// once the run (or waypoint n's drive) arrives, call `f` once; or, when `f` returns `bool`,
    /// wait with the robot holding still until it returns true.
    ///
    /// @param f callable with no arguments: one returning void is called once, one returning `bool`
    ///     is a check the robot holds still for until it returns true
    /// @return this DriveStep by value, for chaining
    template <detail::NativeHookCallable F>
    DriveStep run_after(F&& f) && {
        return std::move(*this).run_after(adopt_hook(detail::native_once_or_wait(std::forward<F>(f))));
    }
    /// call `f` once if the run (or waypoint n's drive) fails.
    ///
    /// @param f callable with no arguments, called once; a returned `bool` is dropped
    /// @return this DriveStep, for chaining
    template <detail::NativeHookCallable F>
    DriveStep& run_on_failure(F&& f) & {
        return run_on_failure(adopt_hook(detail::native_once(std::forward<F>(f))));
    }
    /// call `f` once if the run (or waypoint n's drive) fails.
    ///
    /// @param f callable with no arguments, called once; a returned `bool` is dropped
    /// @return this DriveStep by value, for chaining
    template <detail::NativeHookCallable F>
    DriveStep run_on_failure(F&& f) && {
        return std::move(*this).run_on_failure(adopt_hook(detail::native_once(std::forward<F>(f))));
    }

    /// run `command` while `condition` holds, from the start of the run's drive (or waypoint n's
    /// drive) until the run ends, as `Setlist::run_while` runs it.
    ///
    /// @param condition a state: `Condition::near`, `inside`, `match_time`, `when` or a
    ///     combination; another condition throws `std::invalid_argument`
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this DriveStep, for chaining
    DriveStep& run_while(const Condition& condition, CommandHandle command) &;
    /// run `command` while `condition` holds, from the start of the run's drive (or waypoint n's
    /// drive) until the run ends, as `Setlist::run_while` runs it.
    ///
    /// @param condition a state: `Condition::near`, `inside`, `match_time`, `when` or a
    ///     combination; another condition throws `std::invalid_argument`
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this DriveStep by value, for chaining
    DriveStep run_while(const Condition& condition, CommandHandle command) &&;
    /// call `on_start` each time `condition` comes to hold.
    ///
    /// @param condition a state: `Condition::near`, `inside`, `match_time`, `when` or a
    ///     combination; another condition throws `std::invalid_argument`
    /// @param on_start called each time the condition comes to hold; returns void
    /// @return this DriveStep, for chaining
    template <detail::NativeHookCallable Start>
    DriveStep& run_while(const Condition& condition, Start&& on_start) & {
        static_assert(std::is_void_v<detail::HookResult<Start>>,
                      "[Tempo] a run_while action returns void");
        return run_while(condition, adopt_hook(detail::make_window(
            std::function<void()>(std::forward<Start>(on_start)), {},
            detail::kStatelessCallable<Start>)));
    }
    /// call `on_start` each time `condition` comes to hold.
    ///
    /// @param condition a state: `Condition::near`, `inside`, `match_time`, `when` or a
    ///     combination; another condition throws `std::invalid_argument`
    /// @param on_start called each time the condition comes to hold; returns void
    /// @return this DriveStep by value, for chaining
    template <detail::NativeHookCallable Start>
    DriveStep run_while(const Condition& condition, Start&& on_start) && {
        static_cast<DriveStep&>(*this).run_while(condition, std::forward<Start>(on_start));
        return std::move(*this);
    }
    /// call `on_start` each time `condition` comes to hold and `on_end` each time it stops holding,
    /// or the run ends while it holds.
    ///
    /// @param condition a state: `Condition::near`, `inside`, `match_time`, `when` or a
    ///     combination; another condition throws `std::invalid_argument`
    /// @param on_start called each time the condition comes to hold
    /// @param on_end called each time it stops holding, or the run ends while it holds
    /// @return this DriveStep, for chaining
    template <detail::NativeHookCallable Start, detail::NativeHookCallable End>
    DriveStep& run_while(const Condition& condition, Start&& on_start, End&& on_end) & {
        return run_while(condition, adopt_hook(detail::native_window(
            std::forward<Start>(on_start), std::forward<End>(on_end))));
    }
    /// call `on_start` each time `condition` comes to hold and `on_end` each time it stops holding,
    /// or the run ends while it holds.
    ///
    /// @param condition a state: `Condition::near`, `inside`, `match_time`, `when` or a
    ///     combination; another condition throws `std::invalid_argument`
    /// @param on_start called each time the condition comes to hold
    /// @param on_end called each time it stops holding, or the run ends while it holds
    /// @return this DriveStep by value, for chaining
    template <detail::NativeHookCallable Start, detail::NativeHookCallable End>
    DriveStep run_while(const Condition& condition, Start&& on_start, End&& on_end) && {
        static_cast<DriveStep&>(*this).run_while(condition, std::forward<Start>(on_start),
                                                 std::forward<End>(on_end));
        return std::move(*this);
    }
    /// run `setlist`'s steps before the run (or waypoint n's drive) drives, and wait for them. The
    /// Setlist must not drive.
    ///
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this DriveStep, for chaining
    DriveStep& run_before(const Setlist& setlist) & {
        return run_before(adopt_hook(detail::setlist_hook("runBefore", setlist)));
    }
    /// run `setlist`'s steps before the run (or waypoint n's drive) drives, and wait for them. The
    /// Setlist must not drive.
    ///
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this DriveStep by value, for chaining
    DriveStep run_before(const Setlist& setlist) && {
        static_cast<DriveStep&>(*this).run_before(setlist);
        return std::move(*this);
    }
    /// run `setlist`'s steps once the run (or waypoint n's drive) arrives, and wait for them. The
    /// Setlist must not drive.
    ///
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this DriveStep, for chaining
    DriveStep& run_after(const Setlist& setlist) & {
        return run_after(adopt_hook(detail::setlist_hook("runAfter", setlist)));
    }
    /// run `setlist`'s steps once the run (or waypoint n's drive) arrives, and wait for them. The
    /// Setlist must not drive.
    ///
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this DriveStep by value, for chaining
    DriveStep run_after(const Setlist& setlist) && {
        static_cast<DriveStep&>(*this).run_after(setlist);
        return std::move(*this);
    }
    /// run `setlist`'s steps at `fraction` of the path distance while the run keeps driving. The
    /// Setlist must not drive.
    ///
    /// @param fraction fraction of the run's path distance (after `at(n)`, of the drive to waypoint
    ///     n), 0 to 1; outside that throws `std::invalid_argument`
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this DriveStep, for chaining
    DriveStep& run(double fraction, const Setlist& setlist) & {
        return run(fraction, adopt_hook(detail::setlist_hook("run", setlist)));
    }
    /// run `setlist`'s steps at `fraction` of the path distance while the run keeps driving. The
    /// Setlist must not drive.
    ///
    /// @param fraction fraction of the run's path distance (after `at(n)`, of the drive to waypoint
    ///     n), 0 to 1; outside that throws `std::invalid_argument`
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this DriveStep by value, for chaining
    DriveStep run(double fraction, const Setlist& setlist) && {
        static_cast<DriveStep&>(*this).run(fraction, setlist);
        return std::move(*this);
    }
    /// run `setlist`'s steps over the window from `from` to `to` of the path distance. The Setlist
    /// must not drive.
    ///
    /// @param from start of the window, a fraction of the run's path distance (after `at(n)`, of
    ///     the drive to waypoint n), 0 to 1
    /// @param to end of the window, a fraction of the run's path distance (after `at(n)`, of the
    ///     drive to waypoint n), from `from` to 1; a window outside 0 <= from <= to <= 1 throws
    ///     `std::invalid_argument`
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this DriveStep, for chaining
    DriveStep& run(double from, double to, const Setlist& setlist) & {
        return run(from, to, adopt_hook(detail::setlist_hook("run", setlist)));
    }
    /// run `setlist`'s steps over the window from `from` to `to` of the path distance. The Setlist
    /// must not drive.
    ///
    /// @param from start of the window, a fraction of the run's path distance (after `at(n)`, of
    ///     the drive to waypoint n), 0 to 1
    /// @param to end of the window, a fraction of the run's path distance (after `at(n)`, of the
    ///     drive to waypoint n), from `from` to 1; a window outside 0 <= from <= to <= 1 throws
    ///     `std::invalid_argument`
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this DriveStep by value, for chaining
    DriveStep run(double from, double to, const Setlist& setlist) && {
        static_cast<DriveStep&>(*this).run(from, to, setlist);
        return std::move(*this);
    }
    /// run `setlist`'s steps when `when` holds during the run (or on waypoint n's drive). The
    /// Setlist must not drive.
    ///
    /// @param when the moment to run it; before `at(n)`, `Condition::progress` or a state
    ///     (`match_time`, `when`, `near`, `inside` or a combination); after `at(n)`, any condition
    ///     `Composer::run` takes. `Condition::always()` and a leg-only moment before `at(n)` throw
    ///     `std::invalid_argument`
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this DriveStep, for chaining
    DriveStep& run(const Condition& when, const Setlist& setlist) & {
        return run(when, adopt_hook(detail::setlist_hook("run", setlist)));
    }
    /// run `setlist`'s steps when `when` holds during the run (or on waypoint n's drive). The
    /// Setlist must not drive.
    ///
    /// @param when the moment to run it; before `at(n)`, `Condition::progress` or a state
    ///     (`match_time`, `when`, `near`, `inside` or a combination); after `at(n)`, any condition
    ///     `Composer::run` takes. `Condition::always()` and a leg-only moment before `at(n)` throw
    ///     `std::invalid_argument`
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this DriveStep by value, for chaining
    DriveStep run(const Condition& when, const Setlist& setlist) && {
        static_cast<DriveStep&>(*this).run(when, setlist);
        return std::move(*this);
    }
    /// run `setlist`'s steps each time `condition` comes to hold, and end them, interrupted, each
    /// time it stops holding. The Setlist must not drive.
    ///
    /// @param condition a state: `Condition::near`, `inside`, `match_time`, `when` or a
    ///     combination; another condition throws `std::invalid_argument`
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this DriveStep, for chaining
    DriveStep& run_while(const Condition& condition, const Setlist& setlist) & {
        return run_while(condition, adopt_hook(detail::setlist_hook("runWhile", setlist)));
    }
    /// run `setlist`'s steps each time `condition` comes to hold, and end them, interrupted, each
    /// time it stops holding. The Setlist must not drive.
    ///
    /// @param condition a state: `Condition::near`, `inside`, `match_time`, `when` or a
    ///     combination; another condition throws `std::invalid_argument`
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this DriveStep by value, for chaining
    DriveStep run_while(const Condition& condition, const Setlist& setlist) && {
        static_cast<DriveStep&>(*this).run_while(condition, setlist);
        return std::move(*this);
    }

private:
    friend class Setlist;
    friend struct Step;
    /// hold `hook` with this step's commands, and give back its handle.
    CommandHandle adopt_hook(detail::OwnedHook hook);
    explicit DriveStep(std::shared_ptr<void> path) : path_(std::move(path)) {}
    /// the commands, refusing a change once the step is part of an auto.
    detail::RunCommands& commands();

    // the path's author state, retained as a Setlist retains a Composer.
    std::shared_ptr<void> path_;
    detail::RunCommands commands_;
    bool locked_ = false;
};

/// the one factory for a `Setlist` step: a path run with its own commands, for
/// a group or a branch.
///
/// ```cpp
/// .deadline(tempo::Step::drive(to_station)
///               .at(1).run(Condition::progress(0.75), deploy_intake_.get()),
///           arm_.Stow())
/// ```
struct Step {
    /// a path run with commands of its own, for a group or a branch; the same commands
    /// `Setlist::drive(path)` takes, written after this.
    ///
    /// @param path the route the step drives; the step keeps it alive
    /// @return a new DriveStep with no commands yet
    static DriveStep drive(Composer& path);
    /// a path run with commands of its own, for a group or a branch; the same commands
    /// `Setlist::drive(path)` takes, written after this.
    ///
    /// @param path the route the step drives; the step keeps it alive
    /// @return a new DriveStep with no commands yet
    static DriveStep drive(Composer&& path);

    /// a drive from wherever the robot is to a target, for a group or a branch; the step
    /// `Setlist::to(...)` adds, with the same commands written after this. The target is a
    /// WPILib Pose2d or Translation2d, optionally followed by a Bias, or a function answering
    /// `std::optional` of either, read once as the step starts.
    ///
    /// ```cpp
    /// .deadline(tempo::Step::to(kStation).run(0.75, deploy_intake_.get()), arm_.Stow())
    /// ```
    ///
    /// @param args a WPILib Translation2d or Pose2d, or a function answering
    ///     `std::optional` of either, optionally followed by a Bias
    /// @return a new DriveStep that drives to the target
    /// @throws std::invalid_argument if a supplied function is empty
    template <class... Args>
        requires detail::AuthoredGeometry<Args...>
    static DriveStep to(Args&&... args) {
        return drive(Composer::startless().to(std::forward<Args>(args)...));
    }
    /// a drive from wherever the robot is to (x, y), with no heading required there.
    ///
    /// @param x the target's x, in meters
    /// @param y the target's y, in meters
    /// @return a new DriveStep that drives to the point
    static DriveStep to(double x, double y);
    /// a drive from wherever the robot is to (x, y), arriving facing `heading_rad`.
    ///
    /// @param x the target's x, in meters
    /// @param y the target's y, in meters
    /// @param heading_rad the heading to arrive facing, in radians
    /// @return a new DriveStep that drives to the pose
    static DriveStep to(double x, double y, double heading_rad);
    /// a drive from wherever the robot is to (x, y), with the curve shaped by `bias`.
    ///
    /// @param x the target's x, in meters
    /// @param y the target's y, in meters
    /// @param bias the direction the robot arrives from, and its reach
    /// @return a new DriveStep that drives to the point
    static DriveStep to(double x, double y, const Bias& bias);
    /// a drive from wherever the robot is to (x, y), arriving facing `heading_rad`, with the
    /// curve shaped by `bias`.
    ///
    /// @param x the target's x, in meters
    /// @param y the target's y, in meters
    /// @param heading_rad the heading to arrive facing, in radians
    /// @param bias the direction the robot arrives from, and its reach
    /// @return a new DriveStep that drives to the pose
    static DriveStep to(double x, double y, double heading_rad, const Bias& bias);
};

/// an autonomous routine: paths, commands and groups run in the order written,
/// compiled to a fresh command tree on every run.
///
/// ```cpp
/// tempo::Setlist::named("Ground Intake Variant")
///     .drive(to_reef_ir).run(0, 1, raise_to_l4_.get())
///     .then(scorer_.Score())
///     .drive(to_coral)
///         .run(0, 1, intake_run_.get())
///         .end_when([this] { return intake_.HasCoral(); })
///     .when([this] { return intake_.HasCoral(); }, std::move(score_kr))
///     .otherwise(std::move(try_the_station));
/// ```
///
/// `drive(path)` runs a path; the commands written after it belong to that run
/// alone, and merge with the path's own. `to(target)` drives one leg from wherever
/// the robot is to a target, and takes the same commands. `at(n)` scopes the commands after it
/// to the drive to one waypoint of the path. `then(...)` runs a command as the
/// next step, or another Setlist in place; a step that drives the drivetrain
/// has it for as long as it runs, and the next path connects from wherever the
/// robot then is. `wait(time)` waits, and `wait_until(check, time)` waits for a
/// check; a callable answering `bool` given to `then` or a group is refused
/// as the Setlist freezes, since a step runs once. Groups
/// take paths, commands, callables, Setlists, `Step::drive(path)` and `Step::to(target)`, as
/// lvalues or temporaries. `when(...)` checks once, when the auto reaches it,
/// and runs one side. There are no loops or states. `finally_do(action)` runs
/// however the Setlist ends.
///
/// `Setlist::named(name)` creates an auto and registers with `TempoAutos`.
/// `Setlist()` makes a reusable piece and never registers. A piece with no drive
/// runs as a hook of a route in place of a command:
///
/// ```cpp
/// tempo::Setlist shot;
/// shot.then([this] { ss_.SetGoal(Goal::kShoot); })
///     .wait_until([this] { return ss_.IsShooting(); })
///     .wait(1.5_s)
///     .then([this] { ss_.SetGoal(Goal::kIdle); })
///     .finally_do([this] { ss_.SetGoal(Goal::kIdle); });
/// path.to(kHub).run_after(shot).to(kNext).run(0.8, shot);
/// ```
///
/// The `&&` verbs return the
/// Setlist by value, so `auto&& list = tempo::Setlist::named("Two Piece").drive(path);`
/// holds a Setlist rather than a reference to a temporary. Mirrors Java
/// `com.tempo.wpi.Setlist`; `tempo::wpi::Setlist::command(setlist)` hands out
/// the WPILib command.
class Setlist : public Auto {
public:
    /// an empty routine named `name`; the name is the root command's name. The Setlist registers
    /// itself with `TempoAutos` under it, so it appears on `tempo::wpi::TempoAutos::chooser()`.
    /// Another auto under the same name with different content is refused, with `std::logic_error`,
    /// when the registry is next read before Tempo has seen the robot enabled; a robot loop, and
    /// every read after that, print the clash and leave the name with the first.
    ///
    /// @param name the auto's name, shown on the chooser; a blank name throws
    ///     `std::invalid_argument`
    /// @return the new, empty Setlist
    static Setlist named(std::string name);
    /// an empty routine with no name: a reusable piece, never registered as an
    /// auto. It runs as a step of another Setlist with `then(...)`, as a hook of
    /// a route when it does not drive (`.run_after(piece)`, `.run(0.8, piece)`),
    /// or on its own. Its root command is named "Setlist".
    Setlist();
    /// removes this Setlist from the `TempoAutos` registry.
    ~Setlist() override;
    /// not copyable; move a Setlist instead.
    Setlist(const Setlist&) = delete;
    /// not copyable; move a Setlist instead.
    Setlist& operator=(const Setlist&) = delete;
    /// takes over another Setlist's routine and its `TempoAutos` registration. Authoring on the
    /// moved-from Setlist throws `std::logic_error`.
    Setlist(Setlist&&) noexcept;
    /// takes over another Setlist's routine and its `TempoAutos` registration, dropping this one's.
    /// Authoring on the moved-from Setlist throws `std::logic_error`.
    ///
    /// @return this Setlist
    Setlist& operator=(Setlist&&) noexcept;

    /// drive `path`. The commands written after this, up to the next step, belong to this run
    /// alone: they merge with the path's own commands and never change the path.
    ///
    /// @param path the route to drive; the Setlist keeps it alive
    /// @return this Setlist, for chaining
    Setlist& drive(Composer& path) &;
    /// drive `path`. The commands written after this, up to the next step, belong to this run
    /// alone: they merge with the path's own commands and never change the path.
    ///
    /// @param path the route to drive; the Setlist keeps it alive
    /// @return this Setlist by value, for chaining
    Setlist drive(Composer& path) &&;
    /// drive `path`. The commands written after this, up to the next step, belong to this run
    /// alone: they merge with the path's own commands and never change the path.
    ///
    /// @param path the route to drive; the Setlist keeps it alive
    /// @return this Setlist, for chaining
    Setlist& drive(Composer&& path) &;
    /// drive `path`. The commands written after this, up to the next step, belong to this run
    /// alone: they merge with the path's own commands and never change the path.
    ///
    /// @param path the route to drive; the Setlist keeps it alive
    /// @return this Setlist by value, for chaining
    Setlist drive(Composer&& path) &&;

    /// drive from wherever the robot is to a target: one leg, planned from the robot's pose as
    /// the step starts, as `drive(Tempo::to(target))`. The target is a WPILib Pose2d, arriving
    /// facing its rotation, or a Translation2d with no heading required there; either may be
    /// followed by a Bias. A function answering `std::optional` of either is read once as the
    /// step starts, in the field frame, and never mirrors. The step takes the commands
    /// `drive(path)` takes, and `at(1)` is its one waypoint. A fixed target is authored for the
    /// blue alliance and mirrors like a Composer waypoint. The leg runs under the config's
    /// defaults; a path with its own limits, arrival or more waypoints is a Composer, driven
    /// with `drive(path)`.
    ///
    /// @param args a WPILib Translation2d or Pose2d, or a function answering
    ///     `std::optional` of either, optionally followed by a Bias
    /// @return this Setlist, for chaining
    /// @throws std::invalid_argument if a supplied function is empty
    template <class... Args>
        requires detail::AuthoredGeometry<Args...>
    Setlist& to(Args&&... args) & {
        return drive(Composer::startless().to(std::forward<Args>(args)...));
    }

    /// drive from wherever the robot is to a target: one leg, planned from the robot's pose as
    /// the step starts, as `drive(Tempo::to(target))`. The target is a WPILib Pose2d, arriving
    /// facing its rotation, or a Translation2d with no heading required there; either may be
    /// followed by a Bias. A function answering `std::optional` of either is read once as the
    /// step starts, in the field frame, and never mirrors. The step takes the commands
    /// `drive(path)` takes, and `at(1)` is its one waypoint. A fixed target is authored for the
    /// blue alliance and mirrors like a Composer waypoint. The leg runs under the config's
    /// defaults; a path with its own limits, arrival or more waypoints is a Composer, driven
    /// with `drive(path)`.
    ///
    /// @param args a WPILib Translation2d or Pose2d, or a function answering
    ///     `std::optional` of either, optionally followed by a Bias
    /// @return this Setlist by value, for chaining
    /// @throws std::invalid_argument if a supplied function is empty
    template <class... Args>
        requires detail::AuthoredGeometry<Args...>
    Setlist to(Args&&... args) && {
        static_cast<Setlist&>(*this).to(std::forward<Args>(args)...);
        return std::move(*this);
    }
    /// drive from wherever the robot is to (x, y), with no heading required there.
    ///
    /// @param x the target's x, in meters
    /// @param y the target's y, in meters
    /// @return this Setlist, for chaining
    Setlist& to(double x, double y) &;
    /// drive from wherever the robot is to (x, y) and arrive facing `heading_rad`.
    ///
    /// @param x the target's x, in meters
    /// @param y the target's y, in meters
    /// @param heading_rad the heading to arrive facing, in radians
    /// @return this Setlist, for chaining
    Setlist& to(double x, double y, double heading_rad) &;
    /// drive from wherever the robot is to (x, y), with the curve shaped by `bias`.
    ///
    /// @param x the target's x, in meters
    /// @param y the target's y, in meters
    /// @param bias the direction the robot arrives from, and its reach
    /// @return this Setlist, for chaining
    Setlist& to(double x, double y, const Bias& bias) &;
    /// drive from wherever the robot is to (x, y) and arrive facing `heading_rad`, with the
    /// curve shaped by `bias`.
    ///
    /// @param x the target's x, in meters
    /// @param y the target's y, in meters
    /// @param heading_rad the heading to arrive facing, in radians
    /// @param bias the direction the robot arrives from, and its reach
    /// @return this Setlist, for chaining
    Setlist& to(double x, double y, double heading_rad, const Bias& bias) &;
    /// drive from wherever the robot is to (x, y), with no heading required there.
    ///
    /// @param x the target's x, in meters
    /// @param y the target's y, in meters
    /// @return this Setlist by value, for chaining
    Setlist to(double x, double y) &&;
    /// drive from wherever the robot is to (x, y) and arrive facing `heading_rad`.
    ///
    /// @param x the target's x, in meters
    /// @param y the target's y, in meters
    /// @param heading_rad the heading to arrive facing, in radians
    /// @return this Setlist by value, for chaining
    Setlist to(double x, double y, double heading_rad) &&;
    /// drive from wherever the robot is to (x, y), with the curve shaped by `bias`.
    ///
    /// @param x the target's x, in meters
    /// @param y the target's y, in meters
    /// @param bias the direction the robot arrives from, and its reach
    /// @return this Setlist by value, for chaining
    Setlist to(double x, double y, const Bias& bias) &&;
    /// drive from wherever the robot is to (x, y) and arrive facing `heading_rad`, with the
    /// curve shaped by `bias`.
    ///
    /// @param x the target's x, in meters
    /// @param y the target's y, in meters
    /// @param heading_rad the heading to arrive facing, in radians
    /// @param bias the direction the robot arrives from, and its reach
    /// @return this Setlist by value, for chaining
    Setlist to(double x, double y, double heading_rad, const Bias& bias) &&;

    /// scope the commands after this to the drive to waypoint `n` of the path just driven, until
    /// the next `at` or the next step. Waypoints count from 1 as the path editor numbers them; the
    /// start is not one, so waypoint n is where the path's n-th drive ends.
    ///
    /// @param n waypoint number, from 1; less than 1 throws `std::invalid_argument`, and one the
    ///     path lacks fails the freeze
    /// @return this Setlist, for chaining
    Setlist& at(int n) &;
    /// scope the commands after this to the drive to waypoint `n` of the path just driven, until
    /// the next `at` or the next step. Waypoints count from 1 as the path editor numbers them; the
    /// start is not one, so waypoint n is where the path's n-th drive ends.
    ///
    /// @param n waypoint number, from 1; less than 1 throws `std::invalid_argument`, and one the
    ///     path lacks fails the freeze
    /// @return this Setlist by value, for chaining
    Setlist at(int n) &&;
    /// run `command` before the run and its connecting drive, and wait for it; after `at(n)`,
    /// before the drive to waypoint n starts.
    ///
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this Setlist, for chaining
    Setlist& run_before(CommandHandle command) &;
    /// run `command` before the run and its connecting drive, and wait for it; after `at(n)`,
    /// before the drive to waypoint n starts.
    ///
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    Setlist run_before(CommandHandle command) &&;
    /// run `command` once the robot has covered `fraction` of the run's path distance, across all
    /// its waypoints; after `at(n)`, of the drive to waypoint n. The connecting drive does not
    /// count. It runs until it finishes or the route ends. The trigger fires before its waypoint
    /// counts as reached; a drive that ends without arriving does not fire it.
    ///
    /// @param fraction fraction of the run's path distance (after `at(n)`, of the drive to waypoint
    ///     n), 0 to 1; outside that throws `std::invalid_argument`
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this Setlist, for chaining
    Setlist& run(double fraction, CommandHandle command) & {
        return run(Condition::progress(fraction), command);
    }
    /// run `command` once the robot has covered `fraction` of the run's path distance, across all
    /// its waypoints; after `at(n)`, of the drive to waypoint n. The connecting drive does not
    /// count. It runs until it finishes or the route ends. The trigger fires before its waypoint
    /// counts as reached; a drive that ends without arriving does not fire it.
    ///
    /// @param fraction fraction of the run's path distance (after `at(n)`, of the drive to waypoint
    ///     n), 0 to 1; outside that throws `std::invalid_argument`
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    Setlist run(double fraction, CommandHandle command) && {
        return std::move(*this).run(Condition::progress(fraction), command);
    }
    /// call `f` once at `fraction` of the path distance, as `run(fraction, command)` runs a
    /// command.
    ///
    /// @param fraction fraction of the run's path distance (after `at(n)`, of the drive to waypoint
    ///     n), 0 to 1; outside that throws `std::invalid_argument`
    /// @param f callable with no arguments, called once; a returned `bool` is dropped
    /// @return this Setlist, for chaining
    template <detail::NativeHookCallable F>
    Setlist& run(double fraction, F&& f) & {
        return run(Condition::progress(fraction), std::forward<F>(f));
    }
    /// call `f` once at `fraction` of the path distance, as `run(fraction, command)` runs a
    /// command.
    ///
    /// @param fraction fraction of the run's path distance (after `at(n)`, of the drive to waypoint
    ///     n), 0 to 1; outside that throws `std::invalid_argument`
    /// @param f callable with no arguments, called once; a returned `bool` is dropped
    /// @return this Setlist by value, for chaining
    template <detail::NativeHookCallable F>
    Setlist run(double fraction, F&& f) && {
        return std::move(*this).run(Condition::progress(fraction), std::forward<F>(f));
    }
    /// run `command` from `from` to `to` of the run's path distance (after `at(n)`, of the drive to
    /// waypoint n), and end it, interrupted, at `to` or when the drive ends first.
    ///
    /// @param from start of the window, a fraction of the run's path distance (after `at(n)`, of
    ///     the drive to waypoint n), 0 to 1
    /// @param to end of the window, a fraction of the run's path distance (after `at(n)`, of the
    ///     drive to waypoint n), from `from` to 1; a window outside 0 <= from <= to <= 1 throws
    ///     `std::invalid_argument`
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this Setlist, for chaining
    Setlist& run(double from, double to, CommandHandle command) &;
    /// run `command` from `from` to `to` of the run's path distance (after `at(n)`, of the drive to
    /// waypoint n), and end it, interrupted, at `to` or when the drive ends first.
    ///
    /// @param from start of the window, a fraction of the run's path distance (after `at(n)`, of
    ///     the drive to waypoint n), 0 to 1
    /// @param to end of the window, a fraction of the run's path distance (after `at(n)`, of the
    ///     drive to waypoint n), from `from` to 1; a window outside 0 <= from <= to <= 1 throws
    ///     `std::invalid_argument`
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    Setlist run(double from, double to, CommandHandle command) &&;
    /// run `command` once `when` holds while the run drives. Before any `at(n)`,
    /// `Condition::progress` and the states (`match_time`, `when`, `near`, `inside` and their
    /// combinations) apply; after `at(n)`, every condition `Composer::run` takes, on the drive to
    /// waypoint n.
    ///
    /// @param when the moment to run it; before `at(n)`, `Condition::progress` or a state
    ///     (`match_time`, `when`, `near`, `inside` or a combination); after `at(n)`, any condition
    ///     `Composer::run` takes. `Condition::always()` and a leg-only moment before `at(n)` throw
    ///     `std::invalid_argument`
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this Setlist, for chaining
    Setlist& run(const Condition& when, CommandHandle command) &;
    /// run `command` once `when` holds while the run drives. Before any `at(n)`,
    /// `Condition::progress` and the states (`match_time`, `when`, `near`, `inside` and their
    /// combinations) apply; after `at(n)`, every condition `Composer::run` takes, on the drive to
    /// waypoint n.
    ///
    /// @param when the moment to run it; before `at(n)`, `Condition::progress` or a state
    ///     (`match_time`, `when`, `near`, `inside` or a combination); after `at(n)`, any condition
    ///     `Composer::run` takes. `Condition::always()` and a leg-only moment before `at(n)` throw
    ///     `std::invalid_argument`
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    Setlist run(const Condition& when, CommandHandle command) &&;
    /// run `command` once the run has arrived, and wait for it; after `at(n)`, once the robot
    /// reaches waypoint n. Several run one after another in the order written. A run that gives up,
    /// or whose last leg fails (it gives up on its time, stalls, owes a required crossing or has
    /// no route), skips them. A last waypoint that is only missed, ended outside its tolerance,
    /// still runs them. `run_on_failure` covers both endings.
    ///
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this Setlist, for chaining
    Setlist& run_after(CommandHandle command) &;
    /// run `command` once the run has arrived, and wait for it; after `at(n)`, once the robot
    /// reaches waypoint n. Several run one after another in the order written. A run that gives up,
    /// or whose last leg fails (it gives up on its time, stalls, owes a required crossing or has
    /// no route), skips them. A last waypoint that is only missed, ended outside its tolerance,
    /// still runs them. `run_on_failure` covers both endings.
    ///
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    Setlist run_after(CommandHandle command) &&;
    /// end the run early once `check` is true; after `at(n)`, end the drive to waypoint n and let
    /// the path go on.
    ///
    /// @param check a `Condition::when` check; any other condition throws `std::invalid_argument`
    /// @return this Setlist, for chaining
    Setlist& end_when(const Condition& check) &;
    /// end the run early once `check` is true; after `at(n)`, end the drive to waypoint n and let
    /// the path go on.
    ///
    /// @param check a `Condition::when` check; any other condition throws `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    Setlist end_when(const Condition& check) &&;
    /// end the run early once `check` is true; after `at(n)`, end the drive to waypoint n and let
    /// the path go on.
    ///
    /// @param check polled while the drive runs; an empty function throws `std::invalid_argument`
    /// @return this Setlist, for chaining
    Setlist& end_when(std::function<bool()> check) &;
    /// end the run early once `check` is true; after `at(n)`, end the drive to waypoint n and let
    /// the path go on.
    ///
    /// @param check polled while the drive runs; an empty function throws `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    Setlist end_when(std::function<bool()> check) &&;
    /// end the run once it has driven for `seconds`, its connecting drive included; after `at(n)`,
    /// give up on waypoint n. Either way it counts as a failure.
    ///
    /// @param seconds time limit in seconds; must be finite and positive, else
    ///     `std::invalid_argument`
    /// @return this Setlist, for chaining
    Setlist& give_up_after(double seconds) &;
    /// end the run once it has driven for `seconds`, its connecting drive included; after `at(n)`,
    /// give up on waypoint n. Either way it counts as a failure.
    ///
    /// @param seconds time limit in seconds; must be finite and positive, else
    ///     `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    Setlist give_up_after(double seconds) &&;
    /// run `command` if any leg of the run fails or the run gives up; after `at(n)`, if the drive
    /// to waypoint n fails. It outlives the run.
    ///
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this Setlist, for chaining
    Setlist& run_on_failure(CommandHandle command) &;
    /// run `command` if any leg of the run fails or the run gives up; after `at(n)`, if the drive
    /// to waypoint n fails. It outlives the run.
    ///
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    Setlist run_on_failure(CommandHandle command) &&;
    /// before the run (or waypoint n's drive), call `f` once; or, when `f` returns `bool`, wait
    /// with the robot holding still until it returns true.
    ///
    /// @param f callable with no arguments: one returning void is called once, one returning `bool`
    ///     is a check the robot holds still for until it returns true
    /// @return this Setlist, for chaining
    template <detail::NativeHookCallable F>
    Setlist& run_before(F&& f) & {
        return run_before(adopt_hook(detail::native_once_or_wait(std::forward<F>(f))));
    }
    /// before the run (or waypoint n's drive), call `f` once; or, when `f` returns `bool`, wait
    /// with the robot holding still until it returns true.
    ///
    /// @param f callable with no arguments: one returning void is called once, one returning `bool`
    ///     is a check the robot holds still for until it returns true
    /// @return this Setlist by value, for chaining
    template <detail::NativeHookCallable F>
    Setlist run_before(F&& f) && {
        return std::move(*this).run_before(adopt_hook(detail::native_once_or_wait(std::forward<F>(f))));
    }
    /// call `f` once as the window from `from` to `to` starts.
    ///
    /// @param from start of the window, a fraction of the run's path distance (after `at(n)`, of
    ///     the drive to waypoint n), 0 to 1
    /// @param to end of the window, a fraction of the run's path distance (after `at(n)`, of the
    ///     drive to waypoint n), from `from` to 1; a window outside 0 <= from <= to <= 1 throws
    ///     `std::invalid_argument`
    /// @param f callable with no arguments, called once; a returned `bool` is dropped
    /// @return this Setlist, for chaining
    template <detail::NativeHookCallable F>
    Setlist& run(double from, double to, F&& f) & {
        return run(from, to, adopt_hook(detail::native_once(std::forward<F>(f))));
    }
    /// call `f` once as the window from `from` to `to` starts.
    ///
    /// @param from start of the window, a fraction of the run's path distance (after `at(n)`, of
    ///     the drive to waypoint n), 0 to 1
    /// @param to end of the window, a fraction of the run's path distance (after `at(n)`, of the
    ///     drive to waypoint n), from `from` to 1; a window outside 0 <= from <= to <= 1 throws
    ///     `std::invalid_argument`
    /// @param f callable with no arguments, called once; a returned `bool` is dropped
    /// @return this Setlist by value, for chaining
    template <detail::NativeHookCallable F>
    Setlist run(double from, double to, F&& f) && {
        return std::move(*this).run(from, to, adopt_hook(detail::native_once(std::forward<F>(f))));
    }
    /// call `on_start` as the window from `from` to `to` starts, with no end action: `on_end` is
    /// optional, written `nullptr` where Java passes null and Python leaves it out.
    ///
    /// @param from start of the window, a fraction of the run's path distance (after `at(n)`, of
    ///     the drive to waypoint n), 0 to 1
    /// @param to end of the window, a fraction of the run's path distance (after `at(n)`, of the
    ///     drive to waypoint n), from `from` to 1; a window outside 0 <= from <= to <= 1 throws
    ///     `std::invalid_argument`
    /// @param on_start called once as the window starts; returns void
    /// @return this Setlist, for chaining
    template <detail::NativeHookCallable Start>
    Setlist& run(double from, double to, Start&& on_start, std::nullptr_t) & {
        static_assert(std::is_void_v<detail::HookResult<Start>>,
                      "[Tempo] a window action returns void");
        return run(from, to, adopt_hook(detail::make_window(
            std::function<void()>(std::forward<Start>(on_start)), {},
            detail::kStatelessCallable<Start>)));
    }
    /// call `on_start` as the window from `from` to `to` starts, with no end action: `on_end` is
    /// optional, written `nullptr` where Java passes null and Python leaves it out.
    ///
    /// @param from start of the window, a fraction of the run's path distance (after `at(n)`, of
    ///     the drive to waypoint n), 0 to 1
    /// @param to end of the window, a fraction of the run's path distance (after `at(n)`, of the
    ///     drive to waypoint n), from `from` to 1; a window outside 0 <= from <= to <= 1 throws
    ///     `std::invalid_argument`
    /// @param on_start called once as the window starts; returns void
    /// @return this Setlist by value, for chaining
    template <detail::NativeHookCallable Start>
    Setlist run(double from, double to, Start&& on_start, std::nullptr_t) && {
        static_cast<Setlist&>(*this).run(from, to, std::forward<Start>(on_start), nullptr);
        return std::move(*this);
    }
    /// call `on_start` as the window from `from` to `to` starts and `on_end` as it ends.
    ///
    /// @param from start of the window, a fraction of the run's path distance (after `at(n)`, of
    ///     the drive to waypoint n), 0 to 1
    /// @param to end of the window, a fraction of the run's path distance (after `at(n)`, of the
    ///     drive to waypoint n), from `from` to 1; a window outside 0 <= from <= to <= 1 throws
    ///     `std::invalid_argument`
    /// @param on_start called once as the window starts
    /// @param on_end called once as the window ends, at `to` or when the drive ends first
    /// @return this Setlist, for chaining
    template <detail::NativeHookCallable Start, detail::NativeHookCallable End>
    Setlist& run(double from, double to, Start&& on_start, End&& on_end) & {
        return run(from, to, adopt_hook(detail::native_window(std::forward<Start>(on_start),
                                                std::forward<End>(on_end))));
    }
    /// call `on_start` as the window from `from` to `to` starts and `on_end` as it ends.
    ///
    /// @param from start of the window, a fraction of the run's path distance (after `at(n)`, of
    ///     the drive to waypoint n), 0 to 1
    /// @param to end of the window, a fraction of the run's path distance (after `at(n)`, of the
    ///     drive to waypoint n), from `from` to 1; a window outside 0 <= from <= to <= 1 throws
    ///     `std::invalid_argument`
    /// @param on_start called once as the window starts
    /// @param on_end called once as the window ends, at `to` or when the drive ends first
    /// @return this Setlist by value, for chaining
    template <detail::NativeHookCallable Start, detail::NativeHookCallable End>
    Setlist run(double from, double to, Start&& on_start, End&& on_end) && {
        return std::move(*this).run(from, to, adopt_hook(detail::native_window(
            std::forward<Start>(on_start), std::forward<End>(on_end))));
    }
    /// call `f` once when `when` holds during the run (or on waypoint n's drive).
    ///
    /// @param when the moment to run it; before `at(n)`, `Condition::progress` or a state
    ///     (`match_time`, `when`, `near`, `inside` or a combination); after `at(n)`, any condition
    ///     `Composer::run` takes. `Condition::always()` and a leg-only moment before `at(n)` throw
    ///     `std::invalid_argument`
    /// @param f callable with no arguments, called once; a returned `bool` is dropped
    /// @return this Setlist, for chaining
    template <detail::NativeHookCallable F>
    Setlist& run(const Condition& when, F&& f) & {
        return run(when, adopt_hook(detail::native_once(std::forward<F>(f))));
    }
    /// call `f` once when `when` holds during the run (or on waypoint n's drive).
    ///
    /// @param when the moment to run it; before `at(n)`, `Condition::progress` or a state
    ///     (`match_time`, `when`, `near`, `inside` or a combination); after `at(n)`, any condition
    ///     `Composer::run` takes. `Condition::always()` and a leg-only moment before `at(n)` throw
    ///     `std::invalid_argument`
    /// @param f callable with no arguments, called once; a returned `bool` is dropped
    /// @return this Setlist by value, for chaining
    template <detail::NativeHookCallable F>
    Setlist run(const Condition& when, F&& f) && {
        return std::move(*this).run(when, adopt_hook(detail::native_once(std::forward<F>(f))));
    }
    /// once the run (or waypoint n's drive) arrives, call `f` once; or, when `f` returns `bool`,
    /// wait with the robot holding still until it returns true.
    ///
    /// @param f callable with no arguments: one returning void is called once, one returning `bool`
    ///     is a check the robot holds still for until it returns true
    /// @return this Setlist, for chaining
    template <detail::NativeHookCallable F>
    Setlist& run_after(F&& f) & {
        return run_after(adopt_hook(detail::native_once_or_wait(std::forward<F>(f))));
    }
    /// once the run (or waypoint n's drive) arrives, call `f` once; or, when `f` returns `bool`,
    /// wait with the robot holding still until it returns true.
    ///
    /// @param f callable with no arguments: one returning void is called once, one returning `bool`
    ///     is a check the robot holds still for until it returns true
    /// @return this Setlist by value, for chaining
    template <detail::NativeHookCallable F>
    Setlist run_after(F&& f) && {
        return std::move(*this).run_after(adopt_hook(detail::native_once_or_wait(std::forward<F>(f))));
    }
    /// call `f` once if the run (or waypoint n's drive) fails.
    ///
    /// @param f callable with no arguments, called once; a returned `bool` is dropped
    /// @return this Setlist, for chaining
    template <detail::NativeHookCallable F>
    Setlist& run_on_failure(F&& f) & {
        return run_on_failure(adopt_hook(detail::native_once(std::forward<F>(f))));
    }
    /// call `f` once if the run (or waypoint n's drive) fails.
    ///
    /// @param f callable with no arguments, called once; a returned `bool` is dropped
    /// @return this Setlist by value, for chaining
    template <detail::NativeHookCallable F>
    Setlist run_on_failure(F&& f) && {
        return std::move(*this).run_on_failure(adopt_hook(detail::native_once(std::forward<F>(f))));
    }

    /// run `command` while `condition` holds, from the start of the run's drive until the run ends;
    /// after `at(n)`, from the start of the drive to waypoint n until the route ends. It starts
    /// each time the condition comes to hold and is interrupted each time it stops holding. The
    /// condition is a state: `Condition::near`, `inside`, `match_time`, `when` or a combination.
    ///
    /// @param condition a state: `Condition::near`, `inside`, `match_time`, `when` or a
    ///     combination; another condition throws `std::invalid_argument`
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this Setlist, for chaining
    Setlist& run_while(const Condition& condition, CommandHandle command) &;
    /// run `command` while `condition` holds, from the start of the run's drive until the run ends;
    /// after `at(n)`, from the start of the drive to waypoint n until the route ends. It starts
    /// each time the condition comes to hold and is interrupted each time it stops holding. The
    /// condition is a state: `Condition::near`, `inside`, `match_time`, `when` or a combination.
    ///
    /// @param condition a state: `Condition::near`, `inside`, `match_time`, `when` or a
    ///     combination; another condition throws `std::invalid_argument`
    /// @param command the command: a WPILib `Command*` (`cmd.get()`) or a `tempo::hooks` handle;
    ///     null throws `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    Setlist run_while(const Condition& condition, CommandHandle command) &&;
    /// call `on_start` each time `condition` comes to hold.
    ///
    /// @param condition a state: `Condition::near`, `inside`, `match_time`, `when` or a
    ///     combination; another condition throws `std::invalid_argument`
    /// @param on_start called each time the condition comes to hold; returns void
    /// @return this Setlist, for chaining
    template <detail::NativeHookCallable Start>
    Setlist& run_while(const Condition& condition, Start&& on_start) & {
        static_assert(std::is_void_v<detail::HookResult<Start>>,
                      "[Tempo] a run_while action returns void");
        return run_while(condition, adopt_hook(detail::make_window(
            std::function<void()>(std::forward<Start>(on_start)), {},
            detail::kStatelessCallable<Start>)));
    }
    /// call `on_start` each time `condition` comes to hold.
    ///
    /// @param condition a state: `Condition::near`, `inside`, `match_time`, `when` or a
    ///     combination; another condition throws `std::invalid_argument`
    /// @param on_start called each time the condition comes to hold; returns void
    /// @return this Setlist by value, for chaining
    template <detail::NativeHookCallable Start>
    Setlist run_while(const Condition& condition, Start&& on_start) && {
        static_cast<Setlist&>(*this).run_while(condition, std::forward<Start>(on_start));
        return std::move(*this);
    }
    /// call `on_start` each time `condition` comes to hold and `on_end` each time it stops holding,
    /// or the run ends while it holds.
    ///
    /// @param condition a state: `Condition::near`, `inside`, `match_time`, `when` or a
    ///     combination; another condition throws `std::invalid_argument`
    /// @param on_start called each time the condition comes to hold
    /// @param on_end called each time it stops holding, or the run ends while it holds
    /// @return this Setlist, for chaining
    template <detail::NativeHookCallable Start, detail::NativeHookCallable End>
    Setlist& run_while(const Condition& condition, Start&& on_start, End&& on_end) & {
        return run_while(condition, adopt_hook(detail::native_window(
            std::forward<Start>(on_start), std::forward<End>(on_end))));
    }
    /// call `on_start` each time `condition` comes to hold and `on_end` each time it stops holding,
    /// or the run ends while it holds.
    ///
    /// @param condition a state: `Condition::near`, `inside`, `match_time`, `when` or a
    ///     combination; another condition throws `std::invalid_argument`
    /// @param on_start called each time the condition comes to hold
    /// @param on_end called each time it stops holding, or the run ends while it holds
    /// @return this Setlist by value, for chaining
    template <detail::NativeHookCallable Start, detail::NativeHookCallable End>
    Setlist run_while(const Condition& condition, Start&& on_start, End&& on_end) && {
        static_cast<Setlist&>(*this).run_while(condition, std::forward<Start>(on_start),
                                               std::forward<End>(on_end));
        return std::move(*this);
    }
    /// run `setlist`'s steps in place as a hook of the run: before it drives, in order with its
    /// other `run_before` hooks; after `at(n)`, before the drive to waypoint n. The Setlist must
    /// not drive: one with a drive or a drivetrain command fails the freeze with
    /// `std::invalid_argument`.
    ///
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this Setlist, for chaining
    Setlist& run_before(const Setlist& setlist) & {
        return run_before(adopt_hook(detail::setlist_hook("runBefore", setlist)));
    }
    /// run `setlist`'s steps in place as a hook of the run: before it drives, in order with its
    /// other `run_before` hooks; after `at(n)`, before the drive to waypoint n. The Setlist must
    /// not drive: one with a drive or a drivetrain command fails the freeze with
    /// `std::invalid_argument`.
    ///
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    Setlist run_before(const Setlist& setlist) && {
        static_cast<Setlist&>(*this).run_before(setlist);
        return std::move(*this);
    }
    /// run `setlist`'s steps once the run has arrived, and wait for them, in order with its other
    /// `run_after` hooks; after `at(n)`, once the robot reaches waypoint n. The Setlist must not
    /// drive.
    ///
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this Setlist, for chaining
    Setlist& run_after(const Setlist& setlist) & {
        return run_after(adopt_hook(detail::setlist_hook("runAfter", setlist)));
    }
    /// run `setlist`'s steps once the run has arrived, and wait for them, in order with its other
    /// `run_after` hooks; after `at(n)`, once the robot reaches waypoint n. The Setlist must not
    /// drive.
    ///
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    Setlist run_after(const Setlist& setlist) && {
        static_cast<Setlist&>(*this).run_after(setlist);
        return std::move(*this);
    }
    /// run `setlist`'s steps at `fraction` of the path distance while the run keeps driving, as
    /// `run(fraction, command)`. The Setlist must not drive.
    ///
    /// @param fraction fraction of the run's path distance (after `at(n)`, of the drive to waypoint
    ///     n), 0 to 1; outside that throws `std::invalid_argument`
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this Setlist, for chaining
    Setlist& run(double fraction, const Setlist& setlist) & {
        return run(fraction, adopt_hook(detail::setlist_hook("run", setlist)));
    }
    /// run `setlist`'s steps at `fraction` of the path distance while the run keeps driving, as
    /// `run(fraction, command)`. The Setlist must not drive.
    ///
    /// @param fraction fraction of the run's path distance (after `at(n)`, of the drive to waypoint
    ///     n), 0 to 1; outside that throws `std::invalid_argument`
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    Setlist run(double fraction, const Setlist& setlist) && {
        static_cast<Setlist&>(*this).run(fraction, setlist);
        return std::move(*this);
    }
    /// run `setlist`'s steps over the window from `from` to `to`, as `run(from, to, command)`. The
    /// Setlist must not drive.
    ///
    /// @param from start of the window, a fraction of the run's path distance (after `at(n)`, of
    ///     the drive to waypoint n), 0 to 1
    /// @param to end of the window, a fraction of the run's path distance (after `at(n)`, of the
    ///     drive to waypoint n), from `from` to 1; a window outside 0 <= from <= to <= 1 throws
    ///     `std::invalid_argument`
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this Setlist, for chaining
    Setlist& run(double from, double to, const Setlist& setlist) & {
        return run(from, to, adopt_hook(detail::setlist_hook("run", setlist)));
    }
    /// run `setlist`'s steps over the window from `from` to `to`, as `run(from, to, command)`. The
    /// Setlist must not drive.
    ///
    /// @param from start of the window, a fraction of the run's path distance (after `at(n)`, of
    ///     the drive to waypoint n), 0 to 1
    /// @param to end of the window, a fraction of the run's path distance (after `at(n)`, of the
    ///     drive to waypoint n), from `from` to 1; a window outside 0 <= from <= to <= 1 throws
    ///     `std::invalid_argument`
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    Setlist run(double from, double to, const Setlist& setlist) && {
        static_cast<Setlist&>(*this).run(from, to, setlist);
        return std::move(*this);
    }
    /// run `setlist`'s steps once `when` holds while the run drives, as `run(when, command)`. The
    /// Setlist must not drive.
    ///
    /// @param when the moment to run it; before `at(n)`, `Condition::progress` or a state
    ///     (`match_time`, `when`, `near`, `inside` or a combination); after `at(n)`, any condition
    ///     `Composer::run` takes. `Condition::always()` and a leg-only moment before `at(n)` throw
    ///     `std::invalid_argument`
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this Setlist, for chaining
    Setlist& run(const Condition& when, const Setlist& setlist) & {
        return run(when, adopt_hook(detail::setlist_hook("run", setlist)));
    }
    /// run `setlist`'s steps once `when` holds while the run drives, as `run(when, command)`. The
    /// Setlist must not drive.
    ///
    /// @param when the moment to run it; before `at(n)`, `Condition::progress` or a state
    ///     (`match_time`, `when`, `near`, `inside` or a combination); after `at(n)`, any condition
    ///     `Composer::run` takes. `Condition::always()` and a leg-only moment before `at(n)` throw
    ///     `std::invalid_argument`
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    Setlist run(const Condition& when, const Setlist& setlist) && {
        static_cast<Setlist&>(*this).run(when, setlist);
        return std::move(*this);
    }
    /// run `setlist`'s steps each time `condition` comes to hold, and end them, interrupted, each
    /// time it stops holding. The Setlist must not drive.
    ///
    /// @param condition a state: `Condition::near`, `inside`, `match_time`, `when` or a
    ///     combination; another condition throws `std::invalid_argument`
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this Setlist, for chaining
    Setlist& run_while(const Condition& condition, const Setlist& setlist) & {
        return run_while(condition, adopt_hook(detail::setlist_hook("runWhile", setlist)));
    }
    /// run `setlist`'s steps each time `condition` comes to hold, and end them, interrupted, each
    /// time it stops holding. The Setlist must not drive.
    ///
    /// @param condition a state: `Condition::near`, `inside`, `match_time`, `when` or a
    ///     combination; another condition throws `std::invalid_argument`
    /// @param setlist a Setlist with no drive and no drivetrain command; one that drives fails the
    ///     freeze with `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    Setlist run_while(const Condition& condition, const Setlist& setlist) && {
        static_cast<Setlist&>(*this).run_while(condition, setlist);
        return std::move(*this);
    }

    /// wait until `check` returns true, as the next step. A check that never comes true holds the
    /// auto here; a timeout bounds the wait.
    ///
    /// @param check callable with no arguments returning `bool`, read every loop until it returns
    ///     true
    /// @return this Setlist, for chaining
    template <detail::NativeHookCallable F>
        requires std::same_as<detail::HookResult<F>, bool>
    Setlist& wait_until(F&& check) & {
        ensure_authorable();
        return append(make_node(detail::native_step(detail::make_until(
            std::function<bool()>(std::forward<F>(check)), detail::kStatelessCallable<F>))));
    }
    /// wait until `check` returns true, as the next step. A check that never comes true holds the
    /// auto here; a timeout bounds the wait.
    ///
    /// @param check callable with no arguments returning `bool`, read every loop until it returns
    ///     true
    /// @return this Setlist by value, for chaining
    template <detail::NativeHookCallable F>
        requires std::same_as<detail::HookResult<F>, bool>
    Setlist wait_until(F&& check) && {
        static_cast<Setlist&>(*this).wait_until(std::forward<F>(check));
        return std::move(*this);
    }
    /// wait until `check` returns true or `timeout` has passed, whichever comes first, as the next
    /// step. Running out of time is not a failure: the next step runs either way, and a
    /// `when(check, ...)` after it can branch on what happened.
    ///
    /// @param check callable with no arguments returning `bool`, read every loop until it returns
    ///     true
    /// @param timeout the longest wait: a WPILib time such as `units::second_t{2}` or a
    ///     `std::chrono` duration; one that is not finite and positive throws
    ///     `std::invalid_argument`
    /// @return this Setlist, for chaining
    template <detail::NativeHookCallable F, detail::SetlistTime Duration>
        requires std::same_as<detail::HookResult<F>, bool>
    Setlist& wait_until(F&& check, const Duration& timeout) & {
        ensure_authorable();
        return append(make_node(detail::native_step(detail::make_timed_until(
            std::function<bool()>(std::forward<F>(check)),
            detail::SetlistDuration<std::remove_cvref_t<Duration>>::seconds(timeout),
            detail::kStatelessCallable<F>))));
    }
    /// wait until `check` returns true or `timeout` has passed, whichever comes first, as the next
    /// step. Running out of time is not a failure: the next step runs either way, and a
    /// `when(check, ...)` after it can branch on what happened.
    ///
    /// @param check callable with no arguments returning `bool`, read every loop until it returns
    ///     true
    /// @param timeout the longest wait: a WPILib time such as `units::second_t{2}` or a
    ///     `std::chrono` duration; one that is not finite and positive throws
    ///     `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    template <detail::NativeHookCallable F, detail::SetlistTime Duration>
        requires std::same_as<detail::HookResult<F>, bool>
    Setlist wait_until(F&& check, const Duration& timeout) && {
        static_cast<Setlist&>(*this).wait_until(std::forward<F>(check), timeout);
        return std::move(*this);
    }

    /// call `action` once as this Setlist ends, however it ends: its steps finished, it was
    /// interrupted, or the auto holding it ended.
    ///
    /// Several run in the order written. As a hook of a route, it runs as the hook ends, which is
    /// at the latest when the route ends. It belongs to the whole Setlist, not to the step above
    /// it.
    ///
    /// @param action called once as the Setlist ends; an empty function throws
    ///     `std::invalid_argument`
    /// @return this Setlist, for chaining
    Setlist& finally_do(std::function<void()> action) &;
    /// call `action` once as this Setlist ends, however it ends: its steps finished, it was
    /// interrupted, or the auto holding it ended.
    ///
    /// @param action called once as the Setlist ends; an empty function throws
    ///     `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    Setlist finally_do(std::function<void()> action) &&;

    /// run `nested` in place as the next step, sharing this auto's clock and joins.
    ///
    /// The parent holds `nested`'s authoring state, so a Setlist passed with `std::move(nested)`
    /// keeps sharing it: steps added to `nested` afterwards, before either freezes, run in the
    /// parent too.
    ///
    /// @param nested the Setlist to run; nesting a Setlist inside itself throws `std::logic_error`
    ///     at the freeze
    /// @return this Setlist, for chaining
    Setlist& then(Setlist& nested) &;
    /// run `nested` in place as the next step, sharing this auto's clock and joins.
    ///
    /// @param nested the Setlist to run; nesting a Setlist inside itself throws `std::logic_error`
    ///     at the freeze
    /// @return this Setlist by value, for chaining
    Setlist then(Setlist& nested) &&;
    /// run `nested` in place as the next step, sharing this auto's clock and joins.
    ///
    /// The parent holds `nested`'s authoring state, so a Setlist passed with `std::move(nested)`
    /// keeps sharing it: steps added to `nested` afterwards, before either freezes, run in the
    /// parent too.
    ///
    /// @param nested the Setlist to run; nesting a Setlist inside itself throws `std::logic_error`
    ///     at the freeze
    /// @return this Setlist, for chaining
    Setlist& then(Setlist&& nested) &;
    /// run `nested` in place as the next step, sharing this auto's clock and joins.
    ///
    /// @param nested the Setlist to run; nesting a Setlist inside itself throws `std::logic_error`
    ///     at the freeze
    /// @return this Setlist by value, for chaining
    Setlist then(Setlist&& nested) &&;
    /// run a command as the next step, or call a callable once; the auto waits for it.
    ///
    /// A callable that returns `bool` is a check, refused as the Setlist freezes with a message
    /// pointing to `wait_until`. A command that requires the drivetrain drives it for as long as it
    /// runs, and the next path starts from the robot's live pose, driving to its start first when
    /// the robot is not there. Groups and branches take a callable member the same way.
    ///
    /// @param command a WPILib `CommandPtr`, moved in, or a callable with no arguments called once;
    ///     a null or moved-from command throws `std::invalid_argument`, and a callable returning
    ///     `bool` is refused as the Setlist freezes
    /// @return this Setlist, for chaining
    template <detail::AdapterSetlistStep Command>
    Setlist& then(Command&& command) & {
        if (detail::step_missing(command)) refuse_missing_run();
        ensure_authorable();
        return append(make_node(std::forward<Command>(command)));
    }
    /// run a command as the next step, or call a callable once; the auto waits for it.
    ///
    /// @param command a WPILib `CommandPtr`, moved in, or a callable with no arguments called once;
    ///     a null or moved-from command throws `std::invalid_argument`, and a callable returning
    ///     `bool` is refused as the Setlist freezes
    /// @return this Setlist by value, for chaining
    template <detail::AdapterSetlistStep Command>
    Setlist then(Command&& command) && {
        static_cast<Setlist&>(*this).then(std::forward<Command>(command));
        return std::move(*this);
    }
    /// wait for `duration` as the next step.
    ///
    /// @param duration a WPILib time such as `units::second_t{0.5}` or `500_ms`, or a `std::chrono`
    ///     duration; a negative or non-finite one throws `std::invalid_argument`
    /// @return this Setlist, for chaining
    template <detail::SetlistTime Duration>
    Setlist& wait(const Duration& duration) & {
        return wait_for(detail::SetlistDuration<Duration>::seconds(duration));
    }
    /// wait for `duration` as the next step.
    ///
    /// @param duration a WPILib time such as `units::second_t{0.5}` or `500_ms`, or a `std::chrono`
    ///     duration; a negative or non-finite one throws `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    template <detail::SetlistTime Duration>
    Setlist wait(const Duration& duration) && {
        static_cast<Setlist&>(*this).wait(duration);
        return std::move(*this);
    }
    /// a bare number names no unit, so it does not compile; pass a time such as
    /// `units::second_t{0.5}` or `500_ms`.
    ///
    /// @return nothing: the call does not compile
    template <typename Number>
        requires std::is_arithmetic_v<Number>
    Setlist& wait(Number) & {
#if TEMPO_WPILIB_YEAR >= 2027
        static_assert(detail::kRefused<Number>,
                      "`Setlist::wait` takes a time: `wpi::units::second_t{0.5}` or `500_ms`");
#else
        static_assert(detail::kRefused<Number>,
                      "`Setlist::wait` takes a time: `units::second_t{0.5}` or `500_ms`");
#endif
        return *this;
    }
    /// a bare number names no unit, so it does not compile; pass a time such as
    /// `units::second_t{0.5}` or `500_ms`.
    ///
    /// @param number a plain number, refused at compile time
    /// @return nothing: the call does not compile
    template <typename Number>
        requires std::is_arithmetic_v<Number>
    Setlist wait(Number number) && {
        static_cast<Setlist&>(*this).wait(number);
        return std::move(*this);
    }

    /// run the steps one after another, as the next step.
    ///
    /// A null command among them throws `std::invalid_argument`, as it does in every group and
    /// branch. A `DriveStep` passed as an lvalue is locked once the group takes it.
    ///
    /// @param steps two or more steps, each a Composer path, a Setlist, a `Step::drive(path)` step,
    ///     a WPILib `CommandPtr` (moved in) or a callable called once; a null or moved-from command
    ///     throws `std::invalid_argument`
    /// @return this Setlist, for chaining
    template <detail::SetlistStep... Steps>
        requires(sizeof...(Steps) >= 2)
    Setlist& sequence(Steps&&... steps) & {
        return take_group(NodeKind::Sequence, std::forward<Steps>(steps)...);
    }
    /// run the steps one after another, as the next step.
    ///
    /// @param steps two or more steps, each a Composer path, a Setlist, a `Step::drive(path)` step,
    ///     a WPILib `CommandPtr` (moved in) or a callable called once; a null or moved-from command
    ///     throws `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    template <detail::SetlistStep... Steps>
        requires(sizeof...(Steps) >= 2)
    Setlist sequence(Steps&&... steps) && {
        static_cast<Setlist&>(*this).sequence(std::forward<Steps>(steps)...);
        return std::move(*this);
    }
    /// run the steps at the same time, as the next step; the group ends when every step has ended.
    ///
    /// @param steps two or more steps, each a Composer path, a Setlist, a `Step::drive(path)` step,
    ///     a WPILib `CommandPtr` (moved in) or a callable called once; a null or moved-from command
    ///     throws `std::invalid_argument`
    /// @return this Setlist, for chaining
    template <detail::SetlistStep... Steps>
        requires(sizeof...(Steps) >= 2)
    Setlist& parallel(Steps&&... steps) & {
        return take_group(NodeKind::Parallel, std::forward<Steps>(steps)...);
    }
    /// run the steps at the same time, as the next step; the group ends when every step has ended.
    ///
    /// @param steps two or more steps, each a Composer path, a Setlist, a `Step::drive(path)` step,
    ///     a WPILib `CommandPtr` (moved in) or a callable called once; a null or moved-from command
    ///     throws `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    template <detail::SetlistStep... Steps>
        requires(sizeof...(Steps) >= 2)
    Setlist parallel(Steps&&... steps) && {
        static_cast<Setlist&>(*this).parallel(std::forward<Steps>(steps)...);
        return std::move(*this);
    }
    /// run the steps at the same time, as the next step; the group ends when the first step ends.
    ///
    /// @param steps two or more steps, each a Composer path, a Setlist, a `Step::drive(path)` step,
    ///     a WPILib `CommandPtr` (moved in) or a callable called once; a null or moved-from command
    ///     throws `std::invalid_argument`
    /// @return this Setlist, for chaining
    template <detail::SetlistStep... Steps>
        requires(sizeof...(Steps) >= 2)
    Setlist& race(Steps&&... steps) & {
        return take_group(NodeKind::Race, std::forward<Steps>(steps)...);
    }
    /// run the steps at the same time, as the next step; the group ends when the first step ends.
    ///
    /// @param steps two or more steps, each a Composer path, a Setlist, a `Step::drive(path)` step,
    ///     a WPILib `CommandPtr` (moved in) or a callable called once; a null or moved-from command
    ///     throws `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    template <detail::SetlistStep... Steps>
        requires(sizeof...(Steps) >= 2)
    Setlist race(Steps&&... steps) && {
        static_cast<Setlist&>(*this).race(std::forward<Steps>(steps)...);
        return std::move(*this);
    }
    /// run the steps at the same time, as the next step; the group ends when `leader` ends,
    /// interrupting the others.
    ///
    /// @param leader the step whose end ends the group: a Composer path, a Setlist, a
    ///     `Step::drive(path)` step, a WPILib `CommandPtr` (moved in) or a callable called once; a
    ///     null or moved-from command throws `std::invalid_argument`
    /// @param companions one or more steps that run beside it and are interrupted when it ends
    /// @return this Setlist, for chaining
    template <detail::SetlistStep Leader, detail::SetlistStep... Companions>
        requires(sizeof...(Companions) >= 1)
    Setlist& deadline(Leader&& leader, Companions&&... companions) & {
        return take_group(NodeKind::Deadline, std::forward<Leader>(leader),
                          std::forward<Companions>(companions)...);
    }
    /// run the steps at the same time, as the next step; the group ends when `leader` ends,
    /// interrupting the others.
    ///
    /// @param leader the step whose end ends the group: a Composer path, a Setlist, a
    ///     `Step::drive(path)` step, a WPILib `CommandPtr` (moved in) or a callable called once; a
    ///     null or moved-from command throws `std::invalid_argument`
    /// @param companions one or more steps that run beside it and are interrupted when it ends
    /// @return this Setlist by value, for chaining
    template <detail::SetlistStep Leader, detail::SetlistStep... Companions>
        requires(sizeof...(Companions) >= 1)
    Setlist deadline(Leader&& leader, Companions&&... companions) && {
        static_cast<Setlist&>(*this).deadline(
            std::forward<Leader>(leader), std::forward<Companions>(companions)...);
        return std::move(*this);
    }

    /// run `step` if `check` is true when the auto reaches it; follow with `otherwise(...)` for
    /// what runs when it is false. The check is made once.
    ///
    /// @param check called once, as the auto reaches the branch; an empty function throws
    ///     `std::invalid_argument`
    /// @param step what runs when the check is true: a Composer path, a Setlist, a
    ///     `Step::drive(path)` step, a WPILib `CommandPtr` (moved in) or a callable called once; a
    ///     null or moved-from command throws `std::invalid_argument`
    /// @return this Setlist, for chaining
    template <detail::SetlistStep Member>
    Setlist& when(std::function<bool()> check, Member&& step) & {
        require_check(check);
        require_step(step);
        ensure_authorable();
        append_when(std::move(check), std::nullopt, make_node(std::forward<Member>(step)));
        lock_taken<Member>(step);
        return *this;
    }
    /// run `step` if `check` is true when the auto reaches it; follow with `otherwise(...)` for
    /// what runs when it is false. The check is made once.
    ///
    /// @param check called once, as the auto reaches the branch; an empty function throws
    ///     `std::invalid_argument`
    /// @param step what runs when the check is true: a Composer path, a Setlist, a
    ///     `Step::drive(path)` step, a WPILib `CommandPtr` (moved in) or a callable called once; a
    ///     null or moved-from command throws `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    template <detail::SetlistStep Member>
    Setlist when(std::function<bool()> check, Member&& step) && {
        static_cast<Setlist&>(*this).when(std::move(check), std::forward<Member>(step));
        return std::move(*this);
    }
    /// run `step` if `check` holds when the auto reaches it: `Condition::match_time(t)` (the auto
    /// clock has reached t) or `Condition::when(predicate)`.
    ///
    /// Other conditions, combinations among them, are tested by a route and are refused; a check
    /// written as one `when` combines what it needs.
    ///
    /// @param check `Condition::match_time` or `Condition::when`; any other condition is measured
    ///     along a path and throws `std::invalid_argument`
    /// @param step what runs when the check is true: a Composer path, a Setlist, a
    ///     `Step::drive(path)` step, a WPILib `CommandPtr` (moved in) or a callable called once; a
    ///     null or moved-from command throws `std::invalid_argument`
    /// @return this Setlist, for chaining
    template <detail::SetlistStep Member>
    Setlist& when(const Condition& check, Member&& step) & {
        // the condition, then the step, then the frozen state, as Java orders them.
        auto [predicate, match_time_s] = branch_check(check);
        require_step(step);
        ensure_authorable();
        append_when(std::move(predicate), match_time_s, make_node(std::forward<Member>(step)));
        lock_taken<Member>(step);
        return *this;
    }
    /// run `step` if `check` holds when the auto reaches it: `Condition::match_time(t)` (the auto
    /// clock has reached t) or `Condition::when(predicate)`.
    ///
    /// @param check `Condition::match_time` or `Condition::when`; any other condition is measured
    ///     along a path and throws `std::invalid_argument`
    /// @param step what runs when the check is true: a Composer path, a Setlist, a
    ///     `Step::drive(path)` step, a WPILib `CommandPtr` (moved in) or a callable called once; a
    ///     null or moved-from command throws `std::invalid_argument`
    /// @return this Setlist by value, for chaining
    template <detail::SetlistStep Member>
    Setlist when(const Condition& check, Member&& step) && {
        static_cast<Setlist&>(*this).when(check, std::forward<Member>(step));
        return std::move(*this);
    }
    /// run `step` when the `when(...)` just written found its check false.
    ///
    /// @param step what runs when the check is false: a Composer path, a Setlist, a
    ///     `Step::drive(path)` step, a WPILib `CommandPtr` (moved in) or a callable called once; a
    ///     null or moved-from command throws `std::invalid_argument`; written anywhere but directly
    ///     after `when(...)` it throws `std::logic_error`
    /// @return this Setlist, for chaining
    template <detail::SetlistStep Member>
    Setlist& otherwise(Member&& step) & {
        ensure_authorable();
        require_open_when();
        require_step(step);
        complete_when(make_node(std::forward<Member>(step)));
        lock_taken<Member>(step);
        return *this;
    }
    /// run `step` when the `when(...)` just written found its check false.
    ///
    /// @param step what runs when the check is false: a Composer path, a Setlist, a
    ///     `Step::drive(path)` step, a WPILib `CommandPtr` (moved in) or a callable called once; a
    ///     null or moved-from command throws `std::invalid_argument`; written anywhere but directly
    ///     after `when(...)` it throws `std::logic_error`
    /// @return this Setlist by value, for chaining
    template <detail::SetlistStep Member>
    Setlist otherwise(Member&& step) && {
        static_cast<Setlist&>(*this).otherwise(std::forward<Member>(step));
        return std::move(*this);
    }

    /// schedule this auto's root, which compiles a fresh tree as it starts. One already scheduled
    /// is cancelled and scheduled again. Needs `tempo::wpi::configure(...)` first; without it, throws
    /// `std::logic_error`.
    void schedule() override;
    /// start this auto; see `Auto`.
    void start() override;
    /// whether the latest run, from `start()` or `schedule()`, has ended; see `Auto`.
    ///
    /// @return true once that run has finished, been cancelled or stopped; false before the first
    ///     run and while it runs
    bool is_finished() const override;
    /// end the latest run and cancel the command `schedule()` scheduled; see `Auto`.
    void cancel() override;
    /// build ahead of the next `start()`; see `Auto`.
    void warmup() override;
    /// whether this Setlist's root, as `schedule()` schedules it, is on the command scheduler now.
    /// Once the Setlist has frozen, it throws `std::logic_error` when
    /// `tempo::wpi::configure(...)` was never called.
    ///
    /// @return true while that root is scheduled; false before the Setlist first freezes
    bool is_scheduled() const;

private:
    /// what `start()` runs, made on first use.
    std::optional<detail::Pose2d> start_pose_value() const override;
    std::optional<detail::Pose2d> end_pose_value() const override;
    std::shared_ptr<detail::DirectAuto> direct_auto();
    friend class detail::SetlistAccess;
    friend class detail::FreezeTransaction;
    friend detail::OwnedHook detail::setlist_hook(const char* hook, const Setlist& setlist);
    struct AuthorState;
    /// hold `hook` with the commands of the drive just written, and give back
    /// its handle; throws as a run command does when no drive was written.
    CommandHandle adopt_hook(detail::OwnedHook hook);
    enum class NodeKind { Composer, Opaque, Nested, Wait, Sequence, Parallel, Race, Deadline, When };

    struct
    Metadata {
    private:
        friend class Setlist;
        friend class detail::SetlistAccess;
        std::optional<std::vector<const void*>> requirements;
        std::vector<const void*> identities;
        // the step or hook inside this subtree that holds each requirement,
        // first holder first.
        std::vector<std::pair<const void*, std::string>> owners;
        bool route_bearing = false;
        bool runs_when_disabled = true;
        detail::InterruptionBehavior interruption = detail::InterruptionBehavior::CancelSelf;
    };

private:

    struct
    Node {
    private:
        friend class Setlist;
        friend class detail::SetlistAccess;
        NodeKind kind = NodeKind::Sequence;
        // a group's members in order; a branch's side for a true check, then
        // its side for a false one when it has one.
        std::vector<std::shared_ptr<const Node>> children;
        std::shared_ptr<const void> composer;
        std::shared_ptr<void> participant_owner;
        // Owns the nested Setlist's definition: a `run(nested)` reference
        // must survive the source object's destruction. This is the Java
        // wrapper's strong reference, in shared_ptr form; nothing else holds
        // the nested definition alive.
        std::shared_ptr<void> nested_owner;
        detail::OpaqueRunnable opaque;
        double wait_seconds = 0.0;
        // a path run's own commands.
        std::shared_ptr<const detail::RunCommands> run;
        // a branch's check: the predicate, or the auto clock reaching
        // `check_match_time_s` when the predicate is empty.
        std::function<bool()> check_predicate;
        double check_match_time_s = 0.0;
        Metadata metadata;
        // a nested Setlist's finally_do actions, run as its steps end.
        std::vector<std::function<void()>> finally_actions;
    };

private:

    class Definition final {
        friend class Setlist;
        friend class detail::SetlistAccess;
        Definition() = default;
        std::string name_;
        std::shared_ptr<const Node> root_;
        Metadata metadata_;
        // the routes that may be the first of their run to start.
        std::vector<const Node*> first_candidates_;
        // the finally_do actions, run in order however a run ends.
        std::vector<std::function<void()>> finally_;
    };

private:

    explicit Setlist(std::shared_ptr<AuthorState> state);
    /// a routine that registers as an auto only when `declared`.
    Setlist(std::string name, bool declared);
    void ensure_authorable() const;
    Setlist& append(std::shared_ptr<const Node> node);
    Setlist& append_group(NodeKind kind, std::vector<std::shared_ptr<const Node>> nodes);
    Setlist& append_when(std::function<bool()> predicate, std::optional<double> match_time_s,
                         std::shared_ptr<const Node> step);
    Setlist& complete_when(std::shared_ptr<const Node> otherwise);
    void require_open_when() const;
    /// the commands of the drive just written; throws when another step follows it.
    detail::RunCommands& run_commands();
    /// the predicate or match time a branch checks, refusing any other condition.
    static std::pair<std::function<bool()>, std::optional<double>> branch_check(
        const Condition& check);
    /// refuse a branch check that is empty.
    static void require_check(const std::function<bool()>& check);
    /// refuse a group or branch member that holds nothing to run.
    template <typename Member>
    static void require_step(const Member& step) {
        if (detail::step_missing(step)) refuse_missing_step();
    }
    [[noreturn]] static void refuse_missing_step();
    [[noreturn]] static void refuse_missing_run();
    /// append a wait of `seconds`, refusing one that is negative or not finite.
    Setlist& wait_for(double seconds);
    /// lock a step a verb has taken as an lvalue, once the verb has succeeded.
    template <typename Member>
    static void lock_taken(std::remove_reference_t<Member>& step) {
        if constexpr (std::is_lvalue_reference_v<Member> &&
                      std::is_same_v<std::remove_cvref_t<Member>, DriveStep>) {
            step.locked_ = true;
        }
    }
    static std::shared_ptr<const Node> make_node(Composer& composer);
    static std::shared_ptr<const Node> make_node(Composer&& composer);
    static std::shared_ptr<const Node> make_node(Setlist& setlist);
    static std::shared_ptr<const Node> make_node(Setlist&& setlist);
    /// a step taken as it stands; the verb locks an lvalue once it succeeds.
    static std::shared_ptr<const Node> make_node(const DriveStep& step);
    static std::shared_ptr<const Node> make_node(detail::OpaqueRunnable opaque);
    template <detail::AdapterSetlistStep Member>
    static std::shared_ptr<const Node> make_node(Member&& step) {
        return make_node(detail::SetlistStepAdapter<std::remove_cvref_t<Member>>::convert(
            std::forward<Member>(step)));
    }
    template <detail::SetlistStep... Steps>
    static std::vector<std::shared_ptr<const Node>> make_nodes(Steps&&... steps) {
        std::vector<std::shared_ptr<const Node>> result;
        result.reserve(sizeof...(Steps));
        (result.push_back(make_node(std::forward<Steps>(steps))), ...);
        return result;
    }
    /// a group of `kind` over `steps`, a deadline's leader first: each member is checked,
    /// then the Setlist, and the steps an lvalue passed are locked once the group is in.
    template <detail::SetlistStep... Steps>
    Setlist& take_group(NodeKind kind, Steps&&... steps) {
        (require_step(steps), ...);
        ensure_authorable();
        append_group(kind, make_nodes(std::forward<Steps>(steps)...));
        (lock_taken<Steps>(steps), ...);
        return *this;
    }

    std::shared_ptr<AuthorState> state_;
    std::shared_ptr<const Definition> freeze();
    static std::shared_ptr<const Definition> prepare(
        const std::shared_ptr<AuthorState>& state, detail::FreezeTransaction& transaction);
};

}  // namespace tempo
