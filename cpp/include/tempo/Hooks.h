#pragma once

#include <chrono>
#include <concepts>
#include <cstddef>
#include <functional>
#include <memory>
#include <type_traits>
#include <utility>

namespace tempo {

/// a command the core runs as part of a route, without knowing its type. The
/// WPILib adapter stores `wpilib::commands::Command*` here; a native hook made
/// by `tempo::hooks` is one too.
using CommandHandle = void*;

/// hooks for code that sets states with plain functions instead of commands.
/// Every hook method also takes a callable directly, so these factories are
/// needed only to give one hook an identity: the handle a factory returns can
/// be passed to several hook methods and bound with `Tempo::commands().bind(...)`,
/// so footprint inference finds its effect. A native hook requires no subsystem.
/// Each handle these factories return lives for the rest of the program; a
/// callable passed straight to a hook method lives as long as the route, run
/// or step it was written on.
///
/// ```cpp
/// const tempo::CommandHandle deploy = tempo::hooks::once([this] { arm_.Deploy(); });
/// tempo::Tempo::commands().bind("deploy", deploy, CommandEffect::set("arm"));
/// path.to(4.0, 2.0).run_before(deploy);
/// ```
namespace hooks {

/// do `action` once, the moment the hook starts.
///
/// @param action called once as the hook starts; an empty function throws
///     `std::invalid_argument`
/// @return a hook handle that lives for the rest of the program
CommandHandle once(std::function<void()> action);
/// wait until `condition` returns true. On `run_before` and `run_after` the
/// robot holds still while it waits.
///
/// @param condition read every loop until it returns true; an empty function
///     throws `std::invalid_argument`
/// @return a hook handle that lives for the rest of the program
CommandHandle until(std::function<bool()> condition);
/// call `on_start` when the hook starts and `on_end`, when given, when it
/// ends: when its route or run ends, or something that needs the same hook
/// takes over.
///
/// @param on_start called once as the hook starts; an empty function throws
///     `std::invalid_argument`
/// @param on_end called once as the hook ends; defaults to no end action
/// @return a hook handle that lives for the rest of the program
CommandHandle window(std::function<void()> on_start, std::function<void()> on_end = {});

}  // namespace hooks

namespace detail {

/// a native hook and what keeps it alive: an authoring call holds `owner` in the
/// route, run or step the hook belongs to, so the hook is freed with it.
struct OwnedHook {
    CommandHandle handle = nullptr;
    std::shared_ptr<const void> owner;
};

/// a do-once hook, held by the result alone. `by_type` says its callable is a
/// captureless lambda, which two autos may share by type; any other callable
/// is told apart by the hook itself when two autos are compared.
OwnedHook make_once(std::function<void()> action, bool by_type = false);
/// a wait hook, held by the result alone.
OwnedHook make_until(std::function<bool()> condition, bool by_type = false);
/// a wait hook that also finishes once `timeout_s` seconds have passed on the
/// auto's clock since it started, whichever comes first; held by the result
/// alone. A timeout that is not finite and positive throws
/// `std::invalid_argument`.
OwnedHook make_timed_until(std::function<bool()> condition, double timeout_s,
                           bool by_type = false);
/// a start and end hook, held by the result alone.
OwnedHook make_window(std::function<void()> on_start, std::function<void()> on_end,
                      bool by_type = false);

/// how a wait reads a time as seconds. The primary template reads none. A
/// `std::chrono::duration` reads here, so the WPILib-free core can wait;
/// `tempo/wpi/Setlist.h` specializes it for every WPILib time unit, so
/// `wait(units::second_t{0.5})` and `wait(500_ms)` both compile there.
template <typename T>
struct SetlistDuration {};

template <typename Rep, typename Period>
struct SetlistDuration<std::chrono::duration<Rep, Period>> {
    static double seconds(const std::chrono::duration<Rep, Period>& time) {
        return std::chrono::duration<double>(time).count();
    }
};

/// false for every `T`, so a `static_assert` on it fires only when its
/// template is used.
template <typename T>
inline constexpr bool kRefused = false;

/// a time a wait takes: one `SetlistDuration` reads as seconds.
template <typename T>
concept SetlistTime = requires(const T& time) {
    { SetlistDuration<std::remove_cvref_t<T>>::seconds(time) } -> std::convertible_to<double>;
};

/// whether a callable of type `F` is a captureless lambda: a class with no
/// state, so every one of its type does the same thing. A function pointer, a
/// bind or a capturing lambda is not.
template <typename F>
inline constexpr bool kStatelessCallable =
    std::is_class_v<std::remove_cvref_t<F>> && std::is_empty_v<std::remove_cvref_t<F>>;

/// a callable a hook method takes in place of a command: anything that can be
/// called with no arguments and is not itself a command handle. The handle is
/// matched by type, not by conversion: MSVC converts a captureless lambda to
/// `void*` through its function pointer, so a conversion test there refuses
/// every `[] {}` and sends a one-argument hook to the `CommandHandle` overload.
template <typename F>
concept NativeHookCallable =
    std::invocable<std::remove_reference_t<F>&> &&
    !std::is_same_v<std::remove_cvref_t<F>, CommandHandle> &&
    !std::is_same_v<std::remove_cvref_t<F>, std::nullptr_t>;

/// a callable that answers true or false: on `run_before` and `run_after` it
/// is a wait.
template <typename F>
concept NativeWaitCallable =
    NativeHookCallable<F> &&
    std::same_as<std::invoke_result_t<std::remove_reference_t<F>&>, bool>;

/// the result of calling `F`.
template <typename F>
using HookResult = std::invoke_result_t<std::remove_reference_t<F>&>;

/// whether a hook callable's result is one a hook can use: nothing, for an
/// action, or a bool, for a check. A callable that makes a command would run
/// only to make it, so it is refused at compile time.
template <typename F>
inline constexpr bool kHookResultUsable =
    std::is_void_v<HookResult<F>> || std::is_same_v<HookResult<F>, bool>;

/// `f` as a do-once hook.
template <NativeHookCallable F>
OwnedHook native_once(F&& f) {
    static_assert(kHookResultUsable<F>,
                  "[Tempo] a hook callable returns void (run once) or bool (wait until true); to run a "
                  "command, pass the command itself");
    return make_once(std::function<void()>(std::forward<F>(f)), kStatelessCallable<F>);
}

/// `f` as `run_before` and `run_after` read it: a wait when it answers true or
/// false, else a do-once hook.
template <NativeHookCallable F>
OwnedHook native_once_or_wait(F&& f) {
    static_assert(kHookResultUsable<F>,
                  "[Tempo] a hook callable returns void (run once) or bool (wait until true); to run a "
                  "command, pass the command itself");
    if constexpr (NativeWaitCallable<F>) {
        return make_until(std::function<bool()>(std::forward<F>(f)), kStatelessCallable<F>);
    } else {
        return native_once(std::forward<F>(f));
    }
}

/// `on_start` and `on_end` as a window hook.
template <NativeHookCallable Start, NativeHookCallable End>
OwnedHook native_window(Start&& on_start, End&& on_end) {
    static_assert(kHookResultUsable<Start> && kHookResultUsable<End>,
                  "[Tempo] a hook callable returns void (run once) or bool (wait until true); to run a "
                  "command, pass the command itself");
    return make_window(std::function<void()>(std::forward<Start>(on_start)),
                       std::function<void()>(std::forward<End>(on_end)),
                       kStatelessCallable<Start> && kStatelessCallable<End>);
}

}  // namespace detail

namespace hooks {

/// do `action` once, the moment the hook starts; a callable that returns a
/// command does not compile.
///
/// @param action callable with no arguments, called once as the hook starts;
///     it returns void, or a `bool` that is dropped
/// @return a hook handle that lives for the rest of the program
template <detail::NativeHookCallable F>
CommandHandle once(F&& action) {
    static_assert(detail::kHookResultUsable<F>,
                  "[Tempo] a hook callable returns void (run once) or bool (wait until true); to run a "
                  "command, pass the command itself");
    return once(std::function<void()>(std::forward<F>(action)));
}

/// call `on_start` when the hook starts, with no end action; a callable that
/// returns a command does not compile.
///
/// @param on_start callable with no arguments, called once as the hook starts
/// @return a hook handle that lives for the rest of the program
template <detail::NativeHookCallable Start>
CommandHandle window(Start&& on_start) {
    static_assert(detail::kHookResultUsable<Start>,
                  "[Tempo] a hook callable returns void (run once) or bool (wait until true); to run a "
                  "command, pass the command itself");
    return window(std::function<void()>(std::forward<Start>(on_start)), std::function<void()>{});
}

/// call `on_start` when the hook starts and `on_end` when it ends; a callable
/// that returns a command does not compile.
///
/// @param on_start callable with no arguments, called once as the hook starts
/// @param on_end callable with no arguments, called once as the hook ends: when
///     its route or run ends, or something that needs the same hook takes over
/// @return a hook handle that lives for the rest of the program
template <detail::NativeHookCallable Start, detail::NativeHookCallable End>
CommandHandle window(Start&& on_start, End&& on_end) {
    static_assert(detail::kHookResultUsable<Start> && detail::kHookResultUsable<End>,
                  "[Tempo] a hook callable returns void (run once) or bool (wait until true); to run a "
                  "command, pass the command itself");
    return window(std::function<void()>(std::forward<Start>(on_start)),
                  std::function<void()>(std::forward<End>(on_end)));
}

}  // namespace hooks
}  // namespace tempo
