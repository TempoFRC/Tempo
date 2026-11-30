#include "NativeHooks.h"

#include <cstddef>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "tempo/Condition.h"
#include "tempo/Hooks.h"
#include "DirectRuns.h"

namespace tempo::detail {
namespace {

/// one native hook. Its handle is a slot of `handle_space`, not its address.
struct NativeHook {
    enum class Kind { Once, Until, Window, Custom };
    Kind kind = Kind::Once;
    std::function<void()> start;
    std::function<bool()> until;
    std::function<void()> end;
    // its callables are captureless lambdas, which two autos may share by type.
    bool by_type = false;
    // an Until's timeout in seconds, NaN for none, and the drive clock when it started.
    double timeout_s = std::numeric_limits<double>::quiet_NaN();
    double started_s = 0.0;
    std::shared_ptr<CustomHook> custom;
};

/// how many handles the handle space holds before it wraps.
constexpr std::size_t kHandleSlots = std::size_t{1} << 20;

/// the addresses native hook handles are drawn from. Nothing is ever stored
/// here and no other object can live here, so a handle inside it that names no
/// live hook is a freed hook's, never a binding's command, however long ago the
/// hook was freed. Its pages are never written, so they take no memory.
alignas(std::max_align_t) char handle_space[kHandleSlots];

bool in_handle_space(CommandHandle handle) {
    const auto address = reinterpret_cast<std::uintptr_t>(handle);
    const auto base = reinterpret_cast<std::uintptr_t>(&handle_space[0]);
    return address >= base && address < base + kHandleSlots;
}

/// every native hook alive, by handle. A hook written straight into a route
/// is held by that route and freed with it; a handle from `tempo::hooks` is
/// pinned for the rest of the program, since it can be bound and reused.
struct Arena {
    std::mutex mutex;
    std::unordered_map<const void*, std::weak_ptr<NativeHook>> hooks;
    std::vector<std::shared_ptr<NativeHook>> pinned;
    // the size after the last sweep of freed entries.
    std::size_t swept = 0;
    // the next slot of `handle_space` to hand out. Slots are handed out in
    // order and wrap, so a freed handle names no other hook until a million
    // more hooks have been made.
    std::size_t next = 0;
};

Arena& arena() {
    // never destroyed, so a hook outlives every static that might still hold
    // its handle at exit.
    static Arena* const instance = new Arena();
    return *instance;
}

/// the live native hook at `handle`, or null when `handle` is not a native
/// hook's. A native hook already freed with the route that held it is a hard
/// error: its handle must not reach another binding's command operations.
std::shared_ptr<NativeHook> find(CommandHandle handle) {
    Arena& hooks = arena();
    std::scoped_lock lock(hooks.mutex);
    if (!in_handle_space(handle)) return nullptr;
    const auto found = hooks.hooks.find(handle);
    auto hook = found == hooks.hooks.end() ? nullptr : found->second.lock();
    if (!hook) {
        throw std::logic_error(
            "[Tempo] a native hook ran after the route, run or step that held it was freed;"
            " keep the auto alive while it runs, or make a lasting hook with tempo::hooks");
    }
    return hook;
}

detail::OwnedHook keep(NativeHook hook) {
    auto owned = std::make_shared<NativeHook>(std::move(hook));
    Arena& hooks = arena();
    std::scoped_lock lock(hooks.mutex);
    // routes built again and again free their hooks; their entries go once the
    // map has doubled since the last sweep. A swept handle still reads as freed,
    // since it stays inside the handle space.
    if (hooks.hooks.size() >= 2 * hooks.swept + 64) {
        std::erase_if(hooks.hooks, [](const auto& entry) { return entry.second.expired(); });
        hooks.swept = hooks.hooks.size();
    }
    CommandHandle handle = nullptr;
    for (std::size_t tried = 0; tried < kHandleSlots && !handle; ++tried) {
        CommandHandle slot = &handle_space[hooks.next];
        hooks.next = (hooks.next + 1) % kHandleSlots;
        const auto taken = hooks.hooks.find(slot);
        if (taken == hooks.hooks.end() || taken->second.expired()) handle = slot;
    }
    if (!handle) {
        throw std::length_error("[Tempo] more native hooks are alive than Tempo can tell apart");
    }
    hooks.hooks.insert_or_assign(handle, std::weak_ptr<NativeHook>(owned));
    return {handle, std::move(owned)};
}

CommandHandle pin(detail::OwnedHook hook) {
    Arena& hooks = arena();
    std::scoped_lock lock(hooks.mutex);
    hooks.pinned.push_back(std::const_pointer_cast<NativeHook>(
        std::static_pointer_cast<const NativeHook>(hook.owner)));
    return hook.handle;
}

std::string name_of(const NativeHook& hook) {
    switch (hook.kind) {
        case NativeHook::Kind::Custom: return hook.custom->name();
        case NativeHook::Kind::Until: return "waitUntil";
        case NativeHook::Kind::Window: return "startEnd";
        case NativeHook::Kind::Once: break;
    }
    return "runOnce";
}

[[noreturn]] void refuse_unknown(const char* what) {
    throw std::logic_error(std::string("[Tempo] a command hook needs the WPILib adapter's"
                                       " tempo::wpi::configure(...) before it can ") + what);
}

/// the operations for a run with no binding installed: native hooks only.
CommandOps unknown_commands() {
    CommandOps ops;
    ops.initialize = [](CommandHandle) { refuse_unknown("run"); };
    ops.execute = [](CommandHandle) { refuse_unknown("run"); };
    ops.is_finished = [](CommandHandle) -> bool { refuse_unknown("run"); };
    ops.end = [](CommandHandle, bool) { refuse_unknown("run"); };
    ops.requirements = [](CommandHandle) -> std::vector<const void*> {
        refuse_unknown("run");
    };
    ops.name = [](CommandHandle) -> std::string { refuse_unknown("run"); };
    ops.requirement_name = [](const void* token) {
        return token == drive_requirement_token() ? std::string("the drivetrain")
                                                  : std::string("a subsystem");
    };
    return ops;
}

}  // namespace

bool is_native_hook(CommandHandle handle) { return find(handle) != nullptr; }

std::string native_hook_key(CommandHandle handle) {
    const auto hook = find(handle);
    if (!hook) return {};
    const char* kind = "once";
    switch (hook->kind) {
        case NativeHook::Kind::Once: kind = "once"; break;
        case NativeHook::Kind::Until: kind = "until"; break;
        case NativeHook::Kind::Window: kind = "window"; break;
        case NativeHook::Kind::Custom: kind = "custom"; break;
    }
    // a timeout tells two waits on one check apart; two autos that wait alike
    // on checks of one type still match, as any other hook of a type does.
    std::string timeout;
    if (hook->kind == NativeHook::Kind::Until && !std::isnan(hook->timeout_s)) {
        std::ostringstream text;
        text << " timeout " << hook->timeout_s;
        timeout = text.str();
    }
    if (!hook->by_type) {
        // a capture, a function pointer or a bind may differ between two hooks
        // of one type, so the hook is known by itself.
        std::ostringstream identity;
        identity << kind << "@" << handle;
        return identity.str() + timeout;
    }
    auto type = [](const auto& callable) {
        return callable ? std::string(callable.target_type().name()) : std::string("-");
    };
    switch (hook->kind) {
        case NativeHook::Kind::Custom: return {};
        case NativeHook::Kind::Once: return "once(" + type(hook->start) + ")";
        case NativeHook::Kind::Until: return "until(" + type(hook->until) + ")" + timeout;
        case NativeHook::Kind::Window:
            return "window(" + type(hook->start) + "," + type(hook->end) + ")";
    }
    return {};
}

std::shared_ptr<const void> native_hook_owner(CommandHandle handle) { return find(handle); }

CommandOps with_native_hooks(CommandOps inner) {
    if (inner.native_hooks) return inner;
    CommandOps ops;
    ops.native_hooks = true;
    ops.initialize = [inner = inner.initialize](CommandHandle handle) {
        if (auto hook = find(handle)) {
            if (hook->custom) {
                hook->custom->initialize();
                return;
            }
            if (!std::isnan(hook->timeout_s)) hook->started_s = drive_clock()();
            if (hook->start) hook->start();
            return;
        }
        inner(handle);
    };
    ops.execute = [inner = inner.execute](CommandHandle handle) {
        if (auto hook = find(handle)) {
            if (hook->custom) hook->custom->execute();
            return;
        }
        inner(handle);
    };
    ops.is_finished = [inner = inner.is_finished](CommandHandle handle) {
        if (auto hook = find(handle)) {
            switch (hook->kind) {
                case NativeHook::Kind::Once: return true;
                case NativeHook::Kind::Until:
                    return hook->until()
                        || (!std::isnan(hook->timeout_s)
                            && drive_clock()() - hook->started_s >= hook->timeout_s);
                case NativeHook::Kind::Window: return false;
                case NativeHook::Kind::Custom: return hook->custom->is_finished();
            }
        }
        return inner(handle);
    };
    ops.end = [inner = inner.end](CommandHandle handle, bool interrupted) {
        if (auto hook = find(handle)) {
            if (hook->custom) {
                hook->custom->end(interrupted);
                return;
            }
            if (hook->end) hook->end();
            return;
        }
        inner(handle, interrupted);
    };
    if (inner.requirements) {
        ops.requirements = [inner = inner.requirements](CommandHandle handle) {
            if (auto hook = find(handle)) {
                return hook->custom ? hook->custom->requirements() : std::vector<const void*>{};
            }
            return inner(handle);
        };
    }
    ops.name = [inner = inner.name](CommandHandle handle) {
        if (auto hook = find(handle)) return name_of(*hook);
        return inner ? inner(handle) : std::string("command");
    };
    ops.requirement_name = std::move(inner.requirement_name);
    if (inner.cancel_incoming) {
        ops.cancel_incoming = [inner = inner.cancel_incoming](CommandHandle handle) {
            return !is_native_hook(handle) && inner(handle);
        };
    }
    if (inner.runs_when_disabled) {
        ops.runs_when_disabled = [inner = inner.runs_when_disabled](CommandHandle handle) {
            return !is_native_hook(handle) && inner(handle);
        };
    }
    return ops;
}

CommandOps effective_command_ops() {
    if (auto installed = installed_command_ops()) return *installed;
    return with_native_hooks(unknown_commands());
}

}  // namespace tempo::detail

namespace tempo::detail {

namespace {
template <typename F>
void require_callable(const F& f, const char* what) {
    if (!f) {
        throw std::invalid_argument(std::string("[Tempo] ") + what + " is required here; got none");
    }
}
}  // namespace

OwnedHook make_once(std::function<void()> action, bool by_type) {
    require_callable(action, "an action");
    NativeHook hook;
    hook.kind = NativeHook::Kind::Once;
    hook.by_type = by_type;
    hook.start = std::move(action);
    return keep(std::move(hook));
}

OwnedHook make_until(std::function<bool()> condition, bool by_type) {
    require_callable(condition, "a condition");
    NativeHook hook;
    hook.kind = NativeHook::Kind::Until;
    hook.by_type = by_type;
    hook.until = std::move(condition);
    return keep(std::move(hook));
}

OwnedHook make_timed_until(std::function<bool()> condition, double timeout_s, bool by_type) {
    require_callable(condition, "a condition");
    if (!std::isfinite(timeout_s) || timeout_s <= 0.0) {
        // tests/fixtures/api/commandWorkflow.json, messages.waitTimeout
        throw std::invalid_argument("[Tempo] a waitUntil timeout must be finite and positive;"
                                    " got " + java_double(timeout_s));
    }
    NativeHook hook;
    hook.kind = NativeHook::Kind::Until;
    hook.by_type = by_type;
    hook.until = std::move(condition);
    hook.timeout_s = timeout_s;
    return keep(std::move(hook));
}

OwnedHook make_custom(std::shared_ptr<CustomHook> custom) {
    if (!custom) throw std::invalid_argument("[Tempo] a hook is required here; got none");
    NativeHook hook;
    hook.kind = NativeHook::Kind::Custom;
    hook.custom = std::move(custom);
    return keep(std::move(hook));
}

void prepare_native_hook(CommandHandle handle) {
    if (!in_handle_space(handle)) return;
    if (auto hook = find(handle)) {
        if (hook->custom) hook->custom->prepare();
    }
}

void bind_native_hook_auto_start(CommandHandle handle, double auto_start_s) {
    if (!in_handle_space(handle)) return;
    if (auto hook = find(handle)) {
        if (hook->custom) hook->custom->bind_auto_start(auto_start_s);
    }
}

OwnedHook make_window(std::function<void()> on_start, std::function<void()> on_end,
                      bool by_type) {
    require_callable(on_start, "a start action");
    NativeHook hook;
    hook.kind = NativeHook::Kind::Window;
    hook.by_type = by_type;
    hook.start = std::move(on_start);
    hook.end = std::move(on_end);
    return keep(std::move(hook));
}

std::size_t native_hooks_alive_for_testing() {
    Arena& hooks = arena();
    std::scoped_lock lock(hooks.mutex);
    std::size_t alive = 0;
    for (const auto& entry : hooks.hooks) {
        if (!entry.second.expired()) ++alive;
    }
    return alive;
}

}  // namespace tempo::detail

namespace tempo::hooks {

CommandHandle once(std::function<void()> action) {
    return detail::pin(detail::make_once(std::move(action)));
}

CommandHandle until(std::function<bool()> condition) {
    return detail::pin(detail::make_until(std::move(condition)));
}

CommandHandle window(std::function<void()> on_start, std::function<void()> on_end) {
    return detail::pin(detail::make_window(std::move(on_start), std::move(on_end)));
}

}  // namespace tempo::hooks
