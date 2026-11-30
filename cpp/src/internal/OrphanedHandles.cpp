#include "internal/OrphanedHandles.h"
#include "ConsoleLines.h"
#include "tempo/detail/Console.h"

#include <iostream>
#include <mutex>
#include <vector>

namespace tempo::detail {

namespace {

struct Orphan {
    const char* what;
    void* handle;
    std::thread::id owner;
    NativeReleaseFn release;
    uint32_t cross_thread_status;
};

std::mutex& registry_mutex() {
    static std::mutex mutex;
    return mutex;
}

std::vector<Orphan>& registry() {
    static std::vector<Orphan> orphans;
    return orphans;
}

} // namespace

uint32_t release_or_park(const char* what, void* handle, std::thread::id owner,
                         NativeReleaseFn release, uint32_t cross_thread_status) noexcept {
    if (handle == nullptr) return 0;
    uint32_t status = cross_thread_status;
    try {
        status = release(handle);
    } catch (...) {
        // a release that throws (the core library failed to load) has nothing
        // to park: no core holds the object. The status stands as the refusal.
        return cross_thread_status;
    }
    if (status != cross_thread_status) return status;
    ::tempo::detail::console_err(
        std::string("[Tempo] ") + what + " destroyed off its owner thread; the core keeps the"
        " native object until the owner thread releases or constructs one");
    std::lock_guard lock(registry_mutex());
    registry().push_back(Orphan{what, handle, owner, release, cross_thread_status});
    return status;
}

void drain_orphaned_handles_on_this_thread() noexcept {
    const std::thread::id self = std::this_thread::get_id();
    std::vector<Orphan> mine;
    {
        std::lock_guard lock(registry_mutex());
        std::vector<Orphan>& orphans = registry();
        for (std::size_t i = 0; i < orphans.size();) {
            if (orphans[i].owner == self) {
                mine.push_back(orphans[i]);
                orphans.erase(orphans.begin() + static_cast<std::ptrdiff_t>(i));
            } else {
                ++i;
            }
        }
    }
    for (const Orphan& orphan : mine) {
        // Released outside the lock: the core takes its own registry lock. A
        // refusal that is still cross-thread is impossible on the owner
        // thread; any other refusal (a stale handle) means the core no longer
        // holds the object, and there is nothing left to release.
        try {
            (void) orphan.release(orphan.handle);
        } catch (...) {
        }
    }
}

std::size_t orphaned_handle_count() noexcept {
    std::lock_guard lock(registry_mutex());
    return registry().size();
}

} // namespace tempo::detail
