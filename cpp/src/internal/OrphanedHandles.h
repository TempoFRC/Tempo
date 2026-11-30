#pragma once

#include <cstddef>
#include <cstdint>
#include <thread>

namespace tempo::detail {

/// the core's release function for one handle family; every family returns a
/// status word and refuses a release from a thread other than the creator.
using NativeReleaseFn = uint32_t (*)(void*);

/// release `handle`, or park it when the core refuses because the calling
/// thread is not the one that created it (`cross_thread_status`).
///
/// a thread-confined native object can only be released by its creator, and a
/// destructor has no way to change thread, so a destruction elsewhere cannot
/// free the object itself. Each parked handle is reported once on stderr and
/// kept in a process-wide list; the next `close()` or construction of a thread-confined
/// owner on the creating thread releases every handle that thread owns. A
/// handle whose creating thread never closes or constructs another owner stays
/// parked for the life of the process, still registered in the core. Returns
/// the status the core gave the release; a release that throws (the core
/// library is not loaded) returns `cross_thread_status` and parks nothing,
/// since no core holds the object.
uint32_t release_or_park(const char* what, void* handle, std::thread::id owner,
                         NativeReleaseFn release, uint32_t cross_thread_status) noexcept;

/// release every parked handle created on the calling thread.
void drain_orphaned_handles_on_this_thread() noexcept;

/// how many handles are parked (test seam).
std::size_t orphaned_handle_count() noexcept;

} // namespace tempo::detail
