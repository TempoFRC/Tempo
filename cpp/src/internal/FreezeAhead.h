#pragma once

// what a step ahead of a pick froze, kept apart from what robot code froze, so
// a step ahead never changes what robot code can do. The twin of Java
// `com.tempo.internal.FreezeAhead` and Python `tempo._ahead`.
//
// A disabled pre-planning loop may freeze a registered auto ahead of its pick
// (`AutoRegistry`). Robot code never asked for that freeze, so it stays
// undoable. The first time robot code uses the auto (a pick, a start, a
// schedule, a command, a comparison) or freezes something that embeds it, the
// freeze becomes robot code's own, with everything the auto contains. Until
// then, authoring the auto drops its freeze and the freeze of everything the
// step froze around it, with the roots compiled from them and the runtimes
// built for them, gives a route back the authoring its freeze closed, and the
// authoring goes through as if no step had run. `Composer::is_frozen()`
// answers for robot code's freezes only.
//
// Containment follows the freeze as it recurses: a Setlist contains the
// Setlists and routes it drives, and a route the Setlists its hooks run,
// whether the freeze froze them or found them frozen. The console lines a
// step's freeze prints are held under the Setlist or route being frozen as they
// print, and print as robot code first uses it; an undone freeze drops them,
// and its next freeze prints them again. Objects are their author states
// throughout.
//
// Steps, freezes and authoring all run on the robot loop's thread, as every
// Tempo authoring and pre-planning call does; the records sit under a lock of
// their own, taken last and never held while a hook runs. They hold author
// states weakly: robot code's handles alone keep an auto alive, and an auto it
// frees drops its record as it goes.

#include <memory>
#include <string>
#include <vector>

#include "ComposerAccess.h"
#include "SetlistAccess.h"

namespace tempo::detail::freeze_ahead {

/// while one lives, a step ahead of a pick runs on this thread. The outermost
/// one, as it ends, gives a route a failed freeze prepared its authoring back
/// and forgets what that freeze found inside it.
class Stepping {
public:
    Stepping();
    ~Stepping();
    Stepping(const Stepping&) = delete;
    Stepping& operator=(const Stepping&) = delete;

private:
    bool outer_;
};

/// whether a step ahead of a pick runs on this thread.
bool in_step();

/// while one lives, `owner`'s own preparation runs: what is frozen or found
/// frozen within it is contained by `owner`.
class Freezing {
public:
    explicit Freezing(const void* owner);
    ~Freezing();
    Freezing(const Freezing&) = delete;
    Freezing& operator=(const Freezing&) = delete;
};

/// while one lives, a freeze transaction is open on this thread: what robot
/// code's freeze reaches within it is used only once it publishes.
class Uses {
public:
    Uses();
    ~Uses();
    Uses(const Uses&) = delete;
    Uses& operator=(const Uses&) = delete;
    /// the transaction publishes: robot code uses what its freeze reached.
    void publish();
};

/// a freeze or a use reached `owner`, freezing it or finding it frozen. Inside
/// a step, the Setlist or route being frozen contains it; outside one, robot
/// code uses it, once the freeze transaction it is in publishes.
void reached(const std::shared_ptr<SetlistAccess::AuthorState>& owner);
void reached(const std::shared_ptr<ComposerAccess::AuthorState>& owner);
/// as `reached`, for a Setlist a route runs as a hook, whose freeze commits on
/// its own: robot code's freeze uses it as it meets it.
void reached_hook(const std::shared_ptr<SetlistAccess::AuthorState>& owner);

/// a step's freeze is about to prepare the route `owner`, whose authoring as it
/// stands now is kept, to be given back when the step's freeze of it fails or
/// is undone. Nothing outside a step.
void preparing(const std::shared_ptr<ComposerAccess::AuthorState>& owner);

/// a freeze is about to publish these: a step's freeze stays the step's.
/// Recorded first, so whoever sees the freeze sees whose it is.
void committing(const std::vector<std::shared_ptr<SetlistAccess::AuthorState>>& setlists,
                const std::vector<std::shared_ptr<ComposerAccess::AuthorState>>& composers);

/// whether the author state `owner` is frozen only by a step ahead of a pick.
bool is_ahead(const void* owner);

/// keep `line`, a console line a step's freeze prints, until robot code uses
/// what printed it. Returns whether it was held; one not held prints now.
bool hold(const std::string& line);

/// robot code uses the auto whose author state is `owner`: a freeze a step made
/// of it, and of everything it contains, becomes robot code's, and the lines
/// that freeze held print. Ignored inside a step.
void used(const void* owner);

/// robot code authors the auto whose author state is `owner`, frozen: drop the
/// freeze a step made of it and of everything frozen that contains it, with
/// their compiled roots and the runtimes built for them. Returns whether
/// `owner` was a step's to undo; one robot code froze stays frozen.
bool undo(const void* owner);

/// undo every freeze a step made: the config or pack it froze under has
/// been replaced, and robot code's freeze of it would read the new one.
void undo_all();

/// a step built `route`'s one-route auto over the one-route Setlist
/// `definition`: freeing that Setlist keeps the root compiled for it, which
/// the route's undo, or freeing its Composer, lets go of.
void keeps_root(const void* route,
                const std::shared_ptr<const SetlistAccess::Definition>& definition);
/// the Composer of the route `route` is being freed: a root a step compiled
/// for its one-route auto is let go of, so nothing but robot code's handles
/// keeps the route alive.
void released(const void* route) noexcept;

/// the author state `owner` is being freed: its record drops now, and a
/// root a step compiled for it is let go of. Called from its destructor.
void gone(SetlistAccess::AuthorState* owner) noexcept;
/// free what Setlists freed off the robot loop parked; called on the loop
/// each pre-planning loop, which makes this thread the loop's.
void drain();
void gone(const ComposerAccess::AuthorState* owner) noexcept;

/// how many containment edges are kept: a test seam.
std::size_t edges_for_testing();
/// how many author states are frozen only by a step: a test seam.
std::size_t ahead_for_testing();
/// how many author states are recorded at all: a test seam.
std::size_t records_for_testing();
/// forget every step's freeze: a test seam.
void reset_for_testing();

}  // namespace tempo::detail::freeze_ahead
