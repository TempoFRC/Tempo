"""what a step ahead of a pick froze, kept apart from what robot code froze, so
a step ahead never changes what robot code can do. The twin of Java's
``FreezeAhead``.

A disabled pre-planning loop may freeze a registered auto ahead of its pick
(``_auto_registry._freeze_one_ahead``). Robot code never asked for that
freeze, so it stays undoable. The first time robot code uses the auto (a pick,
a start, a schedule, a command, a comparison) or freezes something that embeds
it, the freeze becomes robot code's own, with everything the auto contains.
Until then, authoring the auto drops its freeze and the freeze of everything
the step froze around it, with the roots compiled from them and the runtimes
built for them, and the authoring goes through as if no step had run.

Containment follows the freeze as it recurses: a Setlist contains the Setlists
and routes it drives, and a route the Setlists its hooks run, whether the
freeze froze them or found them frozen. The console lines a step's freeze
prints are held under the Setlist or route being frozen as they print, and
print as robot code first uses it; an undone freeze drops them, and its next
freeze prints them again.

A use and a step's commit never interleave: robot code's freezes reach this
under the freeze lock every freeze transaction takes, as a step's commit does,
and authoring and a step's end take it too. The records themselves sit under a
lock of their own, taken last.
"""

from __future__ import annotations

import threading
from typing import Any, Dict, List, Set, Tuple

from ._freeze_lock import lock as _freeze_lock

# what is kept below, taken last: nothing is locked while it is held, so a
# reset under another lock never waits on a freeze
_lock = threading.RLock()

_local = threading.local()

# each object a step froze and robot code has not used, by identity
_speculative: Dict[int, Any] = {}
# containment among frozen objects: parent id -> child ids, child id -> parent ids
_children: Dict[int, Set[int]] = {}
_parents: Dict[int, Set[int]] = {}
# the objects behind the ids above, kept alive while anything here names them
_objects: Dict[int, Any] = {}
# console lines a step held, in the order they printed: (owner id, args, kwargs)
_held: List[Tuple[int, tuple, dict]] = []


class stepping:
    """the span of a step ahead of a pick on the calling thread: what it
    freezes is the step's, and its own use of what it froze makes nothing
    robot code's."""

    def __enter__(self) -> "stepping":
        self._outer = getattr(_local, "on", False)
        _local.on = True
        return self

    def __exit__(self, *exc: Any) -> None:
        _local.on = self._outer
        if not self._outer:
            # a freeze that failed froze nothing: the routes it prepared get
            # their authoring back, what it found inside them is contained by
            # nothing, and its pick's freeze prints again
            prepared = getattr(_local, "prepared", [])
            _local.prepared = []
            with _freeze_lock, _lock:
                for owner in prepared:
                    if _speculative.get(id(owner)) is not owner:
                        owner._restore_before_ahead()
                _held[:] = [line for line in _held if line[0] in _speculative]
                for key in [key for key in _children if key not in _speculative]:
                    _forget_edges(key)
                for key in list(_objects):
                    _drop_object(key)


def in_step() -> bool:
    """whether a step ahead of a pick runs on the calling thread."""
    return getattr(_local, "on", False)


class freezing:
    """the span of ``owner``'s own preparation inside a freeze: what is frozen
    or found frozen within it is contained by ``owner``."""

    def __init__(self, owner: Any) -> None:
        self._owner = owner

    def __enter__(self) -> "freezing":
        stack = getattr(_local, "stack", None)
        if stack is None:
            stack = _local.stack = []
        stack.append(self._owner)
        return self

    def __exit__(self, *exc: Any) -> None:
        _local.stack.pop()


def _container() -> Any:
    stack = getattr(_local, "stack", None)
    return stack[-1] if stack else None


def reached(owner: Any) -> None:
    """a freeze or a use reached ``owner``, freezing it or finding it frozen.
    Inside a step, the Setlist or route being frozen contains it; outside one,
    robot code uses it."""
    container = _container()
    if container is owner:
        return
    if not in_step():
        used(owner)
        return
    if container is None:
        return
    with _lock:
        parent, child = id(container), id(owner)
        _objects[parent] = container
        _objects[child] = owner
        _children.setdefault(parent, set()).add(child)
        _parents.setdefault(child, set()).add(parent)


def preparing(owner: Any) -> None:
    """a step's freeze prepares the route ``owner``, which keeps its authoring
    as it stood (``_restore_before_ahead``) until the step ends."""
    prepared = getattr(_local, "prepared", None)
    if prepared is None:
        prepared = _local.prepared = []
    prepared.append(owner)


def committing(frozen: List[Any]) -> None:
    """a freeze is about to publish ``frozen``: a step's freeze stays the
    step's. Recorded first, so whoever sees the freeze sees whose it is."""
    if not in_step():
        return
    with _lock:
        for owner in frozen:
            _speculative[id(owner)] = owner
            _objects[id(owner)] = owner


def is_ahead(owner: Any) -> bool:
    """whether ``owner`` is frozen only by a step ahead of a pick. Takes no
    lock, as the registry asks it under its own: a single read of the dict."""
    return _speculative.get(id(owner)) is owner


def hold(args: tuple, kwargs: dict) -> bool:
    """keep a console line a step's freeze prints until robot code uses what
    printed it. Returns whether it was held."""
    if not in_step():
        return False
    container = _container()
    if container is None:
        return False
    import sys
    kept = dict(kwargs)
    # the stream as the line prints, not as the step held it
    if kept.get("file") is sys.stderr:
        kept["file"] = _STDERR
    with _lock:
        _objects[id(container)] = container
        _held.append((id(container), args, kept))
    return True


_STDERR = object()


def used(owner: Any) -> None:
    """robot code uses ``owner``: a freeze a step made of it, and of
    everything it contains, becomes robot code's, and the lines that freeze
    held print. Ignored inside a step."""
    # a single read of the dict: a use of an auto no step froze takes no lock
    if not _speculative or in_step():
        return
    with _lock:
        if _speculative.get(id(owner)) is not owner:
            return
        promoted: Set[int] = set()
        pending = [id(owner)]
        while pending:
            key = pending.pop()
            if key in promoted or key not in _speculative:
                continue
            promoted.add(key)
            del _speculative[key]
            pending.extend(_children.get(key, ()))
        lines = [(args, kwargs) for key, args, kwargs in _held if key in promoted]
        _held[:] = [line for line in _held if line[0] not in promoted]
        for key in promoted:
            _forget_edges(key)
    import sys
    from . import _console
    for args, kwargs in lines:
        if kwargs.get("file") is _STDERR:
            kwargs = {**kwargs, "file": sys.stderr}
        _console.say(*args, **kwargs)


def undo(owner: Any) -> bool:
    """robot code authors ``owner``, frozen: drop the freeze a step made of it
    and of everything frozen that contains it, with their compiled roots and
    the runtimes built for them. Returns whether ``owner`` was a step's to
    undo; one robot code froze stays frozen."""
    with _freeze_lock:
        undone = _undo_holding(owner)
        if undone is None:
            return False
        for obj in undone:
            obj._undo_freeze_ahead()
    from . import _auto_registry
    _auto_registry.forget_built(undone)
    return True


def _undo_holding(owner: Any) -> Any:
    """what ``undo`` drops, or None when ``owner`` is no step's."""
    with _lock:
        if _speculative.get(id(owner)) is not owner:
            return None
        undone: List[Any] = []
        seen: Set[int] = set()
        pending = [id(owner)]
        while pending:
            key = pending.pop()
            if key in seen:
                continue
            seen.add(key)
            obj = _speculative.pop(key, None)
            if obj is None:
                continue
            undone.append(obj)
            pending.extend(_parents.get(key, ()))
        _held[:] = [line for line in _held if line[0] not in seen]
        for key in seen:
            _forget_edges(key)
        return undone


def _forget_edges(key: int) -> None:
    for child in _children.pop(key, ()):
        parents = _parents.get(child)
        if parents is not None:
            parents.discard(key)
            if not parents:
                del _parents[child]
        _drop_object(child)
    for parent in _parents.pop(key, ()):
        children = _children.get(parent)
        if children is not None:
            children.discard(key)
            if not children:
                del _children[parent]
        _drop_object(parent)
    _drop_object(key)


def _drop_object(key: int) -> None:
    if (key not in _speculative and key not in _children and key not in _parents
            and not any(line[0] == key for line in _held)):
        _objects.pop(key, None)


def reset_for_testing() -> None:
    with _lock:
        _speculative.clear()
        _children.clear()
        _parents.clear()
        _objects.clear()
        _held.clear()
