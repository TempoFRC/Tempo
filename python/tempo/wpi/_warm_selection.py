"""the commands robot code warms while disabled, so the warmed state of one
robot code stopped warming is freed: the runtimes and plans of an auto
deselected on the chooser. The twin of Java's ``WarmSelection``.

Robot code warms its selected auto once on every disabled loop, so warm-ups
count in epochs, not time: an epoch ends when a command already warmed in it is
warmed again, which is the next loop's first warm-up, however long the loop
took. As an epoch ends, a command not warmed for :data:`STALE_EPOCHS` epochs
drops what its warm-up built, unless it runs; warmed again, it builds it all
again. Commands warmed together on each loop, such as a selected auto and a
backup, or the route commands of a command group robot code built, keep theirs.
As a command starts, every other command robot code had stopped warming, one
not warmed in the last loop that warmed any, drops its warmed state at once,
which cancels the plans it still makes ahead: an auto deselected within the
last second. One warmed in that loop keeps its runtime and plans, so a route
command that starts later in the same group starts on them. A changed alliance
needs no entry here: each command rebuilds a runtime resolved for the other
alliance as it warms.

The auto picked on a ``TempoAutos`` chooser is pinned: it never goes stale,
so it stays warm with a warm-up on any loop rather than every loop. A new pick
unpins the old, which then goes stale as any command robot code stops warming
does.

Only a warm-up robot code calls counts. A Setlist's warm-up of its own routes
warms through ``_warmup_here``, which registers nothing.
"""

from __future__ import annotations

import threading
import weakref
from typing import Any, Dict, List

from .. import _auto_registry

# how many epochs a command goes unwarmed before it drops its warmed state:
# 50, a second of disabled loops at 20 ms.
STALE_EPOCHS = 50

_lock = threading.Lock()
# weak references to the commands, so the record never keeps alive a command
# robot code let go of, each beside the epoch it was last warmed in.
_commands: List[Any] = []
_epochs: List[int] = []
_epoch = 0
# ids of the pinned commands, each kept alive beside its id.
_pinned: Dict[int, Any] = {}


def _purge() -> None:
    """forget the commands that have been collected. Called under the lock."""
    live = [(c, e) for c, e in zip(_commands, _epochs) if c() is not None]
    if len(live) != len(_commands):
        _commands[:] = [c for c, _ in live]
        _epochs[:] = [e for _, e in live]


def warming(command: Any) -> None:
    """``command`` is being warmed now. A command warmed again in the epoch
    ends it, and every other command not warmed for more than
    :data:`STALE_EPOCHS` epochs drops its state (``_drop_warmup``)."""
    global _epoch
    stale = []
    with _lock:
        known = next((i for i, c in enumerate(_commands) if c() is command), None)
        if known is not None and _epochs[known] == _epoch:
            _epoch += 1
            _purge()
            for i in range(len(_commands) - 1, -1, -1):
                other = _commands[i]()
                if (other is not None and other is not command and id(other) not in _pinned
                        and _epoch - _epochs[i] > STALE_EPOCHS):
                    stale.append(other)
                    _commands.pop(i)
                    _epochs.pop(i)
            known = next(i for i, c in enumerate(_commands) if c() is command)
        if known is None:
            _commands.append(weakref.ref(command))
            _epochs.append(_epoch)
        else:
            _epochs[known] = _epoch
    for dropped in stale:
        dropped._drop_warmup()


def starting(command: Any) -> None:
    """an auto is starting with ``command``: every other command robot code
    had stopped warming by the last loop that warmed any drops what its
    warm-up built, unless it runs, and leaves the record. One warmed in that
    loop keeps its warm-up and its place. The starting command leaves the
    record too, since its warm-up is spent, and so does one robot code let go
    of: a robot that builds a command per run keeps none of them here."""
    _auto_registry.auto_started()
    with _lock:
        _purge()
        held = [(c(), e) for c, e in zip(_commands, _epochs)]
        others = [c for c, e in held if c is not None and c is not command and e != _epoch]
        for other in others:
            _pinned.pop(id(other), None)
        kept = [(ref, e) for ref, (c, e) in zip(list(_commands), held)
                if c is not None and c is not command and e == _epoch]
        _commands[:] = [ref for ref, _ in kept]
        _epochs[:] = [e for _, e in kept]
    for other in others:
        other._drop_warmup()


def size_for_testing() -> int:
    """how many commands the record holds."""
    with _lock:
        _purge()
        return len(_commands)


def pin(command: Any) -> None:
    """keep ``command``, warmed by Tempo for the chooser's pick, from going
    stale."""
    with _lock:
        _pinned[id(command)] = command


def unpin_all() -> None:
    """let every pinned command go stale again; what they warmed stays until
    it does."""
    with _lock:
        _pinned.clear()


def pinned_for_testing(command: Any) -> bool:
    """whether ``command`` is pinned."""
    with _lock:
        return _pinned.get(id(command)) is command


def _reset_for_testing() -> None:
    """forget every command."""
    global _epoch
    with _lock:
        _commands.clear()
        _epochs.clear()
        _pinned.clear()
        _epoch = 0
