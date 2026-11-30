"""The config, game pack and alliance check captured for a route build,
matching Java's ``BuildInputs``.

:func:`capture` runs on the robot loop when the build starts. While the helper
thread executes :meth:`BuildInputs.run`, ``Tempo.config()``, ``Tempo.pack()``,
``Tempo.is_ready()`` and the alliance read use these captured inputs. Route
serialization, frame resolution and native runtime construction therefore use
the same configuration.
The pack remains open until the build releases it. If Tempo replaces the pack
during a build, :func:`retire` closes it after the last build releases it, and
so does an explicit ``GamePack.close()`` (:func:`closing`).
All are None if Tempo was not configured. A check of None reads the Driver
Station.
"""

from __future__ import annotations

import threading
from typing import Any, Callable, Dict, List, Optional, TypeVar

_T = TypeVar("_T")

_active = threading.local()
# how many builds hold each pack, by identity, and whether it was replaced or
# closed while one did: id -> [pack, count, retired]. Guarded by _lock.
_lock = threading.Lock()
_held: Dict[int, List[Any]] = {}


class BuildInputs:
    """the config, pack and alliance check one build reads."""

    __slots__ = ("config", "pack", "is_red_alliance", "config_handle", "_released")

    def __init__(self, config: Any, pack: Any,
                 is_red_alliance: Optional[Callable[[], bool]] = None) -> None:
        self.config = config
        self.pack = pack
        self.is_red_alliance = is_red_alliance
        # the core's reading of the config (``_route_config``), taken by the
        # build's first use: every read of it in one build is of one set of
        # values, however robot code changes an object the config holds meanwhile.
        self.config_handle: Any = None
        self._released = False

    def again(self) -> "BuildInputs":
        """the same config, pack and check, held again for a second build of the
        same work. Only while these inputs still hold their pack: once they
        are released the pack may be closed or closing, and a lease taken then
        would revive it.

        Raises ``RuntimeError`` when these inputs have been released."""
        with _lock:
            if self._released:
                raise RuntimeError(
                    "[Tempo] build inputs were released; the pack may be "
                    "closed, so a second build cannot hold it")
            _hold(self.pack)
            again = BuildInputs(self.config, self.pack, self.is_red_alliance)
            again.config_handle = self.config_handle
            return again

    def run(self, work: Callable[[], _T]) -> _T:
        """run ``work`` in these inputs on this thread, then let the pack go."""
        outer = getattr(_active, "inputs", None)
        _active.inputs = self
        try:
            return work()
        finally:
            _active.inputs = outer
            self.release()

    def release(self) -> None:
        """let the pack go without running a build: one that never runs.
        Closes a pack Tempo replaced once no build holds it. A second call
        does nothing."""
        with _lock:
            if self.pack is None or self._released:
                return
            self._released = True
            entry = _held[id(self.pack)]
            entry[1] -= 1
            if entry[1] > 0:
                return
            del _held[id(self.pack)]
            close = entry[2]
        if close:
            self.pack.close()


def _hold(pack: Any) -> None:
    if pack is None:
        return
    entry = _held.get(id(pack))
    if entry is None:
        _held[id(pack)] = [pack, 1, False]
    else:
        entry[1] += 1


def capture() -> BuildInputs:
    """Capture the config, pack and alliance check on the robot loop, keeping
    the pack open for the build."""
    from .tempo_facade import Tempo
    with _lock:
        if not Tempo.is_ready():
            return BuildInputs(None, None)
        pack = Tempo.pack()
        _hold(pack)
        return BuildInputs(Tempo.config(), pack, Tempo._alliance_check())


def config_key(config: Any) -> Any:
    """``config``'s value key (``_value_key``): taken once per keying span
    (one loop's pre-planning) on the thread that opened it, and on every call
    elsewhere. A build on a helper thread keys on every call, since robot code
    on the loop can change an object of its own that the config holds while
    the build runs."""
    keys = getattr(_active, "keys", None)
    if keys is None:
        return _config_value_key(config)
    held = keys.get(id(config))
    if held is None or held[0] is not config:
        held = (config, _config_value_key(config))
        keys[id(config)] = held
    return held[1]


class keying:
    """a span of work on the calling thread through which each config is
    keyed once (:func:`config_key`): one loop's pre-planning, which freezes,
    compiles and warms routes that each read the config, while robot code,
    which could change a config's values, runs on that same thread only
    before or after it."""

    def __enter__(self) -> "keying":
        self._outer = getattr(_active, "keys", None)
        if self._outer is None:
            _active.keys = {}
        return self

    def __exit__(self, *exc: Any) -> None:
        _active.keys = self._outer


def _config_value_key(config: Any) -> Any:
    """the value key of a config's declared fields: not of what it caches on
    itself as it is read, such as its derived footprint, which would make the
    same config key differently before and after a read."""
    import dataclasses

    from ._value_key import value_key
    if dataclasses.is_dataclass(config) and not isinstance(config, type):
        return (type(config),) + tuple(
            (f.name, value_key(getattr(config, f.name))) for f in dataclasses.fields(config))
    return value_key(config)


def active() -> Optional[BuildInputs]:
    """the inputs of the build running on this thread, or None outside one."""
    return getattr(_active, "inputs", None)


def closing(pack: Any) -> int:
    """the native handle to free as ``pack`` closes, taken from it, or 0 where
    it is closed already or a build holds it. A held pack is closed by the
    last build to let it go: its helper thread can be inside a native call on
    the pack, and freeing it there writes into freed memory."""
    with _lock:
        entry = _held.get(id(pack))
        if entry is not None and entry[0] is pack:
            entry[2] = True
            return 0
        return pack._take_handle()


def retire(pack: Any) -> None:
    """Close a pack that Tempo has replaced. If a build still holds it,
    defer closure until the last build releases it."""
    pack.close()
