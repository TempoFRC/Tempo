from __future__ import annotations

from typing import Any, Callable

from .. import _build_inputs
from ..types import FollowerGains

# the Tempo facade and the live config module, imported on first use: both
# import this package, and every loop of a run reads them.
_modules: list = []


def _tempo_and_live_config():
    if not _modules:
        from .. import _live_config
        from ..tempo_facade import Tempo
        _modules.extend((Tempo, _live_config))
    return _modules


class LiveGains:
    """the follower gains a route command keeps its runtime on. A runtime starts
    on the gains its route was built with, so a leg's own ``Composer.gains(...)``
    stands until the configured gains change; from then on the runtime takes
    each new value. Each command tracks what it applied, so one run's change is
    not consumed by another."""

    def __init__(self) -> None:
        self._applied: FollowerGains | None = None
        # the installed config the last comparison read its gains from; a
        # config is frozen, so while the same one stands off a build thread
        # its gains are those already compared
        self._compared: Any = None

    @staticmethod
    def _configured() -> FollowerGains | None:
        Tempo = _tempo_and_live_config()[0]
        return Tempo.config().gains if Tempo.is_ready() else None

    def reset(self, auto) -> None:
        """a run of ``auto`` starts: sample now, and apply what changed since it was built."""
        _live_config = _tempo_and_live_config()[1]
        # a runtime that records no build config starts on the configured gains.
        built = getattr(auto, "_built_config", None)
        self._applied = built.gains if built is not None else None
        _live_config.poll_now()
        self._apply(auto.apply_gains)

    def update(self, receiver: Callable[[FollowerGains], None], now: float) -> None:
        """one loop of the run at ``now``: sample at most every 200 ms, and apply a change."""
        Tempo, _live_config = _tempo_and_live_config()
        _live_config.poll(now)
        config = Tempo._active_config
        if (config is self._compared and config is not None
                and Tempo._active_pack is not None
                and getattr(_build_inputs._active, "inputs", None) is None):
            return
        self._apply(receiver)

    def _apply(self, receiver: Callable[[FollowerGains], None]) -> None:
        # read before the gains: a config installed in between is compared again
        Tempo = _tempo_and_live_config()[0]
        compared = Tempo._active_config if _build_inputs.active() is None else None
        value = self._configured()
        if value is not None and value is not self._applied:
            if self._applied is None or value != self._applied:
                receiver(value)
            self._applied = value
        # a read that found Tempo not ready compared nothing: a pack installed
        # later under the same config is compared then
        self._compared = compared if value is not None else None
