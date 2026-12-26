"""``Tempo.warmup()``: throwaway routes built and ticked on a background
thread before the first auto, as Java's ``Tempo.warmup()`` runs them.

The first route a robot program builds pays for work no later one repeats:
the lazy imports of the modules a build, a tick and a plan read, the first
calls into the native core and the setup of its planning workers. A warm-up
builds short routes on the active pack and ticks each to completion from a
pose that never moves, so that work is done while the robot is disabled.
Nothing is driven, published or required, and the core prints nothing about
how the throwaway legs drove (``config.warmup``). A warm-up that fails leaves
that work to the first auto.
"""

from __future__ import annotations

import threading
from typing import Callable, Optional

# points to try as fractions of the field's length and width, in order, until
# one plans: an open spot in one season may be inside an obstacle in another.
# The same spots as Java's Tempo.warmup().
_PROBES = (
    (0.20, 0.20), (0.50, 0.50), (0.20, 0.80), (0.80, 0.20),
    (0.80, 0.80), (0.50, 0.15), (0.15, 0.50), (0.50, 0.85),
)
# the passes made at the first spot that plans, after the one that found it
_MORE_ROUNDS = 4
_MAX_TICKS = 300
_TICK_S = 0.02


def start(on_done: Optional[Callable[[], None]] = None) -> threading.Thread:
    """run the warm-up on a daemon thread below the loop, then ``on_done``.
    The config and pack Tempo has as it starts are held for all of it: a
    configure that replaces the pack meanwhile closes the old one once the
    warm-up ends."""
    from . import _build_inputs
    inputs = _build_inputs.capture()

    def work() -> None:
        from . import _background
        _background.below_the_loop()
        try:
            inputs.run(run)
        finally:
            if on_done is not None:
                on_done()

    worker = threading.Thread(target=work, name="TempoWarmup", daemon=True)
    try:
        worker.start()
    except BaseException:
        inputs.release()
        raise
    return worker


def run() -> None:
    """build and tick throwaway routes at the first probe spot that plans.
    Never raises: a failure is said on the console and skipped."""
    from . import _console
    try:
        from .tempo_facade import Tempo
        pack = Tempo.pack()
        for probe in _PROBES:
            x, y, dx, dy = _probe_hop(pack, probe)
            if _round(x, y, dx, dy):
                for _ in range(_MORE_ROUNDS):
                    _round(x, y, dx, dy)
                return
        _console.say_here("[Tempo] warmup skipped: no plannable probe spot on this pack")
    except Exception as error:  # an optimization never fails its caller
        _console.say_here(f"[Tempo] warmup skipped: {error}")


def _probe_hop(pack, probe) -> tuple[float, float, float, float]:
    """where a probe, given in fractions of the field from its low corner,
    starts in the pack's own coordinates, and a short two-leg hop toward the
    field center, which stays inside the walls on a field of any size."""
    fx, fy = probe
    length_m, width_m = pack.field_length_m(), pack.field_width_m()
    x, y = fx * length_m, fy * width_m
    if pack.is_rotationally_symmetric():
        x, y = x - length_m / 2.0, y - width_m / 2.0
    return x, y, 1.0 if fx < 0.5 else -1.0, 0.6 if fy < 0.5 else -0.6


def _round(x: float, y: float, dx: float, dy: float) -> bool:
    """build one throwaway route at ``(x, y)`` and tick it to completion;
    whether it drove. A spot with no path never drives: the runtime skips the
    legs it cannot plan and reports done."""
    from ._geometry import _Point, _Pose
    from .composer import Composer
    from .tempo_auto import TempoAuto
    route = (Composer.start_at(_Pose(x, y, 0.0))
             .to(_Point(x + dx, y))
             .to(_Point(x + dx * 0.4, y + dy)))
    auto = Composer._new_runtime(route._freeze())
    auto._warmup_route = True
    try:
        start = auto._runtime_start_pose()
        drove = False
        t = 0.0
        for _ in range(_MAX_TICKS):
            if auto.is_complete(t):
                break
            auto.tick(start, t)
            drove = drove or auto.phase is TempoAuto.Phase.DRIVING
            auto.expected_pose(t)
            auto.replans()
            auto.replan_failed()
            t += _TICK_S
        return drove
    finally:
        auto.cancel()
        auto.close()
