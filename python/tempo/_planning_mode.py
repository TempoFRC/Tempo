"""Where the core's planning mode comes from on this side of the boundary.

A stated ``PlanningConfigs.in_background(...)`` wins, on a real robot too.
Unstated, a real robot plans in robot mode and never reads
``TEMPO_PLANNING_MODE``, and elsewhere ``TEMPO_PLANNING_MODE=replay`` replays
(:func:`decide`, as ``tests/fixtures/api/planningSettings.json`` gives it for
every binding). A test or simulation seam on one route precedes this. Each
line is said once; a replay runtime's only outside a test, since its tick
waits for every plan it needs. The Python twin of the Java ``PlanningModes``
and ``PlanningSettings``.
"""

from __future__ import annotations
from . import _console

import os
import sys
from typing import NamedTuple, Optional

#: the line a config that turns background planning off prints once.
BACKGROUND_OFF = ("[Tempo] background planning is off: each plan and route build"
                  " runs in the robot loop that needs it, and stalls that loop for"
                  " as long as it takes")
#: the line a replay runtime outside a test prints once.
REPLAY_ACTIVE = ("[Tempo] planning in replay mode: each plan is made in the tick"
                 " that needs it, which stalls a robot loop for as long as the"
                 " plan takes; for simulation only")
#: the line a real robot prints once where the environment asks for replay.
ENVIRONMENT_IGNORED = ("[Tempo] TEMPO_PLANNING_MODE=replay is ignored on a real"
                       " robot, which plans in robot mode")

_said: set = set()
_real: Optional[bool] = None


def _say_once(key: str, line: str) -> None:
    if key not in _said:
        _said.add(key)
        _console.say(line, file=sys.stderr)


def on_real_robot() -> bool:
    """whether this process runs on robot hardware; False without robotpy's
    HAL."""
    global _real
    if _real is None:
        try:
            from . import _wpi_compat
            _real = _wpi_compat.is_real()
        except Exception:
            _real = False
    return _real


# read once, on first use: a robot program never changes its environment.
_replays: Optional[bool] = None


def _environment_replays() -> bool:
    global _replays
    if _replays is None:
        _replays = os.environ.get("TEMPO_PLANNING_MODE") == "replay"
    return _replays


def _under_test() -> bool:
    return "pytest" in sys.modules


def _replay_active() -> None:
    if not _under_test():
        _say_once("replay", REPLAY_ACTIVE)


class Decision(NamedTuple):
    """a route's planning mode: ``stamp`` is the ``config.planningMode`` it
    is built with, or None to leave the core to read
    ``TEMPO_PLANNING_MODE``; ``loop_waits`` whether a robot loop waits for
    each plan and build it needs; ``message`` the one-time console line, or
    None."""

    stamp: Optional[str]
    loop_waits: bool
    message: Optional[str]


def decide(in_background: Optional[bool], environment_replays: bool,
           real_robot: bool) -> Decision:
    """the decision for a config that states ``in_background`` (None where it
    leaves it unstated), in a process whose environment does or does not ask
    for replay, on robot hardware or off it."""
    if in_background is not None:
        if in_background:
            return Decision("robot", False, None)
        return Decision("replay", True, BACKGROUND_OFF)
    if real_robot:
        return Decision("robot", False,
                        ENVIRONMENT_IGNORED if environment_replays else None)
    if environment_replays:
        return Decision(None, True, REPLAY_ACTIVE)
    return Decision(None, False, None)


def adopts(built: Optional[bool], now: Optional[bool]) -> bool:
    """whether a start under a config stating ``now`` adopts a runtime built
    ahead under one stating ``built`` (None for unstated): only under the same
    stated value, whatever planning mode either names, so every binding adopts
    alike."""
    return built == now


def stated(config) -> Optional[bool]:
    """``config``'s stated ``in_background``, or None where it states none."""
    return None if config is None else config.background_planning


def _active_config():
    from .tempo_facade import Tempo
    return Tempo.config() if Tempo.is_ready() else None


def _say(decision: Decision) -> None:
    if decision.message is None:
        return
    if decision.message == REPLAY_ACTIVE:
        _replay_active()
    else:
        _say_once(decision.message, decision.message)


def route_config(replay: bool, robot_plan_wait_s: Optional[float]) -> dict:
    """the planning keys a route adds to its ``config``: replay where a
    simulation asked for it, robot with ``robot_plan_wait_s`` where a test
    did, and otherwise what the active config decides (:func:`decide`), where
    none leaves the core to read ``TEMPO_PLANNING_MODE``."""
    if replay:
        _replay_active()
        return {"planningMode": "replay"}
    if robot_plan_wait_s is not None:
        return {"planningMode": "robot", "planWaitS": robot_plan_wait_s}
    decision = decide(stated(_active_config()), _environment_replays(), on_real_robot())
    _say(decision)
    return {} if decision.stamp is None else {"planningMode": decision.stamp}
