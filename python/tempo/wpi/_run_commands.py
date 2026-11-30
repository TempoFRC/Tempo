"""the commands one run of a path carries.

those written before any ``at(n)`` cover the whole run, and each ``at(n)``
scopes the commands after it to the drive to waypoint n (counted from 1)
until the next ``at``. Checked as each command is written; whether waypoint n
exists is checked when the Setlist freezes, once the path's waypoints are
known. Mirrors the Java
``RunCommands``.
"""

from __future__ import annotations

import math
from typing import Any, Callable, Dict, List, Optional

from ..condition import Condition, Kind
from .._run_merge import LegHooks, RunEffects, RunTrigger

# the conditions measured along one leg, which only a leg's commands can use.
_LEG_ONLY_KINDS = frozenset(
    {Kind.REMAINING, Kind.PASSED, Kind.ENTERED, Kind.EXITED})


def condition_words(kind: Any) -> str:
    """"a progress", "an entered": a condition kind, or its name, as the
    messages name it."""
    word = (kind if isinstance(kind, str) else kind.name).lower()
    return ("an " if word[0] in "aeiou" else "a ") + word


def _require_command(command: Any) -> Any:
    if command is None:
        raise ValueError("[Tempo] a run's command is required here; got none")
    return command


def seconds(value: Any, refusal: str) -> float:
    """``value`` as seconds: an int or a float, never a bool or a string.
    Anything else raises ``TypeError`` with ``refusal`` and its type name."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(refusal + type(value).__name__)
    return float(value)


class Watching:
    """the run's step's answer to whether one of its run_while commands is
    running; the step that runs the scope sets ``test``."""

    __slots__ = ("test",)

    def __init__(self) -> None:
        self.test: Callable[[Any], bool] = lambda command: False


class Scope:
    """one scope's commands: the whole run's, or one leg's."""

    def __init__(self) -> None:
        self.run_before: List[Any] = []
        self.run_after: List[Any] = []
        self.triggers: List[RunTrigger] = []
        # run_while hooks: the state each watches and the command it runs
        # while it holds.
        self.whiles: List[RunTrigger] = []
        self.end_when: Optional[Callable[[], bool]] = None
        self.give_up_after_s: Optional[float] = None
        self.run_on_failure: Any = None
        # whether a run_while command runs in the run's step now, as the route
        # takes the watch over from the connecting drive.
        self.watching = Watching()

    def copy(self) -> "Scope":
        copy = Scope()
        copy.run_before = list(self.run_before)
        copy.run_after = list(self.run_after)
        copy.triggers = list(self.triggers)
        copy.whiles = list(self.whiles)
        copy.watching = self.watching
        copy.end_when = self.end_when
        copy.give_up_after_s = self.give_up_after_s
        copy.run_on_failure = self.run_on_failure
        return copy

    def commands(self) -> List[Any]:
        """every command of this scope, in the order the kinds are named."""
        every = list(self.run_before)
        every.extend(trigger.command for trigger in self.triggers)
        every.extend(trigger.command for trigger in self.whiles)
        every.extend(self.run_after)
        if self.run_on_failure is not None:
            every.append(self.run_on_failure)
        return every

    def effects(self) -> RunEffects:
        """these commands as footprint inference reads them: run_before before,
        run during, run_after after."""
        during = [trigger.command for trigger in self.triggers]
        during.extend(trigger.command for trigger in self.whiles)
        connector = tuple(t for t in self._core_triggers(False)
                          if t.condition.kind is not Kind.PROGRESS)
        return RunEffects(tuple(self.run_before), tuple(during), tuple(self.run_after),
                          tuple(self._core_triggers(True)), connector)

    def _core_triggers(self, route: bool) -> List[RunTrigger]:
        """the commands of this scope the core decides, which the route's first
        leg carries: a fraction of the whole drive, a state it fires once
        (inside, near or a combination), and each run_while. A match time or a
        when condition stays with the run's step, which checks it from the
        connecting drive on. The connecting drive carries the states too, so
        they are watched from its start; ``route`` gives the route's own copy,
        whose run_while continues the connecting drive's watch."""
        core: List[RunTrigger] = []
        for trigger in self.triggers:
            when = trigger.condition
            if when.kind is Kind.PROGRESS:
                core.append(trigger)
            elif when.kind is Kind.INSIDE or when.is_tree:
                core.append(RunTrigger(Condition._route_wide(when), trigger.command, None))
        for trigger in self.whiles:
            # the route's watch continues the one its connecting drive kept.
            watching = self.watching
            command = trigger.command
            core.append(trigger if not route else RunTrigger(
                Condition._resumed_while(trigger.condition.watched,
                                         lambda command=command: watching.test(command)),
                command, None))
        return core


class RunCommands:
    def __init__(self, whole: Optional[Scope] = None) -> None:
        self.whole = whole if whole is not None else Scope()
        # leg number (from 1) -> that leg's commands.
        self.legs: Dict[int, Scope] = {}
        self._scope = self.whole

    def copy(self) -> "RunCommands":
        """Copy the command assignments so a step keeps the assignments it had
        when it was passed to the Setlist."""
        copy = RunCommands(self.whole.copy())
        copy.legs = {leg: scope.copy() for leg, scope in self.legs.items()}
        return copy

    def at(self, n: int) -> None:
        if isinstance(n, bool) or not isinstance(n, int):
            raise TypeError(f"[Tempo] .at(n) takes an int; got {type(n).__name__}")
        if n < 1:
            raise ValueError(f"[Tempo] .at(n) counts waypoints from 1; got {n}")
        self._scope = self.legs.setdefault(n, Scope())

    def run_before(self, command: Any) -> None:
        self._scope.run_before.append(_require_command(command))

    def run_after(self, command: Any) -> None:
        self._scope.run_after.append(_require_command(command))

    def run(self, when: Any, command: Any, end_fraction: Optional[float] = None) -> None:
        from ..composer import _require_known_trigger_element

        if when is None:
            raise ValueError("[Tempo] a run's condition is required here; got none")
        if not isinstance(when, Condition):
            raise TypeError(
                f"[Tempo] .run(...) takes a Condition first; got {type(when).__name__}")
        _require_command(command)
        if when.kind is Kind.ALWAYS:
            raise ValueError("[Tempo] an always condition has no moment to run a command at")
        if self._scope is self.whole and when.kind in _LEG_ONLY_KINDS:
            raise ValueError(f"[Tempo] {condition_words(when.kind)} condition is measured"
                             " along the drive to one waypoint; pick the waypoint with .at(n)"
                             " first")
        _require_known_trigger_element(when)
        self._scope.triggers.append(RunTrigger(when, command, end_fraction))

    def run_while(self, condition: Any, command: Any) -> None:
        from ..composer import _require_known_trigger_element

        # refuses a condition that is not a state, worded as Composer.run_while
        # words it.
        watched = Condition._while_holds(condition)
        _require_command(command)
        _require_known_trigger_element(condition)
        self._scope.whiles.append(RunTrigger(watched, command, None))

    def prepare_at_freeze(self) -> None:
        """complete every command of this run for the freeze, before anything
        reads what they require, as a route's own hooks are."""
        from .. import _native_hooks
        for scope in (self.whole, *self.legs.values()):
            for command in scope.commands():
                _native_hooks.prepare_at_freeze(command)

    def end_when(self, check: Any) -> None:
        if check is None:
            raise ValueError("[Tempo] an end check is required here; got none")
        if not callable(check):
            raise TypeError(
                f"[Tempo] .end_when(...) takes a callable check; got {type(check).__name__}")
        self._scope.end_when = check

    def give_up_after(self, value: float) -> None:
        if value is None:
            raise ValueError("[Tempo] a give-up time is required here; got none")
        duration = seconds(value, "[Tempo] a give-up time is a number of seconds; got ")
        if not math.isfinite(duration) or duration <= 0.0:
            raise ValueError("[Tempo] a give-up time must be positive and finite")
        self._scope.give_up_after_s = duration

    def run_on_failure(self, command: Any) -> None:
        self._scope.run_on_failure = _require_command(command)

    def leg_hooks(self) -> tuple:
        """the leg commands as the Composer merges them, legs counted from 0."""
        # a leg's run_while rides with its triggers, as Composer.run_while's does.
        return tuple(
            LegHooks(leg - 1, tuple(scope.run_before),
                     tuple(scope.run_after), tuple(scope.triggers) + tuple(scope.whiles),
                     scope.end_when, scope.give_up_after_s, scope.run_on_failure)
            for leg, scope in sorted(self.legs.items()))

    def effects(self) -> RunEffects:
        """the whole-run commands, as footprint inference reads them."""
        return self.whole.effects()
