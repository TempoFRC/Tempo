"""mechanism subsystems whose commands write down when they start and end.

Each entry in the shared ``Timeline`` is ``(time_s, label, event, pose)``:
the robot clock, the command or action, ``start``, ``end``, ``interrupted``
or ``action``, and the drivetrain pose at that moment. Tests read where and
when Tempo started and ended each hook from it.
"""

from __future__ import annotations

from typing import Callable, List, NamedTuple, Optional

import commands2

import _year
from _year import UserCommand, UserSubsystem, call, now


class Entry(NamedTuple):
    t: float
    label: str
    event: str
    pose: object


class Timeline:
    def __init__(self, pose: Callable[[], object]) -> None:
        self._pose = pose
        self.entries: List[Entry] = []

    def note(self, label: str, event: str) -> None:
        self.entries.append(Entry(now(), label, event, self._pose()))

    def of(self, label: str, event: Optional[str] = None) -> List[Entry]:
        return [e for e in self.entries
                if e.label == label and (event is None or e.event == event)]

    def first(self, label: str, event: str) -> Entry:
        found = self.of(label, event)
        if not found:
            raise AssertionError(f"{label} never logged {event}: {self.entries}")
        return found[0]

    def labels(self) -> List[str]:
        return [f"{e.label}:{e.event}" for e in self.entries]


class _Logged(UserCommand):
    """runs ``seconds`` (None: until interrupted), logging start and end."""

    def __init__(self, timeline: Timeline, label: str, seconds: Optional[float],
                 subsystem: commands2.Subsystem, detail: Optional[str] = None) -> None:
        super().__init__()
        self._timeline = timeline
        self._label = label
        # what the command was made with, logged beside its start as
        # ``label[detail]``
        self._detail = detail
        self._seconds = seconds
        self._started = 0.0
        call(self, "setName", label)
        call(self, "addRequirements", subsystem)

    def initialize(self) -> None:
        self._started = now()
        self._timeline.note(self._label, "start")
        if self._detail is not None:
            self._timeline.note(f"{self._label}[{self._detail}]", "start")

    def isFinished(self) -> bool:
        return (self._seconds is not None
                and now() - self._started >= self._seconds - 1e-9)

    def end(self, interrupted: bool) -> None:
        self._timeline.note(self._label, "interrupted" if interrupted else "end")


class Mechanism(UserSubsystem):
    """a subsystem whose commands only log."""

    def __init__(self, name: str, timeline: Timeline) -> None:
        super().__init__()
        call(self, "setName", name)
        self.timeline = timeline
        self.goal = "STOW"
        self.piece = False

    def timed(self, label: str, seconds: float) -> commands2.Command:
        return _Logged(self.timeline, label, seconds, self)

    def until_interrupted(self, label: str) -> commands2.Command:
        return _Logged(self.timeline, label, None, self)

    def set_goal(self, goal: str) -> None:
        self.goal = goal
        self.timeline.note(f"{_year.name_of(self)}.goal={goal}", "action")

    def has_piece(self) -> bool:
        return self.piece

    def action(self, label: str) -> Callable[[], None]:
        def run() -> None:
            self.timeline.note(label, "action")
        return run
