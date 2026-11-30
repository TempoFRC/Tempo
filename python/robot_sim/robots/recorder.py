"""keeps what ``TempoLogging`` reports while a robot runs, for assertions."""

from __future__ import annotations

import threading

from tempo.logging import TempoLogging


class Recorder:
    """every path, state, command, connect, arrival, give-up and warning a
    route logs, in order, with the robot clock it arrived at."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.paths: list = []
        self.states: list = []
        self.commands: list = []
        self.connects: list = []
        self.arrivals: list = []
        self.give_ups: list = []
        self.warnings: list = []
        self.rotation_events: list = []
        #: the pose when each rotation event arrived, read from ``pose``.
        self.rotation_poses: list = []
        #: the robot's pose, when a robot sets it.
        self.pose = None
        self.pre_plans: list = []

    def _keep(self, into: list):
        def keep(value) -> None:
            with self._lock:
                into.append(value)
        return keep

    def _keep_rotation(self, value) -> None:
        with self._lock:
            self.rotation_events.append(value)
            self.rotation_poses.append(self.pose() if self.pose is not None else None)

    def logging(self) -> TempoLogging:
        return (TempoLogging.path(self._keep(self.paths))
                .state(self._keep(self.states))
                .commands(self._keep(self.commands))
                .connects(self._keep(self.connects))
                .arrivals(self._keep(self.arrivals))
                .give_ups(self._keep(self.give_ups))
                .warnings(self._keep(self.warnings))
                .rotation_events(self._keep_rotation)
                .pre_plan(self._keep(self.pre_plans)))

    def apply(self) -> None:
        self.logging().apply()

    def warning_codes(self) -> list:
        return [str(getattr(w.code, "value", w.code)) for w in self.warnings]
