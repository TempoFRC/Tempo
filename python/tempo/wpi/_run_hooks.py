"""the whole-run commands one route step is running: its run_before, run
and run_after commands.

the step starts, executes and ends them itself, as a command group runs its
members. While the step runs, its auto's ``AutoRun`` consults these too, so a
route hook, step or recovery that starts takes over from one of them that is
the same command or shares a subsystem with it, unless that one does not allow
interruption. Mirrors the Java ``RunHooks``.
"""

from __future__ import annotations

from typing import Any, List, Optional

from .._wpi_compat import finished
from .. import _native_hooks
from ._auto_run import blocker_among, conflicts
from ._command_cleanup import cleanup


class RunHooks:
    def __init__(self) -> None:
        self._running: List[Any] = []
        # started this loop: their first execute is the next loop.
        self._started: List[Any] = []

    def contains(self, command: Any) -> bool:
        return (any(command is c for c in self._running)
                or any(command is c for c in self._started))

    def blocker(self, incoming: Any) -> Optional[Any]:
        """the running hook that is ``incoming`` or shares a subsystem with it
        and refuses it."""
        found = blocker_among(self._running, incoming)
        return found if found is not None else blocker_among(self._started, incoming)

    def interrupt(self, incoming: Any) -> None:
        """end every running hook that is ``incoming`` or shares a subsystem
        with it."""
        for queue in (self._running, self._started):
            index = 0
            while index < len(queue):
                command = queue[index]
                if not conflicts(command, incoming):
                    index += 1
                    continue
                del queue[index]
                command.end(True)

    def start(self, hook: Any) -> None:
        """initialize ``hook``, which the caller has cleared to start. It is
        held before it starts, so one whose start raises still ends with its
        step."""
        self._started.append(hook)
        try:
            hook.initialize()
        except Exception as failure:
            _native_hooks.note_failure(hook, failure)
            raise

    def promote(self) -> None:
        """Make hooks started on earlier loops eligible to execute. A hook
        started during this loop first executes on the next loop, matching
        scheduled command behavior."""
        self._running.extend(self._started)
        self._started.clear()

    def execute(self) -> None:
        """one loop of every running hook; finished ones end."""
        index = 0
        while index < len(self._running):
            hook = self._running[index]
            try:
                hook.execute()
            except Exception as failure:
                _native_hooks.note_failure(hook, failure)
                raise
            if finished(hook):
                del self._running[index]
                hook.end(False)
            else:
                index += 1

    def end(self, hooks: Iterable[Any]) -> None:
        """interrupt ``hooks`` that are still running."""
        ending = []
        for hook in hooks:
            for queue in (self._running, self._started):
                index = next((i for i, c in enumerate(queue) if c is hook), None)
                if index is not None:
                    del queue[index]
                    ending.append(hook)
                    break
        cleanup(*(lambda h=h: h.end(True) for h in ending))

    def end_all(self) -> None:
        """interrupt every hook still running."""
        self.end(list(self._running) + list(self._started))
