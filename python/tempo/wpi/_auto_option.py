"""the command ``TempoAutos.populate`` lists for one auto on a team's own chooser
of commands.

Making an option freezes nothing, since a named route registers before its legs
are written and freezing every auto at boot starts every build at once. The
option's name needs no freeze. Its requirements, ``runsWhenDisabled`` and
interruption behavior come from the auto's root on first read, which is when
the option is scheduled or composed.

The option runs the root ``schedule()`` runs, so it starts on what pre-planning
warmed and compiles nothing of its own. That root counts the option as itself
when it asks whether the scheduler runs it directly, so recoveries still running
at the end hand off to their tails. Inside a larger command it runs them to the
end, as any root in a decorator does.

An auto that cannot start ends its option at once with the auto-ended console
line, printed once until a run starts, and with the drivetrain stopped. The
next schedule tries again. A run that raises ends the same way, so no failure
reaches the robot loop.

A root has one run at a time. A new run takes it from an option the scheduler
runs by cancelling that option, and from one inside a larger command by ending
the root there, so the larger command goes on with the option finished. A run
on the auto's other root, and on a drivetrain without a subsystem another
auto's run that drives, ends as this one starts (``Auto._end_other_run``).
"""

from __future__ import annotations

from typing import Any, Optional, Set

from .. import _console, _native_hooks
from ..auto import _end_running
from .._command_base import CANCEL_SELF, Command, finished, interruption, runs_when_disabled
from .._command_base import requirements as command_requirements
from ..calibration import _Routine
from ..composer import Composer
from .setlist import Setlist, _FreshRoot

_NOT_HELD = ("[Tempo] the command around this auto was made before the auto could freeze,"
             " so it does not hold the auto's subsystems; make it once the auto is complete")


def _owner_of(auto: Any) -> Any:
    """the auto that keeps the roots ``auto`` runs on."""
    return auto._direct_auto() if isinstance(auto, Composer) else auto


def _root_of(auto: Any) -> Any:
    """the root ``auto.schedule()`` runs, freezing the auto on first use."""
    return _owner_of(auto)._scheduled_root_now()


class AutoOption(Command):
    """one auto as a command on a team's chooser."""

    @staticmethod
    def runs(auto: Any) -> bool:
        """whether ``auto`` has a root an option can run: a Composer, a Setlist
        or a calibration routine."""
        return isinstance(auto, (Composer, Setlist, _Routine))

    def __init__(self, name: str, auto: Any) -> None:
        super().__init__()
        self.auto = auto
        self.setName(name)
        # the root this run drives; None outside a run and for a refused one
        self._root: Optional[Any] = None
        # the root this run starts on once the run it asked to end has ended,
        # and the mark of the runs that had started when it asked
        self._waiting_for: Optional[Any] = None
        self._waited_mark: Any = None
        self._running = False
        # what the latest read of the requirements answered, which is what the
        # scheduler or a composition holds; None before the first read
        self._held: Optional[Set[Any]] = None
        # the run ended and the scheduler has yet to read what to release
        self._releasing = False
        # the failure the console last heard for this option
        self._reported: Optional[str] = None

    def _root_now(self) -> Optional[Any]:
        """the auto's root, or None where it cannot freeze now; ``initialize``
        tries again and says why."""
        try:
            return _root_of(self.auto)
        except Exception:  # noqa: BLE001 - initialize reports it
            return None

    def getRequirements(self) -> Set[Any]:
        # the scheduler releases what the read at the start of the run gave,
        # right after it stops listing the command, and a subsystem it does not
        # hold raises there. Callbacks run by the end see the same set.
        if self._releasing:
            if not Setlist._scheduler_port.is_scheduled(self):
                self._releasing = False
            return self._held if self._held is not None else set()
        if self._running and self._held is not None:
            return self._held
        root = self._root_now()
        needed = set() if root is None else command_requirements(root)
        self._held = needed | set(self.requirements)
        return self._held

    def hasRequirement(self, requirement: Any) -> bool:
        return requirement in self.getRequirements()

    def _this_run(self) -> Optional[Any]:
        """the root this run drives or is waiting to start on."""
        return self._root if self._root is not None else self._waiting_for

    def runsWhenDisabled(self) -> bool:
        root = self._this_run() if self._running else self._root_now()
        # a refused run has to start to report itself and finish
        return True if root is None else runs_when_disabled(root)

    def getInterruptionBehavior(self) -> Any:
        root = self._this_run() if self._running else self._root_now()
        return CANCEL_SELF if root is None else interruption(root)

    def initialize(self) -> None:
        self._running = True
        self._releasing = False
        self._root = None
        self._waiting_for = None
        try:
            root = _root_of(self.auto)
        except Exception as failure:  # noqa: BLE001 - never out of the scheduler
            self._refuse(failure)
            return
        if self._held is not None and not command_requirements(root) <= self._held:
            self._refuse(RuntimeError(_NOT_HELD))
            return
        try:
            if not _owner_of(self.auto)._end_other_run(root):
                return
            if root._running:
                _end_running(root)
        except Exception as failure:  # noqa: BLE001 - never out of the scheduler
            self._refuse(failure)
            return
        if root._running or Setlist._scheduler_port.is_scheduled(root):
            # a root the scheduler runs itself, cancelled inside a scheduler
            # loop, leaves it as that loop ends
            self._waiting_for = root
            self._waited_mark = _owner_of(self.auto)._run_mark(root)
            return
        self._start_on(root)

    def _take_waited_root(self) -> None:
        """start on the root this run is waiting for once the run it asked to
        end has ended. A run that has started on the root since is newer than
        this one, which then finishes without starting."""
        root = self._waiting_for
        if _owner_of(self.auto)._run_mark(root) != self._waited_mark:
            self._waiting_for = None
        elif not root._running and not Setlist._scheduler_port.is_scheduled(root):
            self._waiting_for = None
            self._start_on(root)

    def _start_on(self, root: Any) -> None:
        root._through = self
        self._root = root
        try:
            root.initialize()
        except Exception as failure:  # noqa: BLE001 - never out of the scheduler
            self._fail(root, failure)
            return
        self._reported = None

    def let_go(self) -> None:
        """another run is taking this option's root. The scheduler ends an
        option it runs; a cancel it holds until its loop ends, and an option
        inside a larger command, have the root ended here and report
        finished."""
        port = Setlist._scheduler_port
        if port.is_scheduled(self):
            port.cancel(self)
        root, self._root = self._root, None
        if root is None:
            return
        root._through = None
        try:
            root.end(True)
        except Exception as failure:  # noqa: BLE001 - never out of the scheduler
            self._refuse(failure)

    @staticmethod
    def _abandon(root: Any) -> None:
        """release ``root`` after a call into it raised."""
        root._through = None
        if root._running:
            try:
                root.end(True)
            except Exception:  # noqa: BLE001 - the failure that ended the run is the one said
                pass

    def _fail(self, root: Any, failure: Exception) -> None:
        """end this run because ``failure`` left ``root``. A root another run
        took while the call was inside it stays with that run."""
        if self._root is root:
            self._root = None
            self._abandon(root)
        self._refuse(failure)

    def _refuse(self, failure: Exception) -> None:
        """end this run: stop the drivetrain and say why, once for the same
        failure until a run starts."""
        self._root = None
        stopped = _FreshRoot._stop_drivetrain()
        text = str(failure)
        if text != self._reported:
            self._reported = text
            _console.fatal(_native_hooks.auto_ended_line(self.getName(), failure, stopped))

    def execute(self) -> None:
        if self._waiting_for is not None:
            self._take_waited_root()
        root = self._root
        if root is None:
            return
        try:
            root.execute()
        except Exception as failure:  # noqa: BLE001 - never out of the scheduler
            self._fail(root, failure)

    def isFinished(self) -> bool:
        if self._waiting_for is not None:
            return False
        root = self._root
        if root is None:
            return True
        try:
            return finished(root)
        except Exception as failure:  # noqa: BLE001 - never out of the scheduler
            self._fail(root, failure)
            return True

    def end(self, interrupted: bool) -> None:
        root, self._root = self._root, None
        self._waiting_for = None
        self._running = False
        self._releasing = Setlist._scheduler_port.is_scheduled(self)
        if root is None:
            return
        root._through = None
        try:
            root.end(interrupted)
        except Exception as failure:  # noqa: BLE001 - never out of the scheduler
            self._refuse(failure)
