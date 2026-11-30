"""``Auto``: what ``Composer`` and ``Setlist`` share as autonomous routines.

A command-based robot schedules one::

    auto.schedule()

A robot without the command scheduler starts one and lets Tempo run it::

    def autonomousInit(self):
        auto.start()

    def robotPeriodic(self):
        Tempo.update()

    def disabledInit(self):
        Tempo.stop()

Both run the same route logic in the Rust core; only who calls each loop
differs. On a robot whose drivetrain is a commands2 subsystem
(the last argument of ``Tempo.configure(...)``), ``start()`` schedules the auto's command, so the
scheduler interrupts the drivetrain's and the hooks' default commands as it
would for any auto; ``Tempo.update()`` then has nothing to run.
"""

from __future__ import annotations

import time
from typing import Any, List, Optional, Tuple, TYPE_CHECKING

if TYPE_CHECKING:
    from wpimath.geometry import Pose2d

# how long a scheduled root may stay neither running nor held by the
# scheduler before its run counts as refused and ended (Auto._started_at)
_REFUSED_AFTER_S = 0.1

# on a drivetrain bound without a subsystem, the kept roots that have started
# as ``(auto, root)``, and how many runs that drive have started. Only a start
# reads or writes these, and it drops the roots that have ended.
_live_runs: List[Tuple[Any, Any]] = []
_drives_begun = 0


class Auto:
    """an autonomous routine that can be scheduled, or started and run by
    ``Tempo.update()``."""

    # the roots start() runs: with no scheduler, and as a scheduled command.
    _direct_root: Optional[Any] = None
    _scheduled_root: Optional[Any] = None
    # the root the latest start() or schedule() scheduled and how many runs it
    # had started before it, or None when the latest start ran without the
    # scheduler.
    _started_root: Optional[Any] = None
    _started_after = 0
    # when the latest run was scheduled (time.monotonic()): a schedule the
    # scheduler refuses, for a robot disabled or a subsystem held by a command
    # that will not yield, never starts, so a root neither running nor held
    # this long after it has ended.
    _started_at = 0.0
    # the command the latest schedule() scheduled.
    _scheduled_command: Optional[Any] = None

    def get_start_pose(self) -> Optional["Pose2d"]:
        """the starting pose in the current alliance's frame, or None unless every
        path reaches an authored first start and all those poses are identical."""
        return None

    def get_end_pose(self) -> Optional["Pose2d"]:
        """the ending pose in the current alliance's frame, or None unless every
        path finishes its last route at the same fixed pose."""
        return None

    def schedule(self) -> None:
        """schedule a fresh command that runs this auto on the command
        scheduler. ``is_finished()`` and ``cancel()`` then act on this run."""
        raise NotImplementedError

    def _new_root(self, direct: bool) -> Any:
        """the root ``start()`` runs: ``direct``, one loop of it per
        ``Tempo.update()``, or the command it schedules."""
        raise NotImplementedError

    def _start_root(self) -> Any:
        """the root the next ``start()`` runs, made on first use and kept, so a
        warm-up and the start that follows it share it."""
        if _schedules_starts():
            if self._scheduled_root is None:
                self._scheduled_root = self._new_root(False)
            return self._scheduled_root
        if self._direct_root is None:
            self._direct_root = self._new_root(True)
        return self._direct_root

    def _kept_roots(self) -> tuple:
        """the roots this auto keeps between runs; None for one not made."""
        return (self._direct_root, self._scheduled_root)

    def _runs_started(self) -> int:
        """how many runs have started on this auto's kept roots."""
        return sum(root._starts for root in self._kept_roots() if root is not None)

    def _run_mark(self, root: Any) -> Tuple[int, int]:
        """what changes once a run starts that a start on ``root`` gives way
        to: a run of this auto, or for a root that drives, any run that
        drives."""
        return self._runs_started(), _drives_begun if root._drives else 0

    def _end_other_run(self, root: Any, top_level: bool = True) -> bool:
        """end what a run starting on ``root`` replaces: the run on this auto's
        other kept roots and, on a drivetrain bound without a subsystem, where
        the scheduler has nothing to hand over, every other auto's run that
        drives when this one drives too. The run started last keeps the
        drivetrain. An auto with no route runs beside one that drives, and a
        run inside a larger command (``top_level`` False) leaves other autos
        alone, since that command may be the auto it is a step of. The end
        takes effect now, inside a scheduler loop or ``Tempo.update()`` too.
        Returns False when robot code run by that end started a newer run,
        which ``root`` then leaves alone."""
        others = [(self, other) for other in self._kept_roots()
                  if other is not None and other is not root and other._running]
        # _direct_runs loads only where it is used: its first import on the
        # enable tick of a robot with a drivetrain subsystem took 3 ms on a
        # roboRIO (2026-11-22).
        if not _schedules_starts():
            from . import _direct_runs
            takes_drive = root._drives and top_level
            if not root._direct:
                _direct_runs.drop_waiting(self, takes_drive)
            _live_runs[:] = [run for run in _live_runs if run[1]._running]
            if takes_drive:
                others.extend(run for run in _live_runs
                              if run[0] is not self and run[1]._drives)
        if not others:
            return True
        from . import _console, _direct_runs, _native_hooks, _wpi_compat
        mark = self._run_mark(root)
        for auto, other in others:
            if not other._running:
                continue
            try:
                if other is auto._direct_root:
                    _direct_runs.end_now(auto)
                elif other._through is not None:
                    other._through.let_go()
                else:
                    other._give_up()
            except Exception as failure:  # noqa: BLE001 - the new run still starts
                _console.fatal(_native_hooks.auto_ended_line(
                    _wpi_compat.name_of(other), failure, False))
        return self._run_mark(root) == mark and not root._running

    def _note_run(self, root: Any) -> None:
        """``root`` is starting a run, which the next run that replaces it
        finds here. A drivetrain subsystem leaves that to the scheduler."""
        global _drives_begun
        if _schedules_starts():
            return
        if root._drives:
            _drives_begun += 1
        if not any(run[1] is root for run in _live_runs):
            _live_runs.append((self, root))

    def start(self) -> None:
        """start this auto. Any auto Tempo is running ends first, interrupted.
        Without the command scheduler this one starts fresh now, and each
        ``Tempo.update()`` runs one loop of it until it finishes. On a robot
        whose drivetrain is a commands2 subsystem, it schedules the auto's
        command instead."""
        from . import _direct_runs
        root = self._start_root()
        if root is self._direct_root:
            self._started_root = None
            _direct_runs.start(self, root)
            return
        from .wpi.setlist import Setlist
        _direct_runs.stop()
        through = getattr(root, "_through", None)
        if through is not None:
            through.let_go()
        self._scheduled(root)
        Setlist._scheduler(root)

    def _scheduled(self, root: Any) -> None:
        """make ``root``, which ``start()`` or ``schedule()`` is about to
        schedule, the run ``is_finished()`` and ``cancel()`` report on. A root
        already running is that run, since scheduling it again starts no
        other."""
        self._started_root = root
        self._started_after = root._starts - 1 if root._running else root._starts
        self._started_at = time.monotonic()

    def warmup(self) -> None:
        """build the runtimes and first plans the next ``start()`` runs while
        the robot is disabled, as a Setlist command's ``warmup()`` does. Call
        it every disabled loop with the selected auto; the next start adopts
        what it built. Does nothing while the auto runs."""
        self._start_root().warmup()

    def is_finished(self) -> bool:
        """whether this auto's latest run, begun by ``start()`` or
        ``schedule()``, has ended: it finished, or ``cancel()``,
        ``Tempo.stop()`` or the command scheduler ended it. False before the
        first run and while it runs."""
        root = self._started_root
        if root is not None:
            if root._running:
                return False
            if root._starts > self._started_after:
                return True
            from .wpi.setlist import Setlist
            return (not Setlist._scheduler_port.is_scheduled(root)
                    and time.monotonic() - self._started_at > _REFUSED_AFTER_S)
        from . import _direct_runs
        return _direct_runs.has_ended(self)

    def cancel(self) -> None:
        """end this auto's latest run, begun by ``start()`` or
        ``schedule()``, interrupted, and cancel the command its latest
        ``schedule()`` scheduled. Does nothing when neither runs."""
        from . import _direct_runs
        _direct_runs.cancel(self)
        started = self._started_root
        if started is not None:
            if started._running:
                _end_running(started)
            # a cancelled run has ended, one the scheduler never started included
            self._started_after = -1
        scheduled = self._scheduled_command
        if scheduled is not None:
            self._scheduled_command = None
            cancel = getattr(scheduled, "cancel", None)
            if callable(cancel):
                cancel()


def _holder(root: Any) -> Any:
    """the command the scheduler holds for ``root``: the chooser option running
    it (``tempo.wpi._auto_option``), else the root."""
    through = getattr(root, "_through", None)
    return root if through is None else through


def _end_running(root: Any) -> None:
    """end the run of ``root``: through the chooser option running it, which
    may sit inside a larger command the scheduler runs in its place, else by
    cancelling the root. A cancel made inside a scheduler loop lands as that
    loop ends."""
    through = getattr(root, "_through", None)
    if through is not None:
        through.let_go()
        return
    from .wpi.setlist import Setlist
    Setlist._scheduler_port.cancel(root)


def _reset_live_runs_for_testing() -> None:
    global _drives_begun
    _live_runs.clear()
    _drives_begun = 0


def _schedules_starts() -> bool:
    """whether ``start()`` schedules: the drivetrain Tempo drives is a
    commands2 subsystem."""
    from .wpi.setlist import Setlist
    return Setlist._drive_is_a_subsystem()
