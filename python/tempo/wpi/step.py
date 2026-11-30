"""a step of a Setlist: a path run with its own commands.

group and branch verbs take a ``Composer`` path, a command, a plain callable
(run once), a ``Setlist``, ``Step.drive(path)`` or ``Step.to(target)`` as they are.
Mirrors the Java ``Step`` and ``DriveStep``.
"""

from __future__ import annotations

from typing import Any, Callable

from .. import _native_hooks
from ..composer import Composer
from ._run_commands import RunCommands

_LOCKED = "[Tempo] this step is already part of an auto; start a new Step.drive"


class DriveStep:
    """a path run with its own commands, for a group or a branch of a
    Setlist, made by :meth:`Step.drive`. Its commands mean what they mean
    after ``Setlist.drive(path)`` and belong to this run alone. A group or
    branch takes the step as it stands when it is passed, and once that verb
    succeeds the step takes no more commands; it can be passed again."""

    def __init__(self, path: Composer) -> None:
        """a run of ``path`` with no commands yet; :meth:`Step.drive` makes one.

        :param path: the path to drive
        :raises TypeError: if ``path`` is not a ``Composer``
        """
        if path is None:
            raise ValueError("[Tempo] a path is required here; got none")
        if not isinstance(path, Composer):
            raise TypeError(
                f"[Tempo] Step.drive(...) takes a Composer path; got {type(path).__name__}")
        self._path = path
        self._commands = RunCommands()
        self._locked = False

    def _authorable(self) -> RunCommands:
        if self._locked:
            raise RuntimeError(_LOCKED)
        return self._commands

    def _lock(self) -> None:
        """a Setlist verb took this step: it takes no more commands."""
        self._locked = True

    def at(self, n: int) -> "DriveStep":
        """scope the commands after this to the drive to waypoint ``n`` of the
        path, until the next ``at``. Waypoints count from 1 as the path editor
        numbers them; the start is not one.

        :param n: the waypoint, counted from 1; the start is not one

        :returns: this DriveStep, for chaining
        """
        self._authorable().at(n)
        return self

    def run_before(self, command: Any = _native_hooks._MISSING, *,
                   wait_until: Any = None,
                   requirements: Any = None) -> "DriveStep":
        """run ``command`` before the run (or before waypoint n's drive), and wait for it.
        A plain callable runs once; ``wait_until=check`` holds the robot still
        until ``check()`` returns true.

        :param command: the command, plain callable (run once) or drive-free Setlist to
            run; leave it out with ``wait_until``
        :param wait_until: zero-argument callable returning a bool; the robot holds
            still until it returns true
        :param requirements: the subsystems the command a callable returns requires, as
            an iterable

        :returns: this DriveStep, for chaining
        """
        commands = self._authorable()
        commands.run_before(_native_hooks.waiting_hook(
            "run_before", command, wait_until, requirements))
        return self

    def run(self, at: Any, *command: Any, requirements: Any = None) -> "DriveStep":
        """attach a command to the drive above, as ``Composer.run`` takes it:
        ``run(fraction, command)``, ``run(from, to, command)`` (or
        ``run(from, to, on_start, on_end)``) or ``run(condition, command)``.
        Fractions are of the path distance of the run (after ``at(n)``, the drive to waypoint n). Before any ``at(n)`` a
        condition is ``Condition.progress``, ``Condition.match_time``,
        ``Condition.when``, ``Condition.inside``, ``Condition.near`` or a
        combination of them.

        :param at: a fraction of distance along the run's path, 0 to 1; the
            window's start fraction for ``run(from, to, ...)``; or a ``Condition``
        :param command: the command, plain callable (run once) or drive-free
            Setlist to run; for a window, the end fraction (0 to 1) and then the
            command, or ``on_start`` and ``on_end`` callables
        :param requirements: the subsystems the command a callable returns requires, as
            an iterable

        :returns: this DriveStep, for chaining
        """
        from ..composer import _run_arguments
        commands = self._authorable()
        when, hook, end_fraction = _run_arguments(at, command, requirements)
        commands.run(when, hook, end_fraction)
        return self

    def run_after(self, command: Any = _native_hooks._MISSING, *,
                  wait_until: Any = None,
                  requirements: Any = None) -> "DriveStep":
        """run ``command`` once the run (or waypoint n's drive) arrives, and wait for it. A
        plain callable runs once; ``wait_until=check`` holds the robot still
        until ``check()`` returns true.

        :param command: the command, plain callable (run once) or drive-free Setlist to
            run; leave it out with ``wait_until``
        :param wait_until: zero-argument callable returning a bool; the robot holds
            still until it returns true
        :param requirements: the subsystems the command a callable returns requires, as
            an iterable

        :returns: this DriveStep, for chaining
        """
        commands = self._authorable()
        commands.run_after(_native_hooks.waiting_hook(
            "run_after", command, wait_until, requirements))
        return self

    def run_while(self, condition: Any, command: Any, on_end: Any = None) -> "DriveStep":
        """run ``command`` while ``condition`` holds, from the start of the
        run's drive (or waypoint n's drive) until the run ends, as
        ``Setlist.run_while`` runs it.

        :param condition: the state that runs the command while it holds
        :param command: the command or drive-free Setlist to run, or a plain
            callable run each time the condition comes to hold
        :param on_end: with a callable ``command``, a callable run each time the
            condition stops holding, and when the run ends while it holds

        :returns: this DriveStep, for chaining
        """
        self._authorable().run_while(condition, _native_hooks.while_hook(command, on_end))
        return self

    def end_when(self, check: Callable[[], bool]) -> "DriveStep":
        """end the run (or waypoint n's drive) early once ``check()`` is true.

        :param check: zero-argument callable returning a bool, read every loop;
            the run ends once it returns true

        :returns: this DriveStep, for chaining
        """
        self._authorable().end_when(check)
        return self

    def give_up_after(self, seconds: float) -> "DriveStep":
        """end the run (or waypoint n's drive) once it has driven for ``seconds``.

        :param seconds: how long the run may drive before it gives up, in
            seconds

        :returns: this DriveStep, for chaining
        """
        self._authorable().give_up_after(seconds)
        return self

    def run_on_failure(self, command: Any, *, requirements: Any = None) -> "DriveStep":
        """run ``command`` if the run (or waypoint n's drive) fails. A plain callable runs
        once.

        :param command: the command, plain callable (run once) or drive-free Setlist to
            run
        :param requirements: the subsystems the command a callable returns requires, as
            an iterable

        :returns: this DriveStep, for chaining
        """
        commands = self._authorable()
        commands.run_on_failure(_native_hooks.hook(command, "run_on_failure", requirements))
        return self


class Step:
    """the one factory for a Setlist step that is not already a path, a
    command or a Setlist."""

    @staticmethod
    def drive(path: Composer) -> DriveStep:
        """a path run with commands of its own, for a group or a branch; the
        same commands ``Setlist.drive(path)`` takes, written after this::

            .deadline(Step.drive(to_coral).at(1)
                          .run(Condition.progress(0.75), intake.deploy()),
                      superstructure.stow())

        :param path: the path to drive

        :returns: a new DriveStep that drives ``path``
        """
        return DriveStep(path)

    @staticmethod
    def to(target: Any, y: Any = None, heading: Any = None, bias: Any = None) -> DriveStep:
        """a drive from wherever the robot is to ``target``, for a group or a
        branch; the step ``Setlist.to(target)`` adds, with the same commands
        written after this, and the same forms of target::

            .deadline(Step.to(STATION).run(0.75, intake.deploy()),
                      superstructure.stow())

        :param target: the pose or point to drive to; a callable answering one,
            in the field frame; or the target's x, in meters, when ``y`` is given
        :param y: the target's y, in meters, with an x for ``target``
        :param heading: the heading to arrive facing, in radians or a
            ``Rotation2d``, with ``y``; None for no heading required
        :param bias: the curve's direction and reach at the target, or None

        :returns: a new DriveStep that drives to ``target``
        """
        return DriveStep(Composer._startless().to(target, y, heading, bias))
