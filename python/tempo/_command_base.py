"""the command protocol Tempo's route classes are written against.

``Command``, ``Subsystem`` and ``InterruptionBehavior`` are commands2's when
RobotPy's command library is installed. Without it they are plain classes with
the methods Tempo's own classes call, so an auto runs through ``start()`` and
``Tempo.update()`` on a robot that never installs commands2.

RobotPy 2026 and 2027.0.0a6.post1 spell every commands2 method in camelCase
(``isFinished``, ``getRequirements``); 2027.0.0a7 spells them in snake_case
(``is_finished``, ``get_requirements``), and its scheduler calls only those.
Tempo's own classes are written in the camelCase spelling and carry both
through ``_wpi_compat.DualSpelling``, so either year's scheduler finds the
override. A command Tempo did not make carries only its own year's spelling, so
Tempo reads it under that spelling only, through the readers ``_wpi_compat``
defines and this module re-exports (:func:`finished`, :func:`requirements`, :func:`name_of`,
:func:`runs_when_disabled`, :func:`interruption`), never by calling a spelling
directly.
"""

from __future__ import annotations

import enum
from typing import Any

from . import _wpi_compat
from ._wpi_compat import DualSpelling, alias_spellings, resolve_snake
from ._wpi_compat import (  # noqa: F401 - the command readers, re-exported
    finished, name_of, requirements, runs_when_disabled)

try:
    import commands2 as _commands2  # type: ignore[import]
except ImportError:
    _commands2 = None

HAS_COMMANDS2 = _commands2 is not None


class _InterruptionBehavior(enum.Enum):
    """whether a running command gives way to one that needs its subsystems
    (``kCancelSelf``) or refuses it (``kCancelIncoming``)."""
    kCancelSelf = 0
    kCancelIncoming = 1


class _PlainCommand:
    """a command run by its owner's loop: initialize once, then execute and
    isFinished each loop, then end."""

    InterruptionBehavior = _InterruptionBehavior

    def __init__(self) -> None:
        self.requirements: set = set()
        self._name = type(self).__name__

    def addRequirements(self, *requirements: Any) -> None:
        self.requirements.update(requirements)

    def getRequirements(self) -> set:
        return self.requirements

    def getName(self) -> str:
        return self._name

    def setName(self, name: str) -> None:
        self._name = name

    def initialize(self) -> None:
        pass

    def execute(self) -> None:
        pass

    def isFinished(self) -> bool:
        return False

    def end(self, interrupted: bool) -> None:
        pass

    def runsWhenDisabled(self) -> bool:
        return False

    def getInterruptionBehavior(self) -> Any:
        return _InterruptionBehavior.kCancelSelf


class _PlainSubsystem:
    """a mechanism commands require."""

    def getName(self) -> str:
        return type(self).__name__


if _commands2 is not None:
    _BaseCommand: Any = _commands2.Command
    _BaseSubsystem: Any = _commands2.Subsystem
    InterruptionBehavior: Any = _commands2.Command.InterruptionBehavior
else:
    _BaseCommand = _PlainCommand
    _BaseSubsystem = _PlainSubsystem
    InterruptionBehavior = _InterruptionBehavior

#: the behavior of a command that gives way to an incoming one, and of one
#: that refuses it, under this year's member names.
CANCEL_SELF: Any = _wpi_compat.cancel_self(InterruptionBehavior)
CANCEL_INCOMING: Any = _wpi_compat.cancel_incoming(InterruptionBehavior)


class Command(_BaseCommand, DualSpelling):
    """the base of Tempo's commands: commands2's ``Command`` with both
    spellings of each method."""


class Subsystem(_BaseSubsystem, DualSpelling):
    """the base of Tempo's subsystems: commands2's ``Subsystem`` with both
    spellings of each method."""


alias_spellings(Command, base_too=True)
alias_spellings(Subsystem, base_too=True)


def is_command(value: Any) -> bool:
    """whether ``value`` is a command: a ``Command``, or an object with the
    command protocol (``initialize``, ``execute``, ``isFinished`` or
    ``is_finished``, ``end``)."""
    if isinstance(value, _BaseCommand):
        return True
    return (all(callable(getattr(value, name, None)) for name in ("initialize", "execute", "end"))
            and callable(resolve_snake(value, "is_finished")))


def interruption(command: Any) -> Any:
    """``command``'s interruption behavior; :data:`CANCEL_SELF` for an object
    that does not say."""
    get = resolve_snake(command, "get_interruption_behavior")
    return get() if callable(get) else CANCEL_SELF


def refuses_interruption(command: Any) -> bool:
    """whether ``command`` refuses an incoming command that needs its
    subsystems."""
    return _wpi_compat.is_cancel_incoming(interruption(command))
