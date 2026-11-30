"""marks the commands and sensors the Tempo editor offers by name.

Each marker returns what it is given, so a marked module-level name is an
ordinary command, factory or predicate everywhere else::

    intake = tempo_command(superstructure.intake())

    @tempo_command
    def score():
        return shooter.score()

    @tempo_sensor
    def has_piece() -> bool:
        return intake_subsystem.has_piece()

The variable or function name is the name generated code uses: a marked
command variable by name, a marked command function by calling it, a marked
sensor by passing it on as the condition a path or auto checks, such as a leg's
``end_when``. A rename is an error the first time the autos module loads. The
editor's import reads these markers from the source and offers module-level
names, the ones the generated autos can see.
"""

from __future__ import annotations

import functools
import inspect
import linecache
import sys
from typing import Any, Callable, TypeVar

_Supplier = TypeVar("_Supplier", bound=Callable[[], Any])


def _command_type() -> Any:
    try:
        import commands2  # type: ignore[import]
    except ImportError:
        return None
    return commands2.Command


def _applied_as_decorator() -> bool:
    """whether the marker's caller wrote it as `@marker` above a def rather than
    around a value. A decorator call reports its own `@` line on Python 3.11 and
    later and the `def` line on 3.10; with no source to read, the call counts as
    a decorator."""
    frame = sys._getframe(2)
    line = linecache.getline(frame.f_code.co_filename, frame.f_lineno).strip()
    return not line or line.startswith(("@", "def ", "async def "))


def _require_plain_def(function: Any, marker: str) -> None:
    if isinstance(function, (staticmethod, classmethod)):
        raise TypeError(
            f"{marker} marks a module-level def; a {type(function).__name__} sits in a "
            "class the generated autos cannot name")
    if inspect.iscoroutinefunction(function):
        raise TypeError(
            f"{marker} marks a def the autos call directly; "
            f"async def {getattr(function, '__name__', '')} returns a coroutine")


def _require_no_arguments(function: Callable[..., Any], marker: str) -> None:
    try:
        parameters = inspect.signature(function).parameters.values()
    except (TypeError, ValueError):
        return
    required = [p.name for p in parameters if p.default is p.empty
                and p.kind not in (p.VAR_POSITIONAL, p.VAR_KEYWORD)]
    if required:
        raise TypeError(
            f"{marker} marks a zero-argument function; "
            f"{getattr(function, '__name__', 'it')} takes {', '.join(required)}")


def tempo_command(command: Any) -> Any:
    """mark a command: a commands2 Command, returned unchanged, or, as a
    decorator, a zero-argument def that makes one. A marked def comes back
    wrapped so each call checks that it made a Command. The checks against
    commands2.Command run when RobotPy is installed."""
    command_type = _command_type()
    if command_type is not None and isinstance(command, command_type):
        return command
    _require_plain_def(command, "tempo_command")
    # only the decorator form marks a factory. A function passed in an assignment,
    # `intake = tempo_command(make_intake)`, is read by the editor as a command
    # value, so it is checked as one.
    if (inspect.isfunction(command) and command.__name__ != "<lambda>"
            and _applied_as_decorator()):
        _require_no_arguments(command, "tempo_command")

        @functools.wraps(command)
        def factory() -> Any:
            made = command()
            if command_type is not None and not isinstance(made, command_type):
                raise TypeError(
                    f"tempo_command function {getattr(command, '__name__', '')} made a "
                    f"{type(made).__name__}, not a commands2.Command")
            return made

        return factory
    if command_type is not None:
        raise TypeError(
            f"tempo_command marks a commands2.Command; got {type(command).__name__}")
    return command


def tempo_sensor(supplier: _Supplier) -> _Supplier:
    """return ``supplier`` unchanged, after checking it can be called. Works
    as a decorator on a zero-argument function or wrapped around a lambda."""
    _require_plain_def(supplier, "tempo_sensor")
    if not callable(supplier):
        raise TypeError(
            "tempo_sensor marks a zero-argument predicate; got "
            f"{type(supplier).__name__}")
    _require_no_arguments(supplier, "tempo_sensor")
    return supplier
