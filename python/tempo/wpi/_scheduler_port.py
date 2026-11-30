"""the command ownership operations Tempo performs on the scheduler, behind one
seam so tests can stand in for the scheduler. Mirrors the Java
``SchedulerPort``."""

from __future__ import annotations

from typing import Any, Callable, Dict, Optional

from .. import _wpi_compat
from .._command_base import Subsystem, name_of


# CommandScheduler.getInstance under this year's spelling, resolved on first
# use: a robot that runs its autos through ``Tempo.update()`` never reaches
# the scheduler and need not install commands2.
_instance: Optional[Callable[[], Any]] = None


def _scheduler() -> Any:
    """commands2's scheduler instance."""
    global _instance
    if _instance is None:
        import commands2  # type: ignore[import]
        _instance = getattr(commands2.CommandScheduler, _wpi_compat.spelled("get_instance"))
    return _instance()


def _call(snake: str, *args: Any) -> Any:
    """call the scheduler's ``snake`` method under this year's spelling."""
    return getattr(_scheduler(), _wpi_compat.spelled(snake))(*args)


class _LoopStart(Subsystem):
    """a subsystem that requires nothing and only marks the start of each
    scheduler loop: the scheduler runs every subsystem's periodic first in a
    loop, before it polls bindings or runs commands. Constructing it registers
    it with the scheduler."""

    def __init__(self, action: Callable[[], Any]) -> None:
        super().__init__()
        self._action = action
        # kept off LiveWindow, which lists every commands2 subsystem. robotpy
        # 2027.0.0a7 has neither LiveWindow nor SendableRegistry.
        try:
            from wpiutil import SendableRegistry  # type: ignore[import]
        except ImportError:
            return
        SendableRegistry.remove(self)

    def periodic(self) -> None:
        self._action()

    def getName(self) -> str:
        return "Tempo loop start"


class SchedulerPort:
    """the real commands2 scheduler."""

    def __init__(self) -> None:
        # one marker per action, so asking again registers the same subsystem.
        self._markers: Dict[Callable[[], Any], _LoopStart] = {}

    def is_scheduled(self, command: Any) -> bool:
        return _call("is_scheduled", command)

    def schedule(self, command: Any) -> None:
        _call("schedule", command)

    def cancel(self, command: Any) -> None:
        command.cancel()

    def requiring(self, subsystem: Any) -> Optional[Any]:
        """the scheduled command that requires ``subsystem``, or None."""
        return _call("requiring", subsystem)

    def default_command(self, subsystem: Any) -> Optional[Any]:
        """the default command registered for ``subsystem``, or None, as for a
        subsystem the scheduler does not know."""
        try:
            return _call("get_default_command", subsystem)
        except KeyError:
            # commands2 raises for an unregistered subsystem, where WPILib's
            # Java and C++ schedulers answer that it has none.
            return None

    def identity(self) -> Any:
        """the scheduler this port reaches, which a callback is registered with
        once."""
        return _scheduler()

    def on_command_end(self, action: Callable[[Any], Any]) -> None:
        """run ``action`` with every command that ends from now on, finished or
        interrupted."""
        _call("on_command_finish", action)
        _call("on_command_interrupt", action)

    def on_command_initialize(self, action: Callable[[Any], Any]) -> None:
        """run ``action`` with every command the scheduler starts from now
        on."""
        _call("on_command_initialize", action)

    def on_loop_start(self, action: Callable[[], Any]) -> None:
        """run ``action`` as every scheduler loop from now on starts, before
        any binding or command runs in it. Asked again with the same action, it
        stays registered once, and is registered again when the scheduler has
        dropped its subsystems. Without commands2 it raises ImportError before
        it builds anything."""
        _scheduler()
        marker = self._markers.get(action)
        if marker is None:
            marker = self._markers[action] = _LoopStart(action)
        # the scheduler drops the marker with every other subsystem when told
        # to, so it is registered each time; unregistering it first keeps that
        # silent.
        _call("unregister_subsystem", marker)
        _call("register_subsystem", marker)


REAL = SchedulerPort()


class _NoScheduler:
    """no scheduler: what a run ``Tempo.update()`` drives answers, whose route
    commands are never scheduled and run their hooks themselves."""

    def is_scheduled(self, command: Any) -> bool:
        return False

    def schedule(self, command: Any) -> None:
        raise RuntimeError("[Tempo] an auto run without the command scheduler cannot"
                           f" schedule '{name_of(command)}'")

    def cancel(self, command: Any) -> None:
        pass

    def requiring(self, subsystem: Any) -> Optional[Any]:
        return None

    def default_command(self, subsystem: Any) -> Optional[Any]:
        return None

    def identity(self) -> Any:
        return self

    def on_command_end(self, action: Callable[[Any], Any]) -> None:
        pass

    def on_command_initialize(self, action: Callable[[Any], Any]) -> None:
        pass

    def on_loop_start(self, action: Callable[[], Any]) -> None:
        pass


NONE = _NoScheduler()
