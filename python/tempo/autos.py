"""``TempoAutos``: every named auto, and a stock WPILib chooser of them.

A named auto registers itself as it is made: ``Setlist.named("Two Piece")``, or a
route written ``Composer.named("Taxi").start_at(...)``. An unnamed Composer
never registers itself. An auto built again under its name is dropped when it
is the same, with hooks that are the same objects, the next time the registry
is read, a chooser is built or the disabled pre-planning loop runs. An auto
that is not the same is refused by a call made before Tempo has seen the
robot enabled. The robot loop raises nothing, and nothing raises once Tempo
has seen it: the clash is printed once for the name and the first auto keeps
the name. Autos
may live anywhere: module globals, constants, a class of their own::

    autos = TempoAutos.chooser()
    SmartDashboard.putData("Auto", autos)

    # command-based
    def autonomousInit(self):
        auto = autos.getSelected()
        if auto is not None:
            auto.schedule()

    # without the command scheduler
    def autonomousInit(self):
        auto = autos.getSelected()
        if auto is not None:
            auto.start()

    def robotPeriodic(self):
        Tempo.update()

    def disabledInit(self):
        Tempo.stop()

The chooser has no default unless one is given, so an empty selection runs
nothing. While the robot is disabled, the auto picked on it is pre-planned: its
route runtimes and plans are built in the background and kept up to date, and
picking another re-plans. The pre-planning runs on the loop that runs the
auto's ``start()`` root: ``Tempo.update()`` for a robot that runs autos without
the scheduler, the command scheduler's loop for one whose drivetrain is a
commands2 subsystem, where ``start()`` and ``schedule()`` run the same root.
Nothing else needs wiring.

Importing this module needs neither wpilib nor commands2; building a chooser
needs wpilib.
"""

from __future__ import annotations

import re
from typing import Any, Callable, List, Optional

from . import _auto_registry
from .auto import Auto

# register(auto) called with one argument.
_ONE_ARGUMENT = object()


class TempoAutos:
    """the registry of named autos and the choosers built from it."""

    class Filter:
        """which registered autos a chooser lists:
        ``lambda only: only.setlists().named("Comp.*")``."""

        def __init__(self, setlists: bool = False, composers: bool = False,
                     named: Optional["re.Pattern[str]"] = None) -> None:
            """a filter; ``chooser`` hands the callable an empty one to narrow.

            :param setlists: whether Setlists are kept
            :param composers: whether named Composers are kept
            :param named: a compiled pattern the whole name must match, or None
                for any name
            """
            self._setlists = setlists
            self._composers = composers
            self._named = named

        def setlists(self) -> "TempoAutos.Filter":
            """Setlists, and Composers too when ``composers()`` is also
            given.

            :returns: a new Filter that also keeps Setlists
            """
            return TempoAutos.Filter(True, self._composers, self._named)

        def composers(self) -> "TempoAutos.Filter":
            """named Composers, and Setlists too when ``setlists()`` is also
            given.

            :returns: a new Filter that also keeps named Composers
            """
            return TempoAutos.Filter(self._setlists, True, self._named)

        def named(self, regex: str) -> "TempoAutos.Filter":
            """autos whose whole name matches the regular expression
            ``regex``.

            :param regex: a ``re`` regular expression the whole name must match

            :returns: a new Filter that keeps only matching names
            """
            return TempoAutos.Filter(self._setlists, self._composers, re.compile(regex))

    def __init__(self) -> None:
        raise TypeError("TempoAutos is not instantiated; call its class methods")

    @staticmethod
    def register(name_or_auto: Any, auto: Any = _ONE_ARGUMENT) -> None:
        """``register(auto)`` registers ``auto`` under its own name: a
        Setlist's, or the name a Composer was given with ``named(...)``.
        Registering an auto that registered itself keeps it registered when
        auto-registration is turned off.

        ``register(name, auto)`` registers ``auto`` under ``name``, which
        replaces the name it registered itself under. An unnamed Composer
        registers this way.

        :param name_or_auto: the auto, when called with one argument; else the
            name the chooser shows and ``get`` finds
        :param auto: the auto to register under ``name_or_auto``
        """
        if auto is _ONE_ARGUMENT:
            auto, name_or_auto = name_or_auto, None
        if auto is None:
            raise ValueError("auto must not be None")
        _auto_registry.register(name_or_auto, auto)

    @staticmethod
    def auto_register(enabled: bool) -> None:
        """whether named autos register themselves; on by default. Turning it
        off removes every auto that registered itself, so it may come before
        or after the autos are made, but before a chooser is built.

        :param enabled: whether named autos register themselves as they are made
        """
        _auto_registry.auto_register(enabled)

    @staticmethod
    def chooser(default_or_only: Any = None) -> Any:
        """a ``wpilib.SendableChooser`` of registered autos (on RobotPy 2027, a
        ``tunables.Selectable``), in the order they registered.

        ``chooser()`` lists every one with no default; ``chooser(auto)``
        selects ``auto``, a registered one, by default; ``chooser(only)``,
        with ``only`` a callable such as
        ``lambda only: only.setlists().named("Comp.*")``, lists the autos the
        filter it returns keeps, with no default.

        :param default_or_only: None for every auto with no default, a
            registered ``Auto`` to select by default, or a callable that
            narrows the ``Filter`` it is handed

        :returns: a new chooser for robot code to publish
        """
        if default_or_only is None:
            return _auto_registry.chooser(None, _auto_registry.ALL)
        if isinstance(default_or_only, Auto):
            return _auto_registry.chooser(default_or_only, _auto_registry.ALL)
        if callable(default_or_only):
            made = default_or_only(TempoAutos.Filter())
            if not isinstance(made, TempoAutos.Filter):
                raise TypeError(
                    "[Tempo] a chooser filter returns the filter it was handed, narrowed;"
                    f" got {type(made).__name__}")
            return _auto_registry.chooser(None, _auto_registry.Filter(
                made._setlists, made._composers, made._named))
        raise TypeError(
            "[Tempo] chooser(...) takes a default Auto or a filter callable; got "
            f"{type(default_or_only).__name__}")

    @staticmethod
    def populate(chooser: Any) -> None:
        """add every registered Composer, Setlist and calibration routine to
        a chooser of commands robot code built, in the order they registered,
        beside its other options::

            autos = wpilib.SendableChooser()
            TempoAutos.populate(autos)
            autos.addOption("Drive forward", drive_forward)
            SmartDashboard.putData("Auto", autos)

            def getAutonomousCommand(self):
                return autos.getSelected()

        Autos registered later join as they register. An auto stays
        authorable until its option is scheduled or composed: on a robot, the
        pick is readied ahead of the first loop with a freeze that writing
        more of the auto undoes. The option picked while disabled is
        pre-planned, and the chooser's default and ``onChange`` listener stay
        robot code's. Populating a chooser again adds nothing twice.

        :param chooser: a ``wpilib.SendableChooser`` of commands, or on RobotPy
            2027 a ``tunables.Selectable``
        :raises ImportError: if no command framework is installed
        """
        _auto_registry.populate(chooser)

    @staticmethod
    def names() -> List[str]:
        """the registered names, in the order they registered.

        :returns: the registered names
        """
        return _auto_registry.names()

    @staticmethod
    def get(name: str) -> Optional[Auto]:
        """the auto registered under ``name``, or None.

        :param name: the name the auto registered under

        :returns: the auto, or None when no auto has that name
        """
        return _auto_registry.get(name)

    @staticmethod
    def all() -> List[Auto]:
        """every registered auto, in the order they registered.

        :returns: the registered autos
        """
        return _auto_registry.all_autos()

    @staticmethod
    def selected() -> Optional[Auto]:
        """the auto picked now, which Tempo pre-plans while disabled: the
        selection of the chooser picked on last, or what the ``pre_plan``
        supplier answers. None when nothing is picked.

        :returns: the picked auto, or None
        """
        return _auto_registry.selected()

    @staticmethod
    def pre_plan(pick: Callable[[], Optional[Auto]]) -> None:
        """pre-plan what ``pick`` answers while the robot is disabled, as a
        Tempo chooser's pick is: for a chooser robot code builds itself,
        ``TempoAutos.pre_plan(my_chooser.getSelected)``. Its pick warms
        whatever ``PlanningConfigs.warm_while_disabled`` says, since robot
        code asked for it.

        :param pick: answers the auto picked now, or None for none; read on the
            disabled loop
        """
        _auto_registry.pre_plan(pick)

    @staticmethod
    def reset_for_testing() -> None:
        """forget every auto, chooser and pick, and turn auto-registration
        back on: a test seam."""
        _auto_registry.reset_for_testing()
