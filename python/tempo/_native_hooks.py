"""the team's own callables as route hooks.

A plain callable is a hook that runs once at its moment (``Once``). A
``wait_until=`` callable on ``run_before`` or ``run_after`` holds the robot
still until it returns true (``Until``). ``run(0, 1, on_start, on_end)`` calls
``on_start`` as the hook starts and ``on_end`` as it ends (``Window``). Each is
a command, run by its route like any other hook command, that requires the
subsystems declared with it (``requirements=``, none by default), and it keeps
the callable it was made from as ``source``, which command-effect lookups fall
back on. A command passed is a command.

A plain callable that returns a command is a factory: the hook runs the command
it made to its end, holding only the subsystems declared with ``requirements=``.
One whose return annotation names a command, given no ``requirements=``, fails
the freeze, since its command is made only as it runs; a Setlist ``then`` step
and ``arrive_with`` are exempt. Python cannot tell an unannotated callable is a
factory before it runs, so one of those that makes a command needing a
subsystem not declared is refused as it runs. The hook refuses a made command
that requires the drivetrain, other than a ``then`` step's or an arrival's, or a
subsystem not declared.

Python cannot tell an action from a check before calling it: a plain callable
given to ``run_before``, ``run_after`` or ``then`` is an action, and one that
returns a bool prints once that it ran once; ``wait_until`` waits on a check.
A drive-free Setlist given as a hook runs its steps in place.
"""

from __future__ import annotations
from . import _console

import inspect
import math
import sys
from typing import Any, Callable, Optional

from ._wpi_compat import DualSpelling, finished, name_of, requirements as _requirements
from ._wpi_compat import resolve_snake

_MISSING = object()

# tests/fixtures/api/commandWorkflow.json, messages.waitTimeout
WAIT_TIMEOUT = "[Tempo] a waitUntil timeout must be finite and positive; got {value}"
# tests/fixtures/api/commandWorkflow.json, messages.boolAction
BOOL_ACTION = ("[Tempo] the {hook} action returned {value} and ran once; a check that"
               " waits is written {fix}")
# tests/fixtures/api/commandWorkflow.json, pythonOnly.fixes: each hook's check form.
BOOL_ACTION_FIXES = {
    "then": ".wait_until(check)",
    "run_before": "run_before(wait_until=check)",
    "run_after": "run_after(wait_until=check), or .wait_until(check) after a waypoint",
}
# tests/fixtures/api/runnableAcceptance.json, factoryMessages.drivetrain
FACTORY_DRIVES = ("[Tempo] the {hook} command factory made '{command}', which requires the"
                  " drivetrain its route drives; run that command as its own Setlist step")
# tests/fixtures/api/runnableAcceptance.json, factoryMessages.undeclaredAtFreeze.python
FACTORY_UNDECLARED = ("[Tempo] the {hook} command factory declares no subsystems, and its"
                      " command is made only as the hook runs, too late for the auto to hold"
                      " what it requires; pass the command itself, such as ss.shoot_command()"
                      " in place of ss.shoot_command, or declare the subsystems beside the"
                      " factory, such as {hook}(..., ss.shoot_command, requirements=[ss])")

# the hooks whose plain callables a team may mistake for checks.
_CHECK_LOOKALIKES = frozenset({"run_before", "run_after", "then"})

# the robot clock, in seconds, the Setlist runs read; the WPI layer installs it.
_hook_clock: Callable[[], float] = lambda: 0.0

# makes the hook a drive-free Setlist runs as; the WPI layer installs it.
_setlist_hook: Optional[Callable[[str, Any], Any]] = None


def set_hook_clock(clock: Callable[[], float]) -> None:
    """install the clock a timed wait reads."""
    global _hook_clock
    _hook_clock = clock


def set_setlist_hook(factory: Callable[[str, Any], Any]) -> None:
    """install the maker of a Setlist's hook command."""
    global _setlist_hook
    _setlist_hook = factory


# tests/fixtures/api/runnableAcceptance.json, autoFailure
AUTO_ENDED = ('[Tempo] the auto "{auto}" ended: {why}. The drivetrain is stopped and the'
              ' rest of the auto does not run')
AUTO_ENDED_NO_DRIVETRAIN = ('[Tempo] the auto "{auto}" ended: {why}. The rest of the auto'
                            ' does not run')
_REFUSAL_PREFIX = "[Tempo] "
HOOK_THREW = "its hook '{hook}' threw {error}"
THREW = "it threw {error}"


def note_failure(hook: Any, failure: BaseException) -> None:
    """remember on ``failure`` that ``hook`` raised it as it started or ran a
    loop, for the line its auto prints as it ends. The innermost hook keeps
    it: a hook that runs another names the one that raised."""
    if getattr(failure, "_tempo_hook", None) is not None:
        return
    try:
        failure._tempo_hook = name_of(hook)  # type: ignore[attr-defined]
    except Exception:  # noqa: BLE001 - a failure that takes no attribute stays unnamed
        pass


def auto_ended_line(auto: str, failure: BaseException, stopped: bool = True) -> str:
    """the console line of an auto that ended on ``failure``; ``stopped`` is
    whether the drivetrain was sent zero. One of Tempo's
    own refusals already says what to write instead and is quoted as it is;
    anything else is named with the hook that raised it, where a hook did, and
    its traceback follows."""
    text = str(failure)
    line = AUTO_ENDED if stopped else AUTO_ENDED_NO_DRIVETRAIN
    if text.startswith(_REFUSAL_PREFIX):
        return line.format(auto=auto, why=text[len(_REFUSAL_PREFIX):])
    error = f"{type(failure).__name__}: {text}"
    hook = getattr(failure, "_tempo_hook", None)
    why = (THREW.format(error=error) if hook is None
           else HOOK_THREW.format(hook=hook, error=error))
    import traceback
    trace = "".join(traceback.format_exception(
        type(failure), failure, failure.__traceback__)).rstrip()
    return line.format(auto=auto, why=why) + "\n" + trace


def is_setlist(value: Any) -> bool:
    return getattr(type(value), "_tempo_setlist", False) is True


def prepare_at_freeze(command: Any) -> None:
    """complete ``command`` for its auto's freeze, before anything reads what it
    requires: a factory annotated to return a command with nothing declared is
    refused, and a Setlist hook freezes its Setlist."""
    prepare = getattr(command, "prepare_at_freeze", None)
    if callable(prepare):
        prepare()
# the bound drivetrain's requirement, or None before one is bound; the WPI layer
# installs the lookup, since the core does not hold the drive binding.
_drive_requirement: Callable[[], Any] = lambda: None


def set_drive_requirement(lookup: Callable[[], Any]) -> None:
    """install the lookup of the bound drivetrain's requirement."""
    global _drive_requirement
    _drive_requirement = lookup


def _name(subsystem: Any) -> str:
    get = resolve_snake(subsystem, "get_name")
    return get() if callable(get) else str(subsystem)


def factory_refusal(verb: str, command: Any, declared: frozenset) -> Optional[str]:
    """why the ``verb`` hook may not run ``command``, the command its factory
    made, or None when it may: it requires the drivetrain, or a subsystem not in
    ``declared``."""
    requirements = list(_requirements(command))
    name = name_of(command)
    drive = _drive_requirement()
    # an arrive_with command takes the drivetrain over from its route, and a
    # Setlist step may drive when it declares the drivetrain.
    drives = verb == "arrive_with"
    if (verb != "then" and not drives and drive is not None
            and any(r is drive for r in requirements)):
        return FACTORY_DRIVES.format(hook=verb, command=name)
    undeclared = sorted(_name(r) for r in requirements
                        if r not in declared and not (drives and r is drive))
    if not undeclared:
        return None
    subsystems = ", ".join(undeclared)
    return (f"[Tempo] the {verb} command factory made '{name}', which requires {subsystems}"
            " that the hook did not declare; declare them beside the factory:"
            f" {verb}(factory, requirements=[{subsystems}])")


class _NativeHook(DualSpelling):
    """the command protocol over robot-code callables, requiring nothing."""

    name = "nativeHook"

    def __init__(self, source: Any, verb: str = "run",
                 requirements: frozenset = frozenset()) -> None:
        self.source = source
        self.verb = verb
        self.requirements = requirements

    def getRequirements(self) -> set:
        return set(self.requirements)

    def getName(self) -> str:
        return self.name

    def runsWhenDisabled(self) -> bool:
        return False

    def getInterruptionBehavior(self) -> Any:
        from ._command_base import CANCEL_SELF
        return CANCEL_SELF

    def initialize(self) -> None:
        pass

    def execute(self) -> None:
        pass

    def isFinished(self) -> bool:
        return True

    def end(self, interrupted: bool) -> None:
        pass

    def __repr__(self) -> str:
        return f"{self.name}({self.source!r})"


#: raised when an arrive_with factory makes no command, as Java's
#: ``NativeHooks`` raises for every command factory
FACTORY_MADE_NOTHING = "[Tempo] a hook's command factory made no command"

#: the name of a hook whose callable made a command, Java's ``NativeHooks``
#: name for a command factory
FACTORY_NAME = "commandFactory"


def returns_bool(source: Any) -> bool:
    """whether ``source``'s return annotation says ``bool``: a check, which a
    step would run once without waiting."""
    try:
        annotation = inspect.signature(source).return_annotation
    except (TypeError, ValueError):
        return False
    return annotation is bool or annotation == "bool"


def _returns_command(source: Any) -> bool:
    """whether ``source``'s return annotation names a command: a command class,
    or the string ``Command`` or ``commands2.Command``."""
    try:
        annotation = inspect.signature(source).return_annotation
    except (TypeError, ValueError):
        return False
    if annotation is inspect.Signature.empty:
        return False
    if isinstance(annotation, str):
        return annotation in ("Command", "commands2.Command")
    # commands2's own base, which a team's command class and a -> commands2.Command
    # annotation name; Tempo's Command is a subclass of it.
    from ._command_base import _BaseCommand
    return isinstance(annotation, type) and issubclass(annotation, _BaseCommand)


class Once(_NativeHook):
    """calls ``source`` once as it starts and is done; when ``source`` returns
    a command, runs that command to its end.

    It is named ``runOnce``, as a Java ``Runnable`` hook is, until ``source``
    returns a command; from then on it is named ``commandFactory``, as a Java
    ``Supplier`` hook is. A callable annotated to return a command is a factory
    from the freeze, and is refused there unless subsystems are declared; any
    other shows it is one only as it runs."""

    name = "runOnce"
    _made: Any = None
    _said_bool = False

    def prepare_at_freeze(self) -> None:
        """refuse a callable annotated to return a command with no subsystems
        declared: its command is made only as the hook runs, too late for the
        auto to hold what it requires. A Setlist step and an arrival are read
        as they run."""
        if (self.requirements or self.verb in ("then", "arrive_with")
                or not _returns_command(self.source)):
            return
        raise ValueError(FACTORY_UNDECLARED.format(hook=self.verb))

    def initialize(self) -> None:
        self._made = None
        from ._command_base import is_command
        made = self.source()
        if made is None or not is_command(made):
            # an arrival is driven by a command; an action alone cannot arrive
            if self.verb == "arrive_with":
                raise RuntimeError(FACTORY_MADE_NOTHING)
            if (isinstance(made, bool) and not self._said_bool
                    and self.verb in _CHECK_LOOKALIKES):
                self._said_bool = True
                _console.say(BOOL_ACTION.format(hook=self.verb, value=made,
                                         fix=BOOL_ACTION_FIXES[self.verb]), file=sys.stderr)
            return
        self.name = FACTORY_NAME
        refusal = factory_refusal(self.verb, made, self.requirements)
        if refusal is not None:
            raise RuntimeError(refusal)
        self._made = made
        made.initialize()

    def execute(self) -> None:
        if self._made is not None:
            self._made.execute()

    def isFinished(self) -> bool:
        return self._made is None or finished(self._made)

    def end(self, interrupted: bool) -> None:
        made, self._made = self._made, None
        if made is not None:
            made.end(interrupted)


class Until(_NativeHook):
    """done once ``source()`` returns true, checked every loop it runs, or,
    given ``timeout_s``, once that much time has passed on the auto's clock,
    whichever comes first. A timeout is not a failure: what follows runs either
    way."""

    name = "waitUntil"

    def __init__(self, source: Any, verb: str = "run",
                 requirements: frozenset = frozenset(),
                 timeout_s: float = math.nan) -> None:
        super().__init__(source, verb, requirements)
        self.timeout_s = timeout_s
        self._start_s = 0.0

    def initialize(self) -> None:
        if not math.isnan(self.timeout_s):
            self._start_s = _hook_clock()

    def isFinished(self) -> bool:
        return bool(self.source()) or (
            not math.isnan(self.timeout_s) and _hook_clock() - self._start_s >= self.timeout_s)


def until(check: Any, timeout: Any = None, verb: str = "wait_until") -> Until:
    """a wait on ``check``, bounded by ``timeout`` seconds when given."""
    if check is None:
        raise ValueError("[Tempo] a hook's wait check is required here; got none")
    if not is_plain_callable(check):
        raise TypeError("[Tempo] wait_until takes a callable returning a bool; got "
                        + type(check).__name__)
    if timeout is None:
        return Until(check, verb)
    if isinstance(timeout, bool) or not isinstance(timeout, (int, float)):
        raise TypeError("[Tempo] a waitUntil timeout is a number of seconds; got "
                        + type(timeout).__name__)
    seconds = float(timeout)
    if not math.isfinite(seconds) or seconds <= 0.0:
        raise ValueError(WAIT_TIMEOUT.format(value=seconds))
    return Until(check, verb, timeout_s=seconds)


class Window(_NativeHook):
    """calls ``on_start`` as it starts and ``on_end`` as it ends; it never
    finishes on its own."""

    name = "startEnd"

    def __init__(self, on_start: Callable[[], Any], on_end: Optional[Callable[[], Any]],
                 verb: str = "run", requirements: frozenset = frozenset()) -> None:
        super().__init__(on_start, verb, requirements)
        self.on_end = on_end

    def initialize(self) -> None:
        self.source()

    def isFinished(self) -> bool:
        return False

    def end(self, interrupted: bool) -> None:
        if self.on_end is not None:
            self.on_end()


def is_plain_callable(value: Any) -> bool:
    """whether ``value`` is a callable that is not a command."""
    from ._command_base import is_command
    return callable(value) and not is_command(value)


def declared(verb: str, requirements: Any) -> frozenset:
    """the subsystems a hook declares with ``requirements=``, none for None."""
    if requirements is None:
        return frozenset()
    if isinstance(requirements, (str, bytes)) or not hasattr(requirements, "__iter__"):
        raise TypeError(f"[Tempo] .{verb}(..., requirements=...) takes an iterable of"
                        f" subsystems; got {type(requirements).__name__}")
    values = tuple(requirements)
    if any(value is None for value in values):
        raise ValueError(f"[Tempo] .{verb}(..., requirements=...) takes subsystems; got None")
    return frozenset(values)


def hook(value: Any, verb: str = "run", requirements: Any = None) -> Any:
    """``value`` as a hook: a plain callable becomes a ``Once`` requiring the
    declared ``requirements``; a command, or anything else, is returned as it
    is, and declaring requirements beside a command is refused."""
    held = declared(verb, requirements)
    if is_setlist(value):
        if held:
            raise ValueError(f"[Tempo] .{verb}(..., requirements=...) declares what a"
                             " callable's command requires; a Setlist declares its own")
        return _setlist_hook(verb, value)
    if is_plain_callable(value):
        return Once(value, verb, held)
    if held:
        raise ValueError(f"[Tempo] .{verb}(..., requirements=...) declares what a callable's"
                         " command requires; a command passed declares its own")
    return value


def waiting_hook(verb: str, command: Any, wait_until: Any, requirements: Any = None) -> Any:
    """the hook ``run_before`` or ``run_after`` was given: ``command`` (a
    plain callable runs once) or ``wait_until`` as an ``Until``."""
    if wait_until is _MISSING or wait_until is None:
        if command is _MISSING:
            raise ValueError(f"[Tempo] .{verb}(...) takes a command, a callable or"
                             " wait_until=; got none")
        return hook(command, verb, requirements)
    if command is not _MISSING:
        raise ValueError(f"[Tempo] .{verb}(...) takes a command or wait_until=, not both")
    if not is_plain_callable(wait_until):
        raise TypeError("[Tempo] wait_until= takes a callable returning a bool; got "
                        + type(wait_until).__name__)
    return Until(wait_until, verb, declared(verb, requirements))


def during_hook(command: Any, on_end: Any = _MISSING, requirements: Any = None) -> Any:
    """the hook a ``run`` window was given: ``command`` (a plain callable runs
    once), or with ``on_end`` a ``Window`` over two callables."""
    if on_end is _MISSING:
        return hook(command, "run", requirements)
    for value in (command, on_end):
        if value is None and value is on_end:
            continue
        if not is_plain_callable(value):
            raise TypeError("[Tempo] .run(from, to, on_start, on_end) takes two callables; got "
                            + type(value).__name__)
    return Window(command, on_end, "run", declared("run", requirements))


def source_of(command: Any) -> Optional[Any]:
    """the callable a native hook was made from, or None for any other command."""
    return command.source if isinstance(command, _NativeHook) else None


def while_hook(command: Any, on_end: Any = None) -> Any:
    """the hook a ``run_while`` was given: a command, a drive-free Setlist, or a
    plain callable run each time the state comes to hold, with ``on_end`` run
    each time it stops holding."""
    if command is None:
        raise ValueError("[Tempo] a run's command is required here; got none")
    if is_setlist(command) or not is_plain_callable(command):
        if on_end is not None:
            raise TypeError("[Tempo] .run_while(condition, on_start, on_end) takes two"
                            " callables; got " + type(command).__name__)
        return hook(command, "run_while")
    if on_end is not None and not is_plain_callable(on_end):
        raise TypeError("[Tempo] .run_while(condition, on_start, on_end) takes two callables;"
                        " got " + type(on_end).__name__)
    return Window(command, on_end, "run_while")
