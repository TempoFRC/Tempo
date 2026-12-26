"""the autos ``TempoAutos`` knows by name, the choosers built from them, and the
pick Tempo pre-plans while the robot is disabled. The twin of Java's
``AutoRegistry``.

A named auto registers itself as it is made: a ``Setlist`` through its
constructor, a ``Composer`` through the start methods of
``Composer.named(...)``. Registration by hand marks an entry as kept, so
turning auto-registration off removes only what registered itself. A name
holds one auto: the same auto again is ignored, and a different one is
compared by content. An auto made under a name another holds waits on a
pending list, listed nowhere, until the registry is next read (``names``,
``get``, ``all``, a chooser, ``pre_plan``, a disabled pre-planning loop) or
both autos have frozen. A read drops the same content. Different content is
refused by raising only from a call robot code makes before the robot is
first enabled, where it is seen as the robot starts up. A pre-planning loop
never raises, and nothing raises once the robot has been enabled, since that
would end the robot program:
the clash is printed once for the name, the pending auto is dropped and the
first auto keeps the name. Comparing freezes both autos, so it waits for those
reads, never for one auto to freeze while the other may still be authored. A
freeze that finds different content prints the clash the same way and leaves
the auto pending, and an enabled loop compares nothing. An auto on a chooser
keeps its name.

Pre-planning follows one pick: the selection of the chooser that changed last,
or of the newest chooser, or what a ``pre_plan`` supplier answers. While the
robot is disabled each loop warms the root that pick's ``start()`` runs, as
its ``warmup()`` does, on the loop that runs that root: ``Tempo.update()``
warms a root run without the scheduler, and the command scheduler's loop the
root a robot whose drivetrain is a commands2 subsystem schedules, which is the
root ``schedule()`` runs too. The root is pinned in the warm selection, so it
never goes stale; a new pick unpins the old one, whose warmed state then frees
as any deselected auto's does. Enabling unpins it and leaves
the warmed state for the auto's start to adopt. A chooser's pick is warmed
only where ``PlanningConfigs.warm_while_disabled`` is on; a ``pre_plan``
supplier's pick is warmed whatever it says, since robot code asked for it. A pick that fails to pre-plan
is reported once and tried again about once a second. Only a Setlist or a Composer
warms; any other auto is listed and picked without pre-planning. Once the pick
is pre-planned, each later loop that warms it freezes and builds ahead one of
the autos registered before the first pre-planning loop, so a first pick of
that auto never freezes on its loop.

Nothing here imports robotpy at module scope: a robot without commands2 imports
``tempo`` and registers autos all the same.
"""

from __future__ import annotations
from . import _console

import re
import sys
import threading
import time
import weakref
from typing import Any, Callable, Dict, List, Optional

from . import _background
from . import _loop_alliance
from . import _wpi_compat
from ._build_inputs import keying

# the refusals and notices every binding gives, from
# tests/fixtures/api/autoRegistry.json.
DUPLICATE_NAME = ('[Tempo] two different autos are named "{name}"; build it once or rename'
                  ' one')
DUPLICATE_NAME_KEPT = ('[Tempo] two different autos are named "{name}"; the first one keeps the'
                       ' name. Build the auto once or rename one')
UNNAMED = ("[Tempo] this auto has no name; start the Composer with Composer.named(...) or register it"
           " with a name")
BLANK_NAME = "[Tempo] an auto name must not be blank"
DEFAULT_NOT_REGISTERED = "[Tempo] a chooser's default must be a registered auto"
AUTO_REGISTER_AFTER_CHOOSER = ("[Tempo] auto registration was turned off after a chooser was"
                               " built; turn it off before building one")
PRE_PLAN_FAILED = '[Tempo] could not pre-plan the auto "{name}": {reason}'
RENAMED_AFTER_CHOOSER = ('[Tempo] the auto "{name}" is already on a chooser; give it its'
                         ' final name before building one')
NO_COMMAND_FRAMEWORK = "[Tempo] no command framework is installed; use TempoAutos.chooser()"
POPULATED_TEMPO_CHOOSER = ("[Tempo] populate takes a chooser of commands; this one came from"
                           " TempoAutos.chooser() and already lists the autos")

# how long a pick whose pre-planning failed waits before it is tried again.
RETRY_S = 1.0


class Warmer:
    """warms an auto's root for one start style, pinned; installed by
    ``tempo.wpi.setlist``."""

    def warm(self, auto: Any, from_update: bool) -> bool:
        """warm and pin the root ``auto``'s ``start()`` runs, when the loop
        ``from_update`` names runs that root: ``Tempo.update()`` when True,
        the scheduler's loop when False. Returns whether this loop warmed
        it."""
        raise NotImplementedError

    def unpin_all(self) -> None:
        """unpin every root pinned for pre-planning, leaving what they
        warmed."""
        raise NotImplementedError

    def on_scheduler_loop(self, action: Callable[[], Any]) -> None:
        """run ``action`` as each loop of the scheduler autos are scheduled on
        starts."""
        raise NotImplementedError

    def prebuild(self, auto: Any, one_route: bool = False) -> None:
        """build the runtimes of the run ``auto``'s start begins, with no
        plans, on the background helper, and again after each of its runs.
        Only for a frozen auto. With ``one_route``, hand over the build of the
        first route that needs one and leave the others."""
        raise NotImplementedError

    def freeze(self, auto: Any) -> None:
        """freeze ``auto``, a Setlist or a Composer, as its first pre-plan
        would; any other auto has nothing to freeze. A registered auto's
        freeze builds its runtimes ahead (:func:`frozen`)."""
        raise NotImplementedError

    def pre_planned(self, auto: Any) -> bool:
        """whether the pre-planning of the root ``warm`` warms for ``auto`` is
        complete. An auto Tempo did not build never is."""
        raise NotImplementedError

    def bound(self) -> bool:
        """whether the drivetrain the warmed autos drive is bound."""
        return False

    def warm_ahead(self, auto: Any) -> None:
        """warm the root ``auto``'s start runs as its pre-planning would,
        without pinning it or counting it as a command robot code warms. Only
        for a frozen auto."""

    def refresh_prebuilt(self, auto: Any) -> bool:
        """hand the background helper one build, with no plans, of a route of
        the run ``auto``'s start begins that holds no runtime, or one resolved
        for an alliance since changed. Only for an auto built ahead; never
        freezes. Returns whether a build was handed over."""
        raise NotImplementedError


class Filter:
    """which autos a chooser lists. Setlists and Composers together accept
    either; ``named`` matches the whole name."""

    def __init__(self, setlists: bool = False, composers: bool = False,
                 named: Optional["re.Pattern[str]"] = None) -> None:
        self.setlists = setlists
        self.composers = composers
        self.named = named

    def accepts(self, name: str, auto: Any) -> bool:
        if self.setlists or self.composers:
            from .composer import Composer
            setlist_module = sys.modules.get("tempo.wpi.setlist")
            is_setlist = setlist_module is not None and isinstance(auto, setlist_module.Setlist)
            is_composer = isinstance(auto, Composer)
            if not ((self.setlists and is_setlist) or (self.composers and is_composer)):
                return False
        return self.named is None or self.named.fullmatch(name) is not None


ALL = Filter()


class _Entry:
    def __init__(self, auto: Any, kept: bool) -> None:
        self.auto = auto
        # registered by hand: auto-registration turned off keeps it.
        self.kept = kept


class _Pending:
    """an auto made under a name a different auto holds, waiting to be
    compared with it."""

    def __init__(self, name: str, auto: Any, kept: bool) -> None:
        self.name = name
        self.auto = auto
        self.kept = kept
        # whether a freeze found it differs and reported so.
        self.reported = False


class _Chooser:
    def __init__(self, chooser: Any, ops: Any, filter: Filter) -> None:
        self.chooser = chooser
        self.ops = ops
        self.filter = filter
        self.options: List[str] = []

    def offer(self, name: str, auto: Any) -> None:
        if self.filter.accepts(name, auto) and name not in self.options:
            self.options.append(name)
            self.ops.add_option(name, auto)


class _Populated(_Chooser):
    """a chooser of commands robot code made, given one option per auto by
    :func:`populate`. WPILib choosers keep one change listener, which stays
    robot code's, so the pick is read from the selection instead."""

    def __init__(self, chooser: Any, ops: Any, option_type: Any) -> None:
        super().__init__(chooser, ops, ALL)
        self.option_type = option_type
        self.commands: Dict[str, Any] = {}

    def offer(self, name: str, auto: Any) -> None:
        if name in self.options or not self.option_type.runs(auto):
            return
        option = self.option_type(name, auto)
        self.commands[name] = option
        self.options.append(name)
        self.ops.add_option(name, option)

    def pick(self) -> Any:
        """the auto behind the selected option; None for a command that is
        not Tempo's."""
        selected = self.ops.get_selected()
        return selected.auto if isinstance(selected, self.option_type) else None


def _robot_disabled() -> bool:
    return _wpi_compat.robot_disabled()


_lock = threading.RLock()
_entries: Dict[str, _Entry] = {}
_pending: List[_Pending] = []
# set while pending autos are compared: comparing freezes them, and a freeze
# asks for a comparison of its own.
_resolving = False
# whether the robot has been seen enabled since the program started; never
# cleared.
_enabled_once = False
# the names whose clash the console has printed.
_reported_names: set = set()
# who compares the pending autos (:func:`_resolve`).
_AT_FREEZE, _ON_LOOP, _BY_CALL = "freeze", "loop", "call"
_choosers: List[_Chooser] = []
# the name each auto was made with, registered or not.
_own_names: "weakref.WeakKeyDictionary[Any, str]" = weakref.WeakKeyDictionary()
_auto_register = True
_warmer: Optional[Warmer] = None
_disabled: Callable[[], bool] = _robot_disabled

# the pick Tempo pre-plans and where it comes from.
_source: Optional[Callable[[], Any]] = None
# whether _source is a supplier robot code handed to pre_plan, which warms its
# pick whatever PlanningConfigs.warm_while_disabled says; a chooser's pick
# follows the setting.
_explicit_source = False
_pinned: Any = None
# the pick whose pre-planning failed and when, which is tried again after
# RETRY_S.
_failed: Any = None
_failed_at = 0.0
# the pick the last pre-planning loop warmed.
_warmed_pick: Any = None
_clock: Callable[[], float] = time.monotonic


def _scheduler_tick() -> None:
    tick(from_update=False)


# work a loop left for the next one, run as that loop's pre-planning starts
_next_loop: List[Callable[[], None]] = []


def on_next_loop(work: Callable[[], None]) -> None:
    """run ``work`` as the next robot loop's pre-planning starts
    (:func:`tick`), on that loop: what the loop an auto ends on would
    otherwise do for the auto's next run."""
    with _lock:
        _next_loop.append(work)


def _run_next_loop_work() -> None:
    with _lock:
        if not _next_loop:
            return
        due = list(_next_loop)
        _next_loop.clear()
    for work in due:
        try:
            work()
        except Exception as failure:  # noqa: BLE001 - one loop's leftover never ends the loop
            _console.say(f"[Tempo] preparing the next run failed: {failure}", file=sys.stderr)


def install_warmer(warmer: Warmer) -> None:
    """install the root warmer; ``tempo.wpi.setlist`` calls this once as it
    loads."""
    global _warmer
    if warmer is None:
        raise ValueError("warmer must not be None")
    with _lock:
        _warmer = warmer


def _require_name(name: Any) -> str:
    if name is None or not isinstance(name, str) or not name.strip():
        raise ValueError(BLANK_NAME)
    return name


def declared(name: str, auto: Any) -> None:
    """``auto`` was made with ``name``: register it unless auto-registration
    is off or it is already registered by hand."""
    _require_name(name)
    with _lock:
        if not _auto_register or _has_kept_name(auto):
            _own_names[auto] = name
            return
        _add(name, auto, False)
        _own_names[auto] = name


def register(name: Optional[str], auto: Any) -> None:
    """register ``auto`` by hand under ``name``, or under the name it was made
    with when ``name`` is None. A name given here replaces the name it
    registered itself under."""
    if auto is None:
        raise ValueError("auto must not be None")
    with _lock:
        if name is None:
            name = _own_name(auto)
            if name is None:
                raise ValueError(UNNAMED)
        _require_name(name)
        existing = _entries.get(name)
        if existing is not None and existing.auto is auto:
            existing.kept = True
            return
        dropped = [n for n, e in _entries.items() if e.auto is auto and not e.kept]
        for other in dropped:
            _require_unlisted(other)
        for other in dropped:
            del _entries[other]
        _pending[:] = [p for p in _pending if not (p.auto is auto and not p.kept)]
        _add(name, auto, True)


def auto_register(enabled: bool) -> None:
    """turn auto-registration on or off; off removes every auto that
    registered itself."""
    global _auto_register
    with _lock:
        if not enabled:
            for name, entry in _entries.items():
                if entry.kept:
                    continue
                if any(name in chooser.options for chooser in _choosers):
                    raise RuntimeError(AUTO_REGISTER_AFTER_CHOOSER)
            for name in [n for n, e in _entries.items() if not e.kept]:
                del _entries[name]
            _pending[:] = [p for p in _pending if p.kept]
        _auto_register = bool(enabled)


def names() -> List[str]:
    _resolve()
    with _lock:
        return list(_entries)


def get(name: str) -> Any:
    _resolve()
    with _lock:
        entry = _entries.get(name)
        return None if entry is None else entry.auto


def all_autos() -> List[Any]:
    _resolve()
    with _lock:
        return [entry.auto for entry in _entries.values()]


def frozen(auto: Any = None) -> None:
    """an auto has frozen: compare every pending auto whose pair has both
    frozen. Cheap while nothing is pending. A freeze may come from a running
    auto, so a clash found here is printed once for the name and the auto
    stays pending for the next read or pre-planning loop. A registered ``auto``
    builds its runtimes ahead of its runs, once. A step ahead of a pick
    compares nothing, since robot code never asked for its freeze."""
    from . import _ahead as steps
    if _pending and not steps.in_step():
        _resolve(_AT_FREEZE)
    if auto is None or id(auto) in _prebuilt:
        return
    with _lock:
        installed = _warmer
        if not any(entry.auto is auto for entry in _entries.values()):
            return
    _prebuild(installed, auto)


# the autos built ahead of their runs, by identity; each root builds again
# after each of its runs.
_prebuilt: Dict[int, Any] = {}
# the autos registered when the first pre-planning loop ran, in registration
# order, that later loops have yet to freeze and build ahead of their pick;
# None until that loop. An auto registered later freezes as it is picked, since
# robot code may still be writing it.
_ahead: Optional[List[Any]] = None
# set on the thread running a freeze ahead of a pick, whose build a later loop
# starts; a freeze on any other thread builds as it always does.
_deferring = threading.local()


# whether an auto built ahead may hold a route with no runtime, or one
# resolved for an alliance since changed: set as a route drops what it built
# and as the alliance source answers anew, cleared once a pass finds nothing to
# build again (_refresh_one_ahead). The answer it last saw is kept beside it.
_refresh_due = True
_refresh_alliance: Any = None


def refresh_due() -> None:
    """a route dropped what it built ahead: the next loop with room looks for
    a route to build again."""
    global _refresh_due
    _refresh_due = True


def prebuild_all() -> None:
    """build the runtimes of every registered auto that is frozen ahead of
    its runs, with no plans, so a start nobody warmed adopts them: Tempo calls
    this as it is configured. An auto frozen later is built as it freezes."""
    with _lock:
        installed = _warmer
        autos = [entry.auto for entry in _entries.values()]
    for auto in autos:
        _prebuild(installed, auto)


def _prebuild(installed: Optional[Warmer], auto: Any, one_route: bool = False) -> None:
    """build ``auto``'s runtimes ahead of its runs where it is frozen and its
    drivetrain is bound; an auto that cannot be built now is built by its
    warm-up or its start instead. Nothing is built ahead where the config
    turns warming while disabled off. With ``one_route``, for a robot loop,
    one route's build is handed over and :func:`_refresh_one_ahead` hands over
    the others, one per loop."""
    from . import _fingerprint
    if installed is None or not warms_while_disabled() or getattr(_deferring, "on", False):
        return
    try:
        if _fingerprint.is_frozen(auto):
            # marked first: building an auto ahead can freeze it again, which
            # asks for this build once more.
            with _lock:
                _prebuilt[id(auto)] = auto
            installed.prebuild(auto, one_route)
            if one_route:
                refresh_due()
    except Exception:  # noqa: BLE001 - its warm-up or start builds what it needs
        pass


# the pick robot init readied ahead of the first loop (:func:`ready_ahead`)
_readied: Any = None
# readies a pick ahead off robot hardware too; tests only
_ready_anywhere = False
# the longest robot init waits for a readied pick's builds and plans
READY_WAIT_S = 3.0
READY_POLL_S = 0.02


def ready_ahead() -> None:
    """pre-plan the pick before the first robot loop, once Tempo is
    configured, the drivetrain bound and a chooser or ``pre_plan`` source set,
    whichever of those comes last: freeze it, compile the root its start
    runs, build that root's runtimes and plans, and take them in, as the first
    disabled loops would. Robot code calls those three in robot init, which
    has no loop deadline; on a roboRIO the first loop that froze and compiled
    the pick took 20 ms with ``Tempo.update()`` and 39 ms through the command
    scheduler, and the loops that took its builds and plans in 4 to 7 ms more
    (2026-11-04). A throwaway route command runs first
    (``tempo._route_warmup``), so the auto's first loops run code the
    interpreter has already specialized. The freeze is a step ahead of the
    pick (``tempo._ahead``),
    so robot code that authors the auto afterward undoes it, and the first
    loop's pick makes it robot code's. Robot init waits up to
    :data:`READY_WAIT_S` for the helpers and the planning workers, since a
    build's Python on a helper takes the GIL from the loop beside it. Robot
    hardware only, as Java's boot warm-up; never raises."""
    global _readied
    from . import _ahead as steps, _fingerprint, _planning_mode
    with _lock:
        current, installed, disabled = _source, _warmer, _disabled
        explicit = _explicit_source
    if current is None or installed is None:
        return
    try:
        if not (_ready_anywhere or _planning_mode.on_real_robot()):
            return
        if not _tempo().is_ready() or not installed.bound():
            return
        if not (explicit or warms_while_disabled()) or not disabled():
            return
        pick = current()
        if pick is None or pick is _readied:
            return
        _readied = pick
        from . import _route_warmup
        _route_warmup.run_once()
        deadline = time.monotonic() + READY_WAIT_S
        with keying(), steps.stepping():
            installed.freeze(pick)
            if id(pick) not in _prebuilt:
                _prebuild(installed, pick)
            if not _fingerprint.is_frozen(pick):
                # an auto Tempo did not build has nothing to pre-plan
                return
            # warmed every loop period, as disabled loops would: each call
            # takes in what landed, asks for the plans that follow on and
            # builds the path and zones the run's first loop logs
            while True:
                installed.warm_ahead(pick)
                if time.monotonic() >= deadline or (
                        _background.idle() and installed.pre_planned(pick)):
                    break
                time.sleep(READY_POLL_S)
        while time.monotonic() < deadline and not _background.idle():
            time.sleep(READY_POLL_S)
    except Exception:  # noqa: BLE001 - the first loop's pick freezes and reports it
        return


def _resolve(how: str = _BY_CALL) -> None:
    """compare each pending auto with the one holding its name: the same
    content is dropped. Different content is refused by raising only for
    ``_BY_CALL``, the calls robot code makes, until the robot is first enabled
    (:func:`_seen_enabled`): a raise there is seen as the robot starts up. A
    pre-planning loop (``_ON_LOOP``), and a call once the robot has been
    enabled, raise nothing, since a raise out of the robot loop or out of
    ``disabledInit`` between autonomous and teleop ends the robot program:
    they print the clash once
    for the name, drop the pending auto and leave the name with the first.
    Both freeze autos to compare them, and where nothing raises an auto that
    cannot freeze counts as different. A freeze (``_AT_FREEZE``) compares only
    pairs that have both frozen, so nothing freezes here, prints a clash the
    same way and leaves the auto pending. Fingerprints are taken outside the
    lock, since taking one may freeze an auto."""
    global _resolving
    _seen_enabled()
    with _lock:
        if not _pending or _resolving:
            return
        _resolving = True
    at_freeze = how == _AT_FREEZE
    try:
        skipped: List[_Pending] = []
        while True:
            with _lock:
                waiting = next((p for p in _pending
                                if not any(p is s for s in skipped)), None)
                if waiting is None:
                    return
                holder = _entries.get(waiting.name)
                if holder is None:
                    _pending.remove(waiting)
                    _add(waiting.name, waiting.auto, waiting.kept)
                    continue
                if holder.auto is waiting.auto:
                    _pending.remove(waiting)
                    holder.kept = holder.kept or waiting.kept
                    continue
                if at_freeze and (waiting.reported or not (
                        _robot_frozen(holder.auto) and _robot_frozen(waiting.auto))):
                    skipped.append(waiting)
                    continue
            if how == _ON_LOOP or _seen_enabled():
                try:
                    differs = _differ(holder.auto, waiting.auto)
                except Exception:  # noqa: BLE001 - an auto that cannot freeze is not the holder
                    differs = True
            else:
                # before the first enable a freeze that fails says why to robot init
                differs = _differ(holder.auto, waiting.auto)
            refuse = differs and how == _BY_CALL and not _seen_enabled()
            with _lock:
                if differs and at_freeze:
                    skipped.append(waiting)
                    waiting.reported = True
                else:
                    if waiting in _pending:
                        _pending.remove(waiting)
                    if refuse:
                        raise RuntimeError(DUPLICATE_NAME.format(name=waiting.name))
                    if not differs and waiting.kept and _entries.get(waiting.name) is holder:
                        holder.kept = True
                report = differs and waiting.name not in _reported_names
                if report:
                    _reported_names.add(waiting.name)
            if report:
                _console.say(DUPLICATE_NAME_KEPT.format(name=waiting.name), file=sys.stderr)
    finally:
        with _lock:
            _resolving = False


def _differ(held: Any, made: Any) -> bool:
    """whether the auto holding a name and the one made under it would run
    differently."""
    from . import _fingerprint
    first = _fingerprint.of(held)
    return first is None or first != _fingerprint.of(made)


def _seen_enabled() -> bool:
    """whether the robot has been enabled since the program started, as far
    as the registry has seen: it looks on every robot loop, as an auto is made
    under a taken name, at a freeze and at each call that reads the registry,
    and a route or auto that starts says so (:func:`auto_started`)."""
    global _enabled_once
    if not _enabled_once and not _robot_is_disabled():
        _enabled_once = True
    return _enabled_once


def auto_started() -> None:
    """a route or an auto of robot code's is starting, which only an enabled
    robot does: the robot counts as enabled once from here on. A robot whose
    own chooser picks its autos and that never calls ``Tempo.update()`` runs
    no pre-planning loop to see it enabled."""
    global _enabled_once
    _enabled_once = True


def _robot_is_disabled() -> bool:
    """whether the robot is disabled; True where the driver station cannot be
    read."""
    with _lock:
        disabled = _disabled
    try:
        return bool(disabled())
    except Exception:  # noqa: BLE001 - no driver station to read is not an enabled robot
        return True


def _robot_frozen(auto: Any) -> bool:
    """whether ``auto`` is frozen by robot code's own use, not only by a step
    ahead of a pick (``tempo._ahead``)."""
    from . import _ahead as steps, _fingerprint
    return _fingerprint.is_frozen(auto) and not steps.is_ahead(auto)


def forget_built(autos: List[Any]) -> None:
    """``autos`` were unfrozen after a step ahead of their pick froze them:
    their next freeze builds them ahead again."""
    with _lock:
        for auto in autos:
            if _prebuilt.get(id(auto)) is auto:
                del _prebuilt[id(auto)]


def _sendable_chooser() -> Any:
    from . import _wpi_compat
    return _wpi_compat.sendable_chooser()


def chooser(default: Any, filter: Filter) -> Any:
    """a stock chooser of every registered auto ``filter`` accepts, in
    registration order, with ``default`` selected when given. It lists autos
    registered later as they register, and picking one while disabled
    pre-plans it."""
    global _source, _explicit_source
    from . import _wpi_compat
    if filter is None:
        raise ValueError("filter must not be None")
    _resolve()
    made = _sendable_chooser()
    ops = _wpi_compat.chooser_ops(made)
    known = _Chooser(made, ops, filter)
    with _lock:
        if default is not None:
            default_name = name_of(default)
            if default_name is None:
                raise ValueError(DEFAULT_NOT_REGISTERED)
            known.options.append(default_name)
            ops.set_default_option(default_name, default)
        for name, entry in _entries.items():
            known.offer(name, entry.auto)
        _choosers.append(known)
        _source = ops.get_selected
        _explicit_source = False
    ops.on_change(_picked)
    _watch_scheduler_loop()
    ready_ahead()
    return made


def populate(made: Any) -> None:
    """add one command per registered Composer, Setlist and calibration routine
    to ``made``, a chooser of commands robot code built, in registration order.
    Autos registered later join as they register. Robot code's autos stay
    authorable: it skips the comparison of pending autos, which freezes them,
    and :func:`ready_ahead` readies the pick with a step's freeze, which
    authoring the auto undoes. The selection is pre-planned as a Tempo
    chooser's is, and the chooser's default and change listener stay robot
    code's."""
    global _source, _explicit_source
    from ._command_base import HAS_COMMANDS2
    if not HAS_COMMANDS2:
        raise ImportError(NO_COMMAND_FRAMEWORK)
    if made is None:
        raise ValueError("chooser must not be None")
    from .wpi._auto_option import AutoOption
    ops = _wpi_compat.chooser_ops(made)
    with _lock:
        known = next((entry for entry in _choosers if entry.chooser is made), None)
        if known is not None and not isinstance(known, _Populated):
            raise TypeError(POPULATED_TEMPO_CHOOSER)
        if known is None:
            known = _Populated(made, ops, AutoOption)
            _choosers.append(known)
        for name, entry in _entries.items():
            known.offer(name, entry.auto)
        _source = known.pick
        _explicit_source = False
    _watch_scheduler_loop()
    ready_ahead()


def pre_plan(pick: Callable[[], Any]) -> None:
    """pre-plan what ``pick`` answers while disabled: a chooser Tempo did not
    build. Its pick warms whatever ``PlanningConfigs.warm_while_disabled``
    says."""
    global _source, _explicit_source
    if pick is None or not callable(pick):
        raise ValueError("pick must be a callable that answers an auto or None")
    _resolve()
    with _lock:
        _source = pick
        _explicit_source = True
    _watch_scheduler_loop()
    ready_ahead()


def selected() -> Any:
    """the auto Tempo pre-plans: the current pick, or None when there is
    none."""
    with _lock:
        current = _source
    return None if current is None else current()


def warms_while_disabled() -> bool:
    """whether the active config has Tempo build registered autos ahead and
    warm the pick while disabled (``PlanningConfigs.warm_while_disabled``);
    True before Tempo is configured."""
    from .tempo_facade import Tempo
    return not Tempo.is_ready() or Tempo.config().warm_while_disabled


def tick(from_update: bool) -> None:
    """one loop of pre-planning: unpin when enabled, or when the pick is a
    chooser's and the config turns warming while disabled off; otherwise follow
    the pick and warm it when this loop runs its start root. A ``pre_plan``
    supplier's pick warms whatever the config says. ``Tempo.update()`` calls
    this with True, the scheduler's loop with False. On a robot that never
    calls ``Tempo.update()``, the scheduler's loop also warms the root
    ``Tempo.update()`` runs, which a drivetrain bound without its subsystem
    starts on."""
    global _pinned, _failed, _failed_at, _warmed_pick, _ahead
    global _update_ticks, _update_ticks_seen, _scheduler_ticked, _scheduler_stands_in
    stands_in = False
    if from_update:
        _update_ticks += 1
    else:
        stands_in = _scheduler_ticked and _update_ticks == _update_ticks_seen
        _scheduler_ticked = True
        _update_ticks_seen = _update_ticks
        _scheduler_stands_in = stands_in
    _loop_alliance.loop_started()
    _time_loop(from_update)
    if _next_loop:
        _run_next_loop_work()
    with _lock:
        current = _source
        installed = _warmer
        disabled = _disabled
        explicit = _explicit_source
    if not _enabled_once:
        _seen_enabled()
    if current is None or installed is None:
        return
    if not disabled() or not (explicit or warms_while_disabled()):
        # an enabled robot runs its auto: nothing is compared. The
        # pick state is written on this loop's thread only, so a loop with
        # none to clear, every enabled loop after the first, skips the lock.
        if _pinned is not None or _failed is not None or _warmed_pick is not None:
            _unpin(installed)
        return
    _resolve(_ON_LOOP)
    pick = current()
    with _lock:
        if _ahead is None:
            _ahead = [entry.auto for entry in _entries.values()]
        if pick is not _pinned:
            # a pick warmed again only counts on loops it stayed picked.
            _warmed_pick = None
            if _pinned is not None:
                installed.unpin_all()
            _pinned = pick
            _failed = None
        if pick is None:
            return
        retry = pick is _failed
        if retry and _clock() - _failed_at < RETRY_S:
            return
    handed = _background.handed()
    try:
        with keying():
            warmed = installed.warm(pick, from_update)
            if not warmed and stands_in:
                warmed = installed.warm(pick, True)
    except Exception as failure:
        with _lock:
            _failed = pick
            _failed_at = _clock()
        if not retry:
            name = name_of(pick)
            _console.say(PRE_PLAN_FAILED.format(name="?" if name is None else name, reason=failure),
                  file=sys.stderr)
        return
    if retry:
        with _lock:
            if _failed is pick:
                _failed = None
    if warmed:
        # a pick this loop warmed again, not for the first time: the loop
        # has room to freeze another auto ahead of its pick.
        again = pick is _warmed_pick
        _warmed_pick = pick
        # a config that does not build autos ahead takes no steps ahead either
        if again and warms_while_disabled():
            from . import _ahead as steps
            with keying(), steps.stepping():
                stepped = _freeze_one_ahead(installed, pick)
            # a pick whose warm-up handed the helpers work this loop, a spare
            # or a plan request, leaves the loop no room for a build, even one
            # that has finished
            if not stepped and _background.handed() == handed:
                with keying():
                    _refresh_one_ahead(installed, pick)


def _freeze_one_ahead(installed: Warmer, pick: Any) -> bool:
    """take one step ahead of a pick for the next auto registered before the
    first pre-planning loop: freeze it, as its first pick would, or, frozen,
    compile its root and hand over its first route's build, the others
    following one per loop (:func:`_refresh_one_ahead`). A first pick of it then
    warms a compiled root whose runtimes are already being built; one that
    froze inside another, such as a named Composer a Setlist drives, is built
    ahead too, and one already built finds nothing left to build. On a roboRIO
    a freeze and a compile each hold a Python loop several milliseconds, and
    together, beside the builds of the step before, they overran it
    (2026-10-28). So a loop takes one step, only once ``pick`` is pre-planned,
    so its own plans never queue behind these builds, only while the helper
    threads are idle, so no step's Python takes the GIL from the loop beside
    another's, and never on a loop that warms a new pick. Java and C++ freeze
    ahead the same way. Returns False once no auto is left to step for, True
    otherwise."""
    from . import _background, _fingerprint
    with _lock:
        if not _ahead:
            return False
    if not _background.idle():
        return True
    try:
        if not installed.pre_planned(pick):
            return True
    except Exception:  # noqa: BLE001 - a pick that cannot say leaves the others to their picks
        return True
    while True:
        with _lock:
            if not _ahead:
                return False
            auto = _ahead.pop(0)
            # the pick is warmed already, and an auto no longer registered
            # is no pick's.
            if auto is pick or not any(entry.auto is auto for entry in _entries.values()):
                continue
        try:
            if not _fingerprint.is_frozen(auto):
                # the freeze alone this loop; its build on a later one.
                _deferring.on = True
                try:
                    installed.freeze(auto)
                finally:
                    _deferring.on = False
                if _fingerprint.is_frozen(auto):
                    # an auto Tempo did not build has nothing to freeze or build
                    with _lock:
                        _ahead.insert(0, auto)
                    return True
                continue
            _prebuild(installed, auto, one_route=True)
        except Exception:  # noqa: BLE001 - the auto's pick reports its failure
            pass
        return True


def _refresh_one_ahead(installed: Warmer, pick: Any) -> None:
    """once every step ahead is taken, hand the background helper one build of
    a route of an auto built ahead that holds no runtime: one whose warm-up
    dropped it, deselected for STALE_EPOCHS loops or as another auto started,
    or one built for an alliance since changed. A later pick of that auto then
    asks only for plans, all in its first loop, instead of handing each route's
    build over on a loop of its own (``_route_build.constructing``). A loop
    hands over one build, under the conditions a step ahead takes: ``pick``
    pre-planned and both helpers idle. Python only: a build there runs
    milliseconds of Python under the GIL on a roboRIO, and Java and C++ build
    every route of a pick in one loop."""
    global _refresh_due, _refresh_alliance
    # the pick's warm-up read the alliance source on this loop as its routes
    # checked their runtimes; a pick with no route that reads it leaves the
    # read to this pass
    read, live = _loop_alliance.this_loop()
    if not read:
        try:
            live = _tempo()._live_alliance()
        except Exception:  # noqa: BLE001 - the pick's own warm-up reports a failing source
            return
    if live != _refresh_alliance:
        _refresh_alliance = live
        _refresh_due = True
    if not _refresh_due or not _background.idle() or not _tempo().is_ready():
        return
    try:
        if not installed.pre_planned(pick):
            return
    except Exception:  # noqa: BLE001 - a pick that cannot say leaves the others to their picks
        return
    # cleared first: a route dropping what it built while this pass runs sets
    # it again
    _refresh_due = False
    with _lock:
        registered = {id(entry.auto) for entry in _entries.values()}
        autos = [auto for key, auto in _prebuilt.items()
                 if key in registered and auto is not pick]
    for auto in autos:
        try:
            if installed.refresh_prebuilt(auto):
                # the next pass looks again, for this auto's other routes too
                _refresh_due = True
                return
        except Exception:  # noqa: BLE001 - the auto's pick reports its failure
            pass


# when the scheduler's loop last ran a tick: a robot whose scheduler ticks
# times its loops from those alone, since a Tempo.update() call in the same
# loop would read as a second loop start.
_scheduler_ticked_at = -1.0


# how many loops of Tempo.update() have pre-planned, how many the scheduler's
# last loop had seen, and whether the scheduler's loop has run: a scheduler
# loop that follows another with no Tempo.update() between them stands in for
# it.
_update_ticks = 0
_update_ticks_seen = 0
_scheduler_ticked = False
_scheduler_stands_in = False


def scheduler_stands_in() -> bool:
    """whether the scheduler's loop pre-plans in place of ``Tempo.update()``,
    which this robot does not call: its autos can only be scheduled."""
    return _scheduler_stands_in


def _time_loop(from_update: bool) -> None:
    global _scheduler_ticked_at
    now = time.monotonic()
    if not from_update:
        _scheduler_ticked_at = now
    elif now - _scheduler_ticked_at < 0.2:
        return
    _background.loop_started()


_Tempo: Any = None


def _tempo() -> Any:
    """the ``Tempo`` facade, imported on first use: it imports this module."""
    global _Tempo
    if _Tempo is None:
        from .tempo_facade import Tempo
        _Tempo = Tempo
    return _Tempo


def _picked(*heard: Any) -> None:
    """a chooser's change listener. ``SendableChooser`` and robotpy 2027's alphas pass
    the selected command, and 2027.1.0b1 passes its name and then the command."""
    global _source, _explicit_source
    pick = heard[-1]
    with _lock:
        for known in _choosers:
            if isinstance(known, _Populated):
                continue
            if known.ops.get_selected() is pick:
                _source = known.ops.get_selected
                _explicit_source = False
                break


def _unpin(installed: Warmer) -> None:
    global _pinned, _failed, _warmed_pick
    with _lock:
        had = _pinned is not None
        _pinned = None
        _failed = None
        # the next disabled loop warms its pick as new.
        _warmed_pick = None
    if had:
        installed.unpin_all()


def _watch_scheduler_loop() -> None:
    global _scheduler_watched
    with _lock:
        installed = _warmer
    if installed is None:
        from .wpi import setlist  # noqa: F401  installs the warmer as it loads
        with _lock:
            installed = _warmer
    installed.on_scheduler_loop(_scheduler_tick)
    _scheduler_watched = True


# whether the command scheduler's loop runs this module's tick: once a chooser
# or a pre_plan supplier is installed
_scheduler_watched = False


def runs_next_loop_work(direct: bool) -> bool:
    """whether work handed to :func:`on_next_loop` runs on the next loop of a
    robot that runs its autos with ``Tempo.update()`` (``direct``) or the
    command scheduler: ``Tempo.update()`` ticks every loop, and the scheduler's
    loop once a chooser or a pre_plan supplier watches it."""
    return direct or _scheduler_watched


def name_of(auto: Any) -> Optional[str]:
    """the name ``auto`` is registered under, the first when there are
    several."""
    with _lock:
        for name, entry in _entries.items():
            if entry.auto is auto:
                return name
        return None


def _own_name(auto: Any) -> Optional[str]:
    try:
        return _own_names.get(auto)
    except TypeError:
        # an auto robot code wrote that cannot be a weak key was never made
        # with a name.
        return None


def _has_kept_name(auto: Any) -> bool:
    return any(entry.auto is auto and entry.kept for entry in _entries.values())


def _require_unlisted(name: str) -> None:
    """refuse to drop ``name`` from the registry while a chooser lists it."""
    if any(name in known.options for known in _choosers):
        raise RuntimeError(RENAMED_AFTER_CHOOSER.format(name=name))


def _add(name: str, auto: Any, kept: bool) -> None:
    existing = _entries.get(name)
    if existing is not None:
        if existing.auto is not auto:
            for waiting in _pending:
                if waiting.name == name and waiting.auto is auto:
                    waiting.kept = waiting.kept or kept
                    return
            _pending.append(_Pending(name, auto, kept))
            _seen_enabled()
            return
        existing.kept = existing.kept or kept
        return
    _entries[name] = _Entry(auto, kept)
    for known in _choosers:
        known.offer(name, auto)


def options_for_testing(made: Any) -> List[str]:
    """the option names ``made`` lists, in order."""
    with _lock:
        for known in _choosers:
            if known.chooser is made:
                return list(known.options)
        return []


def pinned_for_testing() -> Any:
    """the pick pinned for pre-planning, or None."""
    with _lock:
        return _pinned


def pending_for_testing() -> List[str]:
    """the names of the autos waiting to be compared, in order."""
    with _lock:
        return [waiting.name for waiting in _pending]


def set_clock_for_testing(clock: Callable[[], float]) -> None:
    """the clock, in seconds, that spaces the retries of a failed pick."""
    global _clock
    with _lock:
        _clock = clock


def set_disabled_for_testing(disabled: Callable[[], bool]) -> None:
    """whether the robot counts as disabled for pre-planning."""
    global _disabled
    if disabled is None:
        raise ValueError("disabled must not be None")
    with _lock:
        _disabled = disabled


def reset_for_testing() -> None:
    """forget every auto, chooser and pick, and turn auto-registration back
    on."""
    global _auto_register, _source, _explicit_source, _pinned, _failed, _failed_at
    global _disabled, _clock, _warmed_pick, _ahead, _refresh_due, _refresh_alliance
    global _readied, _ready_anywhere, _enabled_once
    global _update_ticks, _update_ticks_seen, _scheduler_ticked, _scheduler_stands_in
    with _lock:
        _readied = None
        _ready_anywhere = False
        _warmed_pick = None
        _update_ticks = 0
        _update_ticks_seen = 0
        _scheduler_ticked = False
        _scheduler_stands_in = False
        _ahead = None
        _refresh_due = True
        _refresh_alliance = None
        _entries.clear()
        from . import _ahead as steps
        steps.reset_for_testing()
        _loop_alliance.reset_for_testing()
        _pending.clear()
        _reported_names.clear()
        _enabled_once = False
        _prebuilt.clear()
        _own_names.clear()
        _choosers.clear()
        _auto_register = True
        _source = None
        _explicit_source = False
        _pinned = None
        _failed = None
        _failed_at = 0.0
        _clock = time.monotonic
        _disabled = _robot_disabled
        installed = _warmer
    from . import _fingerprint
    _fingerprint.release_for_testing()
    if installed is not None:
        installed.unpin_all()
