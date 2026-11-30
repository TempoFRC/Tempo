"""Samples the callables a :class:`~tempo.config.TempoConfig` was built from
and installs a rebuilt config when one of them answers something new.

Polling is rate limited to :data:`PERIOD_S`, 5 Hz, however often the robot
loop asks, so a callable is never read on every tick. Polling runs on the
robot clock, so the rate stays in step with a simulation that runs faster than
real time. Route commands poll from their loop and from their disabled
warm-up.

Team callables run only on the robot loop. When an answer changes, the loop
hands the checked answers to Tempo's background helper and returns. The helper
builds the config from them, in room between loops, and reads it into the core
ahead of the first route that needs it; a later loop installs the finished
config with one swap. One rebuild runs at a time, and it takes the newest
answers as it starts. On a roboRIO a rebuild on the loop cost 6.7 ms enabled
and, with the warmed route compared on the same tick, 16.6 ms disabled
(2026-11-23). Where the loop waits for the work it needs
(:func:`tempo._background.loop_waits`), the rebuild runs on the loop.

New follower gains need no rebuild: the loop applies them as it samples them,
and a running route takes them through ``TempoAuto.apply_gains``. Every other
tunable setting reaches the next route Tempo builds, and a route warmed while
disabled is built again once the new values have held for
:data:`SETTLE_POLLS` polls.

Each setting is checked on its own. A callable that raises or answers a value
its setting refuses keeps that setting's last good value while the others
apply, and one line names the setting and the reason. A callable that failed
is read again on every poll. A combination refused as a whole keeps the active
config, prints its reason, and is not built again until an answer changes. A
failure prints once, and again only once its cause has changed or it has
cleared; another bad number refused for the same cause is the same failure. A
route start never waits for a rebuild or writes a route to compare: a warmed
route nothing has compared with the active config starts as built, and the new
values reach the next route built. A running route keeps what it was built
with, its arrival tolerances included, and takes only new gains. A live config prints each calibration warning once, from the console
thread. Values are compared with NaN equal to NaN and 0.0 unequal to -0.0, as
Java's ``Double.compare`` does. Mirrors Java ``com.tempo.internal.LiveConfig``.
"""

from __future__ import annotations
from . import _console

import dataclasses
import math
import sys
import threading
from typing import Any, Callable, Dict, Optional, Tuple

#: 200 ms between samples.
PERIOD_S = 0.2

#: how many polls new planning values hold before a warmed route is built again.
SETTLE_POLLS = 2

#: how many calibration warnings a live config remembers having printed.
MAX_SAID = 32

#: the settings whose answers are follower gains.
_GAIN_SETTINGS = ("gains.",)

# a setting's last answer before any read, and after one that raised
_UNREAD = object()

_lock = threading.Lock()
_last_poll_s: Optional[float] = None
_polls = 0
_saying = threading.local()
# the cause last said for each setting, and the reason for a combination
# refused whole, with the (recipe, answers) it was refused for
_said_settings: Dict[str, str] = {}
_said_whole: Optional[str] = None
_refused: Optional[Tuple[Recipe, dict]] = None
# the newest answers for the helper, as (recipe, answers, epoch), and the
# rebuild in flight. Written by the robot loop; the helper reads the answers as
# it starts. A configure moves the epoch, which drops what was under way.
_wanted: Optional[Tuple[Recipe, dict, int]] = None
_rebuilding: Any = None
_epoch = 0


def same_value(a: Any, b: Any) -> bool:
    """``a == b`` with NaN equal to NaN and 0.0 unequal to -0.0, as Java's
    ``Double.compare`` and C++'s bit comparison do, through tuples, lists and
    dataclasses."""
    if isinstance(a, float) and isinstance(b, float):
        if a != b:
            return a != a and b != b
        return a != 0.0 or math.copysign(1.0, a) == math.copysign(1.0, b)
    if isinstance(a, (tuple, list)) and isinstance(b, (tuple, list)):
        return len(a) == len(b) and all(same_value(x, y) for x, y in zip(a, b))
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(same_value(a[key], b[key]) for key in a)
    if (dataclasses.is_dataclass(a) and not isinstance(a, type)
            and type(a) is type(b)):
        return all(same_value(getattr(a, f.name), getattr(b, f.name))
                   for f in dataclasses.fields(a))
    return a == b


class _Sampler:
    """reads the callables of one set of live settings on the robot loop. An
    answer equal to the last one keeps the value and any failure it had, so a
    poll in which nothing moved checks and allocates nothing.

    :param live: the live settings
    :param answers: each setting's value, by reader
    """

    def __init__(self, live: Any, answers: dict) -> None:
        self._entries = tuple(live.items())
        self._raw: list = [_UNREAD] * len(self._entries)
        self.answers = answers
        self.failures: Dict[str, str] = {}

    def restart(self, answers: dict) -> None:
        """start again from ``answers``, the values of a config just configured."""
        self._raw = [_UNREAD] * len(self._entries)
        self.answers = answers
        self.failures = {}

    def read(self, installed: dict) -> Tuple[dict, Dict[str, str]]:
        """read every callable. Returns each setting's value, the one in
        ``installed``, the answers of the active config, where this read
        failed, and the reason for each that failed, by name. An answer refused
        only as a combination is never a value to fall back on."""
        raw_seen = self._raw
        answers, failures = self.answers, self.failures
        copied = False
        for index, (name, reader) in enumerate(self._entries):
            try:
                raw = reader.source()
                # zero is read again: 0.0 and -0.0 compare equal and are two answers
                if raw == raw_seen[index] and raw != 0:
                    continue
                value = reader.parse(raw)
                reason = None
            except Exception as rejected:  # noqa: BLE001 - a team's callable can raise anything
                raw, value = _UNREAD, None
                reason = str(rejected) or type(rejected).__name__
            raw_seen[index] = raw
            if reason is None and name not in failures and same_value(value, answers[reader]):
                continue
            if not copied:
                answers, failures, copied = dict(answers), dict(failures), True
            if reason is None:
                answers[reader] = value
                failures.pop(name, None)
            else:
                failures[name] = reason
        if failures:
            for name, reader in self._entries:
                if name in failures and answers[reader] is not installed[reader]:
                    if not copied:
                        answers, failures, copied = dict(answers), dict(failures), True
                    answers[reader] = installed[reader]
        self.answers, self.failures = answers, failures
        return answers, failures


class Recipe:
    """how one built config re-reads its callables and builds again. It holds
    the answers that config was built from, so a config installed again
    follows what its callables answer by then.

    :param live: the config's live settings
    :param rebuild: builds a config from a set of answers, running no team code
    :param gains: makes the follower gains of a set of answers
    :param built: the answers this config was built from, by reader
    :param off_loop: whether a helper may build it: False where the build
        runs a team's own motor model, which runs only on the robot loop
    """

    def __init__(self, live: Any, rebuild: Callable[[dict], Any],
                 gains: Callable[[dict], Any], built: dict, off_loop: bool = True) -> None:
        self._live = live
        self._rebuild = rebuild
        self._gains = gains
        self._built = built
        self._off_loop = off_loop
        # the last answers found equal to the ones this config was built from
        self._matched = built
        self._sampler = _Sampler(live, built)
        self._gain_readers = tuple(reader for name, reader in live.items()
                                   if name.startswith(_GAIN_SETTINGS))

    def sample(self) -> Tuple[dict, Dict[str, str]]:
        """read every callable, on the robot loop (:meth:`_Sampler.read`)."""
        return self._sampler.read(self._built)

    def differs(self, answers: dict) -> bool:
        """whether ``answers`` differ from the ones this config was built from."""
        if answers is self._matched:
            return False
        built = self._built
        # a setting that has not moved holds the same value object
        if any(value is not built[reader] and not same_value(value, built[reader])
               for reader, value in answers.items()):
            return True
        self._matched = answers
        return False

    def gains_differ(self, answers: dict) -> bool:
        built = self._built
        return any(answers[reader] is not built[reader]
                   and not same_value(answers[reader], built[reader])
                   for reader in self._gain_readers)

    def next(self, built: dict) -> "Recipe":
        """the recipe of a config built from ``built``."""
        out = Recipe.__new__(Recipe)
        out._live, out._rebuild, out._gains = self._live, self._rebuild, self._gains
        out._built, out._matched, out._off_loop = built, built, self._off_loop
        out._sampler, out._gain_readers = self._sampler, self._gain_readers
        return out

    def same_settings(self, other: Optional["Recipe"]) -> bool:
        """whether ``other`` rebuilds from the same settings as this recipe."""
        return other is not None and other._rebuild is self._rebuild


def register(config, recipe: Recipe) -> None:
    """``config`` was built from callables that ``recipe`` reads. A copy made
    with ``dataclasses.replace`` carries no recipe and is not live."""
    object.__setattr__(config, "_live_recipe", recipe)


def recipe_of(config) -> Optional[Recipe]:
    return None if config is None else config.__dict__.get("_live_recipe")


def is_live(config) -> bool:
    """whether ``config`` was built from at least one callable."""
    return recipe_of(config) is not None


def poll(now: float) -> bool:
    """sample the active config's callables if :data:`PERIOD_S` has passed on
    the robot clock since the last sample, or the clock went back, and install a
    rebuild that has finished. Call on the robot loop with the loop's time in
    seconds. True when a new config was installed."""
    global _last_poll_s, _polls
    landed = land() if _rebuilding is not None else False
    with _lock:
        if (_last_poll_s is not None and now - _last_poll_s < PERIOD_S
                and now >= _last_poll_s):
            return landed
        _last_poll_s = now
        _polls += 1
    return poll_now() or landed


def polls() -> int:
    """how many rate-limited polls have run, live config or not. A warm-up
    counts its debounce in these."""
    with _lock:
        return _polls


def poll_now() -> bool:
    """sample the active config's callables now, whatever the rate limit says,
    on the robot loop. New gains apply here, and any other new answer goes to
    the helper. True when a new config was installed."""
    from .tempo_facade import Tempo

    landed = land() if _rebuilding is not None else False
    current = Tempo._active_config
    recipe = recipe_of(current)
    if recipe is None:
        return landed
    answers, failures = recipe.sample()
    if failures or _said_settings:
        _say_settings(failures)
    if not recipe.differs(answers):
        _clear_refusal()
        return landed
    if recipe.gains_differ(answers):
        current, recipe, moved = _apply_gains(Tempo, current, recipe, answers)
        landed = landed or moved
        if not recipe.differs(answers):
            _clear_refusal()
            return landed
    if _is_refused(recipe, answers):
        return landed
    return _hand_over(recipe, answers) or landed


def _clear_refusal() -> None:
    global _said_whole, _refused
    _said_whole = None
    _refused = None


def _is_refused(recipe: Recipe, answers: dict) -> bool:
    """whether ``answers`` are the ones last refused as a whole, whatever their
    gains: built again they would fail the same way."""
    if _refused is None or not recipe.same_settings(_refused[0]):
        return False
    held = _refused[1]
    if answers is held:
        return True
    gains = recipe._gain_readers
    return all(reader in gains or same_value(value, held[reader])
               for reader, value in answers.items())


def configured() -> None:
    """Tempo was configured: what was under way is dropped, and the active
    config's own answers are what its callables are compared with."""
    global _said_settings, _wanted, _epoch
    from .tempo_facade import Tempo

    _epoch += 1
    _wanted = None
    _said_settings = {}
    _clear_refusal()
    recipe = recipe_of(Tempo._active_config)
    if recipe is not None:
        recipe._sampler.restart(recipe._built)


def _say_settings(failures: Dict[str, str]) -> None:
    """one line for each setting that newly failed or failed for a new cause.
    The same refusal of another bad number is the same failure."""
    global _said_settings
    said = {}
    for name, reason in failures.items():
        cause = reason.split("; got", 1)[0]
        if _said_settings.get(name) != cause:
            say_ignored(f"{name}: {reason}")
        said[name] = cause
    _said_settings = said


def _say_whole(rejected: BaseException) -> None:
    """one line for a combination of answers refused as a whole."""
    global _said_whole
    reason = str(rejected) or type(rejected).__name__
    if reason != _said_whole:
        say_ignored(reason)
    _said_whole = reason


def _apply_gains(tempo: Any, current: Any, recipe: Recipe, answers: dict) -> tuple:
    """install ``current`` with the follower gains of ``answers``, here on the
    loop, so a running route takes them at once. Returns the config and recipe
    now active and whether they changed."""
    readers = recipe._gain_readers
    config = current._with_live_gains(recipe._gains(answers))
    moved = recipe.next({**recipe._built, **{reader: answers[reader] for reader in readers}})
    register(config, moved)
    if not tempo._install_live_config(current, config):
        return current, recipe, False
    return config, moved, True


def _hand_over(recipe: Recipe, answers: dict) -> bool:
    """rebuild from ``answers``: on the background helper, or here where the
    loop waits for the work it needs. True when a config was installed here."""
    global _wanted, _rebuilding, _refused
    from . import _background
    if not recipe._off_loop or _background.loop_waits():
        wanted, config, rejected = _build((recipe, answers, _epoch))
        if rejected is not None:
            _refused = (recipe, answers)
            _say_whole(rejected)
            return False
        return _install(wanted, config)
    held = _wanted
    if (held is None or not recipe.same_settings(held[0])
            or not same_value(list(answers.values()), list(held[1].values()))):
        _wanted = (recipe, answers, _epoch)
    if _rebuilding is None:
        _rebuilding = _background.submit_between_loops(_build_wanted, _nothing_waits)
    return False


def _nothing_waits() -> bool:
    return True


def _build_wanted() -> tuple:
    """on the helper: build the newest answers the loop handed over, if a
    configure has not dropped them."""
    wanted = _wanted
    return (None, None, None) if wanted is None else _build(wanted)


def _build(wanted: Tuple[Recipe, dict, int]) -> tuple:
    """``(wanted, config, None)``, or ``(wanted, None, reason)`` where the
    answers are refused as a whole. Runs no team code."""
    try:
        config = wanted[0]._rebuild(wanted[1])
        _read_into_core(config, wanted[0]._off_loop)
    except Exception as rejected:  # noqa: BLE001 - reported by the loop
        return wanted, None, rejected
    return wanted, config, None


def _read_into_core(config: Any, keep: bool) -> None:
    """have the core read ``config`` now, so the loop that next needs it finds
    the reading kept where ``keep`` says it can be. Raises what the core
    refuses in it, and for any speed level the active config gives and this
    one cannot: a route at that level would fail as it is built."""
    try:
        from . import _route_config
    except OSError:
        return
    handle = _route_config.read_ahead(config, keep)
    if handle.core_refusal is not None:
        raise ValueError(handle.core_refusal)
    for level in range(4):
        _require_kept(lambda reading: reading.speed(level), handle)
    _require_kept(lambda reading: reading.angular(), handle)


def _require_kept(read: Callable[[Any], Any], handle: Any) -> None:
    """raise what ``read`` of ``handle`` raises, unless the active config
    refuses it too: a level no route could use before is no reason to hold
    back a change to another setting. The active config is read only here, as
    a config whose gains the loop replaced has no reading kept, and making one
    took a rebuild from 6 to 21 ms of CPU on a roboRIO (2026-11-23)."""
    from . import _route_config
    from .tempo_facade import Tempo

    try:
        read(handle)
    except Exception:
        active = Tempo._active_config
        if active is None:
            raise
        try:
            read(_route_config.config_handle(active))
        except Exception:  # noqa: BLE001 - the active config cannot give it either
            return
        raise


def land() -> bool:
    """on the robot loop: install the rebuild that has finished, if one has,
    with one swap, and start the next where newer answers wait. True when a
    new config was installed."""
    global _rebuilding, _wanted, _refused
    task = _rebuilding
    if task is None or not task.done():
        return False
    _rebuilding = None
    wanted, config, rejected = task.result()
    current = wanted is not None and wanted[2] == _epoch
    if rejected is not None and current:
        _refused = (wanted[0], wanted[1])
        _say_whole(rejected)
    if _wanted is wanted or (_wanted is not None and _is_refused(_wanted[0], _wanted[1])):
        _wanted = None
    if _wanted is not None:
        from . import _background
        _rebuilding = _background.submit_between_loops(_build_wanted, _nothing_waits)
    return _install(wanted, config) if current and rejected is None else False


def _install(wanted: Tuple[Recipe, dict, int], config: Any) -> bool:
    """swap in ``config``, built from ``wanted``, unless Tempo was configured
    with other settings meanwhile. The gains the loop has applied since those
    answers were sampled stay."""
    from .tempo_facade import Tempo

    recipe, answers, _ = wanted
    active = Tempo._active_config
    held = recipe_of(active)
    if not recipe.same_settings(held):
        return False
    _clear_refusal()
    built = dict(answers)
    for reader in held._gain_readers:
        built[reader] = held._built[reader]
    if config.gains != active.gains:
        config = config._with_live_gains(active.gains)
    register(config, held.next(built))
    return Tempo._install_live_config(active, config)


def say_ignored(rejected: Exception) -> None:
    """print the one line that says a live value was not used."""
    _console.say(f"[Tempo] live config value ignored: {rejected}", file=sys.stderr)


def saying_once(said: set, resolve: Callable[[], Any]) -> Any:
    """run ``resolve``, a live config resolving, with its calibration warnings
    handed to the console thread and each text printed once across the
    resolves that share ``said``. A value tuned at 5 Hz would otherwise repeat
    the same line on every rebuild."""
    _saying.said = said
    try:
        return resolve()
    finally:
        _saying.said = None


def say_calibration(message: str) -> None:
    """print a calibration warning: once and from the console thread inside
    :func:`saying_once`, and here otherwise, as Tempo is configured."""
    said = getattr(_saying, "said", None)
    if said is None:
        _console.say_here(message, file=sys.stderr)
    elif message not in said:
        said.add(message)
        _console.say(message, file=sys.stderr)
        if len(said) > MAX_SAID:
            said.clear()


def same_planning(a, b) -> bool:
    """whether a route built under ``a`` plans as one built under ``b`` would:
    the same speed limits, drive model, arrival tolerances, obstacle gap,
    chassis rotation limits, replanning, terrain caps, follower latency and
    stated background planning, which decides the runtime's planning mode.
    Follower gains are left out; a running route takes those live."""
    if a is b:
        return True
    if a is None or b is None:
        return False
    return same_value(_module_values(a), _module_values(b)) and all(
        same_value(getattr(a, name), getattr(b, name)) for name in (
            "constraints", "default_translation_tolerance_m", "default_rotation_tolerance_rad",
            "obstacle_margin_m", "max_angular_velocity_radps", "max_angular_acceleration_radps2",
            "replan_settings", "background_planning", "terrain", "follower_latency_s",
            "follower_latency_estimated", "follower_latency_calibrated"))


def _module_values(config) -> Optional[tuple]:
    """the module settings a live value can change. The motor is left out: a
    rebuilt config gears the same motor into a new object."""
    module = config.module_config
    if module is None:
        return None
    return (module.wheel_cof, module.max_drive_speed_mps, module.drive_current_limit_a,
            module.supply_current_limit_a)


def same_route_inputs(a, b) -> bool:
    """whether a route built under ``a`` is the one built under ``b``, for a
    runtime with no serialized route to compare: the planning values of
    :func:`same_planning`, and the footprint (radius and outline) and the
    follower gains its route carries."""
    if a is b:
        return True
    if not same_planning(a, b):
        return False
    return all(same_value(getattr(a, name), getattr(b, name)) for name in (
        "robot_radius_m", "footprint", "gains"))


def _reset_for_testing() -> None:
    """forget the rate limit. A test seam."""
    global _last_poll_s, _polls, _said_settings, _wanted, _rebuilding
    with _lock:
        _last_poll_s = None
        _polls = 0
    _said_settings = {}
    _clear_refusal()
    _wanted = None
    _rebuilding = None
