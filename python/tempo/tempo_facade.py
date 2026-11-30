"""
Tempo: static entry point for the Tempo library.

Pack selection at configure: an explicit config pack, then deploy/tempo/game.toml,
then the bundled default baked into this artifact. RobotPy supplies the deploy path.

after init, Tempo.config(), Tempo.pack() and Tempo.composer(start_pose) are
available. :meth:`Tempo.configure` installs the config and wires the drivetrain
in one call.

thread safety: configure() must be called once from the main thread during robot
init. After that, config() and pack() are safe from any thread (underlying objects
are immutable).
"""

from __future__ import annotations
from . import _console
import sys
import threading
from typing import Any, Callable, Optional, TYPE_CHECKING, overload

from .types import TempoException
from .command_registry import ExtensionRegistry, CommandRegistry
from . import _build_inputs

#: said for a read of the config or the pack before one is applied
_UNCONFIGURED = "[Tempo] no config is applied yet; call Tempo.configure(...) first"

if TYPE_CHECKING:
    from .config import TempoConfig, _ResolvedConfig
    from .game_pack import GamePack
    from .composer import Composer
    from .replanner import Replanner
    from .tempo_auto import TempoAuto
    from ._heading_spec import HeadingSpec
    from .alliance import Alliance


class Tempo:
    """static facade for Tempo initialization and factory methods."""

    _lock = threading.Lock()
    _active_config: Optional["_ResolvedConfig"] = None
    _active_pack: Optional["GamePack"] = None
    # the pack from use_game_pack_for_testing, kept until replaced or reset.
    _installed_pack: Optional["GamePack"] = None
    # where the runtime alliance comes from. Robot default is the driver station;
    # tests and sim harnesses override it, since there is no DS to read.
    _alliance_source: Optional[Callable[[], "Alliance"]] = None
    # the is_red_alliance check of the last configure; None reads the Driver
    # Station.
    _is_red_alliance: Optional[Callable[[], bool]] = None
    _extensions: Optional[ExtensionRegistry] = None
    _commands: Optional[CommandRegistry] = None

    @classmethod
    def _install_live_config(cls, expected: "_ResolvedConfig",
                             rebuilt: "_ResolvedConfig") -> bool:
        """replace the active config with ``rebuilt``, made from the live
        callables of ``expected``, unless :meth:`configure` replaced it
        meanwhile. The game pack stays."""
        with cls._lock:
            if cls._active_config is not expected:
                return False
            cls._active_config = rebuilt
            return True

    @classmethod
    def _live_alliance(cls) -> "Alliance":
        """the alliance a route plans for now: what the ``is_red_alliance``
        check given to :meth:`configure` answers, or the Driver Station without
        one. A helper thread building a route reads the check the loop had as
        the build started. A test's source
        (:meth:`_alliance_source_for_testing`) answers first."""
        from .alliance import Alliance

        if cls._alliance_source is not None:
            return cls._alliance_source()
        is_red_alliance = cls._alliance_check()
        if is_red_alliance is None:
            return Alliance.from_driver_station()
        return Alliance.RED if is_red_alliance() else Alliance.BLUE

    @classmethod
    def _alliance_check(cls) -> Optional[Callable[[], bool]]:
        """the installed ``is_red_alliance`` check; on a helper thread building
        a route, the one the robot loop had as it started the build."""
        build = _build_inputs.active()
        return build.is_red_alliance if build is not None else cls._is_red_alliance

    @classmethod
    def _alliance_source_for_testing(
        cls, source: Optional[Callable[[], "Alliance"]] = None
    ) -> Callable[[], "Alliance"]:
        """answer the alliance from ``source`` in a test with no Driver Station.
        With no argument, the source a test set, or the Driver Station."""
        from .alliance import Alliance

        if source is not None:
            cls._alliance_source = source
        return (
            cls._alliance_source
            if cls._alliance_source is not None
            else Alliance.from_driver_station
        )

    @classmethod
    def bundled_game_pack(cls) -> "GamePack":
        """the game pack bundled with the Tempo package for the current season,
        freshly parsed.

        :returns: a new copy of this artifact's default pack, ignoring deploy
            files
        """
        from .game_pack import GamePack as _GamePack
        return _GamePack.from_toml(cls._bundled_pack_toml())

    @staticmethod
    def _bundled_pack_toml() -> str:
        from importlib.resources import files
        from ._pack_defaults import DEFAULTS
        from ._wpilib_version import running_year
        # the installed RobotPy's year; without RobotPy, or on a year with no
        # default, the newest year's pack.
        pack = DEFAULTS.get(running_year(), DEFAULTS[max(DEFAULTS)])
        return (files("tempo") / "packs" / f"{pack}.toml").read_text(encoding="utf-8")

    @overload
    @classmethod
    def configure(cls, get_pose: Callable[[], Any], reset_pose: Callable[[Any], None],
                  get_robot_relative_speeds: Callable[[], Any],
                  drive_robot_relative: Callable[[Any], None], config: "TempoConfig",
                  drive_subsystem: Any = None) -> None: ...

    @overload
    @classmethod
    def configure(cls, get_pose: Callable[[], Any], reset_pose: Callable[[Any], None],
                  get_robot_relative_speeds: Callable[[], Any],
                  drive_robot_relative: Callable[[Any], None], config: "TempoConfig",
                  is_red_alliance: Callable[[], bool],
                  drive_subsystem: Any = None) -> None: ...

    @overload
    @classmethod
    def configure(cls, config: "TempoConfig") -> None: ...

    @overload
    @classmethod
    def configure(cls, config: "TempoConfig",
                  is_red_alliance: Callable[[], bool]) -> None: ...

    @classmethod
    def configure(cls, *args, **kwargs) -> None:
        """set Tempo up for this robot: one call, once at startup, before
        any route is built::

            Tempo.configure(
                self.get_pose,
                self.reset_pose,
                self.get_robot_relative_speeds,
                self.drive_robot_relative,
                CONFIG,
                self)

        A robot without the command scheduler leaves the subsystem out. A
        robot that decides its own alliance passes a check right after the
        config::

            Tempo.configure(
                self.get_pose,
                self.reset_pose,
                self.get_robot_relative_speeds,
                self.drive_robot_relative,
                CONFIG,
                self.on_red_alliance,
                self)

        True means the robot is on red and false means blue. A route written
        for blue is mirrored when the check answers true, one written for red
        when it answers false, and a neutral route never is. It is read as a
        route warms and as it starts. Without a check Tempo reads the Driver
        Station, and a later ``configure`` without one goes back to it.

        The call installs the config, then wires the drivetrain.

        Installing the config resolves the game pack: a pack in the config
        wins, followed by deploy/tempo/game.toml and the artifact's bundled
        default.
        The core's planning workers start here, from this thread, whose
        scheduling they take and cannot raise later, so they start before any
        route asks for a plan.
        Then the pack's plan graph is baked for this config on both alliances,
        so the first auto's runtime and first plan find the field already
        indexed. A bake that fails prints ``[Tempo] field prebake skipped:
        <reason>`` and never fails configure.

        Pose callbacks use WPILib ``Pose2d``; both speeds callbacks use
        robot-relative WPILib ``ChassisSpeeds``. A route's first command, and
        the first after an arrive_with hand-off, steps from the measured
        motion ``get_robot_relative_speeds`` answers, within the leg's limits.
        An answer of None, or speeds with a non-finite component, reports
        nothing. Without a subsystem, Tempo's routes require a stand-in for
        the drivetrain that no other command names, so the freeze check
        against hooks that need the drivetrain has nothing to find.

        ``Tempo.configure(config)`` and ``Tempo.configure(config,
        is_red_alliance)`` install the config alone and wire no drivetrain.
        They are for tests and tools that plan without driving; robot code
        makes the full call.

        :param get_pose: returns the robot's current field-frame pose
        :param reset_pose: resets the pose estimator (used by
            ``reset_odometry`` starts)
        :param get_robot_relative_speeds: answers the drivetrain's measured
            robot-relative ``ChassisSpeeds``
        :param drive_robot_relative: applies robot-relative ``ChassisSpeeds``;
            zero speeds stop the robot
        :param config: the robot's :class:`~tempo.config.TempoConfig`, which is copied, so a
            later change to it does nothing until the next configure
        :param is_red_alliance: answers whether the robot is on the red
            alliance; left out, Tempo reads the Driver Station. A sixth
            argument that is a ``commands2.Subsystem``, None or not callable
            is the drive subsystem
        :param drive_subsystem: the subsystem every Tempo command requires;
            None, the default, for a robot without the command scheduler

        :raises TypeError: if the arguments fit neither form
        :raises TempoException: if the game pack cannot be loaded or the
            config's pack was closed
        """
        if len(args) + len(kwargs) == 1 and (args or "config" in kwargs):
            config = args[0] if args else kwargs["config"]
            # a lone callable is the full form's pose getter with the rest
            # left out.
            if "config" in kwargs or not callable(config):
                cls._install(config)
                return
        # a RobotPy of another year refuses before the arguments are read.
        from . import _wpilib_version
        _wpilib_version.require()
        config_only = _bind_config_only(args, kwargs)
        if config_only is not None:
            cls._install(*config_only)
            return
        wiring = _bind_configure(args, kwargs)
        cls._install(wiring["config"], wiring["is_red_alliance"])
        from .wpi.setlist import Setlist
        subsystem = wiring["drive_subsystem"]
        Setlist.configure(
            _Drivetrain() if subsystem is None else subsystem, wiring["get_pose"],
            wiring["reset_pose"], wiring["drive_robot_relative"],
            wiring["get_robot_relative_speeds"])

    @classmethod
    def _install(cls, config: "TempoConfig",
                 is_red_alliance: Optional[Callable[[], bool]] = None) -> None:
        """install ``config`` with its alliance check and resolve, load and
        prebake its game pack."""
        from .game_pack import GamePack as _GamePack
        # a RobotPy of another year refuses here, before Tempo touches it.
        from . import _wpilib_version
        _wpilib_version.require()
        from .config import TempoConfig
        if isinstance(config, TempoConfig):
            config = config._resolved()
        with cls._lock:
            from .game_packs import GamePacks
            from ._pack_selection import load_active_pack, deploy_directory
            selected = config.selected_game_pack
            loaded_here = False
            if isinstance(selected, GamePacks):
                new_pack = _GamePack.bundled(selected)
                loaded_here = True
            elif selected is not None:
                new_pack = selected
            elif cls._installed_pack is not None:
                new_pack = cls._installed_pack
            else:
                new_pack = load_active_pack(deploy_directory())
                loaded_here = True
            # a closed pack is refused here, ahead of every change to the
            # installed state.
            if new_pack._close_requested:
                raise TempoException(
                    "[Tempo] this game pack was closed when another pack replaced it; "
                    "load it again")
            cls._active_config = config
            from . import _live_config
            _live_config.configured()
            cls._is_red_alliance = is_red_alliance
            # the routes built under this config start on its follower latency
            # and read the drivetrain's lag again
            from ._native import _lib as _native_lib
            _native_lib.tempo_measured_lag_forget_v1()
            old = cls._active_pack
            if (old is not None and new_pack is not old
                    and new_pack is not cls._installed_pack and old._same_content(new_pack)):
                # a config applied again loads the pack it loaded before: the
                # active pack stays, so the runtimes and plans built on it stay
                # adoptable. A copy loaded for this call is closed; a pack
                # object robot code holds is left to it.
                if loaded_here:
                    new_pack.close()
                new_pack = old
            cls._active_pack = new_pack
            if old is not None and old is not new_pack and old is not cls._installed_pack:
                _build_inputs.retire(old)
            from ._native import _lib
            _lib.tempo_pool_start_v1()
            # the route-build helpers take this thread's scheduling too, so
            # they start here, after the workers: an urgent helper started
            # from a thread at nice 19 would stay there.
            from . import _background
            _background.start()
            # the console thread too, so a loop's first line finds it running
            _console.prepare()
            cls._prebake_field(config, new_pack)
        # registered autos build their runtimes ahead of their runs, on the
        # background helper.
        from . import _auto_registry, _loop_priority
        _auto_registry.prebuild_all()
        _loop_priority.arm()
        # the modules an auto's first freeze reads, imported here, where robot
        # code has no loop deadline, rather than on the loop that picks it: on
        # a roboRIO a first import inside a freeze held that loop about 29 ms
        # (2026-10-28).
        from . import _fingerprint, _limits_check, extension_inference  # noqa: F401
        # and the modules Tempo.update() runs, so its first call reads no
        # file: on a roboRIO the flash read of one module's bytecode held the
        # first disabled loop 36 to 757 ms in 5 of 11 boots (2026-11-29).
        _import_update_modules()
        import sys
        setlists = sys.modules.get("tempo.wpi.setlist")
        if setlists is not None:
            setlists._prime_composition_sources()
        _auto_registry.ready_ahead()

    @staticmethod
    def _prebake_field(config: "_ResolvedConfig", pack: "GamePack") -> None:
        """bake ``pack``'s plan graph for ``config`` on both alliances, blue
        then red. The outline and avoid mask are the ones a route sends: the
        resolved footprint and the pack's default avoid zones. The core bakes
        the terrain-crossing variants on a thread of its own. A failure prints
        ``[Tempo] field prebake skipped: <reason>`` and bakes nothing more,
        since a route bakes what it needs as its runtime is built. Mirrors
        Java ``Tempo.configure``'s prebake."""
        try:
            import ctypes
            from ._native import _lib
            from ._route_serializer import _is_plain_circle
            outline = list(config.resolved_footprint()._vertices)
            xy = (ctypes.c_double * (2 * len(outline)))(
                *[coordinate for vertex in outline for coordinate in (vertex.x_m, vertex.y_m)])
            plain_circle = 1 if _is_plain_circle(outline, config.robot_radius_m) else 0
            avoid_mask = pack._default_avoid_mask_value()
            for alliance in (0, 1):
                if _lib.tempo_auto_prebake_field(
                        pack.handle(), alliance, config.robot_radius_m, xy, len(outline),
                        plain_circle, avoid_mask) < 0:
                    raw = _lib.tempo_last_error()
                    reason = raw.decode("utf-8") if raw else "the core gave no reason"
                    _console.say_here(f"[Tempo] field prebake skipped: {reason}", file=sys.stderr)
                    return
        except Exception as error:
            _console.say_here(f"[Tempo] field prebake skipped: {error}", file=sys.stderr)

    @classmethod
    def config(cls) -> "_ResolvedConfig":
        """the values of the active config; on a helper thread building a
        route, the values the robot loop had as it started the build.

        :returns: the installed config's resolved values

        :raises RuntimeError: if :meth:`configure` has not been called
        """
        build = _build_inputs.active()
        c = build.config if build is not None else cls._active_config
        if c is None:
            raise RuntimeError(_UNCONFIGURED)
        return c

    @classmethod
    def pack(cls) -> "GamePack":
        """the active game pack; on a helper thread building a route, the pack
        the robot loop had as it started the build.

        :returns: the active pack, borrowed; never close it

        :raises RuntimeError: if :meth:`configure` has not been called
        """
        build = _build_inputs.active()
        p = build.pack if build is not None else cls._active_pack
        if p is None:
            raise RuntimeError(_UNCONFIGURED)
        return p

    @classmethod
    def is_ready(cls) -> bool:
        """whether :meth:`configure` has completed successfully; on a helper
        thread building a route, whether it had as the robot loop started the
        build.

        :returns: True once a config and a pack are installed
        """
        build = _build_inputs.active()
        if build is not None:
            return build.config is not None and build.pack is not None
        return cls._active_config is not None and cls._active_pack is not None

    @classmethod
    def composer(cls, start_pose, y=None, heading_rad=None) -> "Composer":
        """a route starting at ``start_pose``, as :meth:`Composer.start_at`:
        a wpimath ``Pose2d`` or ``composer(x, y, heading_rad)``.

        :param start_pose: where the route starts, in the route's alliance
            frame; or its x, in meters, when ``y`` is given
        :param y: the start's y, in meters, with an x for ``start_pose``
        :param heading_rad: the start's heading, in radians, with ``y``

        :returns: a new Composer starting at the pose

        :raises RuntimeError: if :meth:`configure` has not been called
        """
        if not cls.is_ready():
            raise RuntimeError(_UNCONFIGURED)
        from .composer import Composer as _Composer
        return _Composer.start_at(start_pose, y, heading_rad)

    @classmethod
    def to(cls, target, y=None, heading=None, bias=None) -> "Composer":
        """drive from wherever the robot is to ``target``: point-to-point. This
        starts a Composer with no start pose and takes the forms
        :meth:`Composer.to` takes: a pose, a point, ``to(x, y)``,
        ``to(x, y, heading)``, a trailing :class:`Bias`, or a callable read once
        as the command starts. Chain more legs and options as on any route::

            driver.a().whileTrue(Tempo.to(BRANCH_G).command())

        Each run reads the robot's pose as it starts and plans from there, so
        the same route works from a teleop button and as a step of a Setlist,
        which never drives to its start first. Fixed targets are authored in
        the route's alliance frame and mirror like any waypoint; a target a
        callable answers is in the field frame and never mirrors. The route has
        no pose to reset odometry to, so ``reset_odometry(True)`` fails as it
        freezes. The first leg starts at the robot's heading. A ``speed(...)``
        or ``limits(...)`` before the route's next ``to(...)`` applies to this
        first leg too: ``Tempo.to(HUB).limits(2, 6, 8)`` drives to the hub
        within those limits.

        :param target: the pose or point to drive to, in the route's alliance
            frame; a callable answering one, in the field frame; or the
            target's x, in meters, when ``y`` is given
        :param y: the target's y, in meters, with an x for ``target``
        :param heading: the heading to arrive facing, in radians or a
            ``Rotation2d``, with ``y``; None for no heading required
        :param bias: the curve's direction and reach at the target, or None

        :returns: a new Composer with no start pose and one leg to the target

        :raises RuntimeError: if :meth:`configure` has not been called
        """
        if not cls.is_ready():
            raise RuntimeError(_UNCONFIGURED)
        from .composer import Composer as _Composer
        return _Composer._startless().to(target, y, heading, bias)

    @classmethod
    def extensions(cls) -> ExtensionRegistry:
        """the named-extension registry. Define reusable extensions here,
        typically once at robot init.

        :returns: the process-wide extension registry
        """
        if cls._extensions is None:
            cls._extensions = ExtensionRegistry()
        return cls._extensions

    @classmethod
    def commands(cls) -> CommandRegistry:
        """the command-effect registry. Bind commands to footprint effects
        here, typically once at robot init.

        :returns: the process-wide command registry
        """
        if cls._commands is None:
            cls._commands = CommandRegistry(cls.extensions())
        return cls._commands

    @classmethod
    def warmup(cls) -> None:
        """the one-time boot warm-up; call it once in ``robotInit``, after
        Tempo is configured. On a background thread below the loop it builds
        throwaway routes on the active pack and ticks each to completion, so
        the lazy imports, first native calls and planner setup the first auto
        would pay happen while the robot is disabled. It requires no
        subsystems, drives nothing and returns at once. If it fails, it says
        so on the console and the first auto does the remaining work."""
        from . import _warmup
        _warmup.start()

    @classmethod
    def update(cls) -> None:
        """run one loop of the auto ``start()`` began; call it from
        ``robotPeriodic``. One auto runs at a time, and a second ``start()``
        ends the first. An auto that finishes ends; one whose loop raises
        ends, interrupted, and the error propagates. While the robot is
        disabled an auto that does not run disabled ends, interrupted, and the
        auto picked on a ``TempoAutos`` chooser is pre-planned. A start, cancel
        or stop a hook makes during the loop takes effect once the loop is
        over. Does nothing when no auto runs or is picked."""
        loop_priority, auto_registry, direct_runs = _update_modules or _import_update_modules()
        loop_priority.check_once()
        auto_registry.tick(from_update=True)
        direct_runs.update()

    @classmethod
    def stop(cls) -> None:
        """end the auto ``start()`` began, interrupted; call it from
        ``disabledInit``."""
        from . import _direct_runs
        _direct_runs.stop()

    @classmethod
    def use_game_pack_for_testing(cls, pack: "GamePack") -> None:
        """plan on ``pack`` in a test or simulated robot whose config is built
        elsewhere. Tests only; never call in production.

        A pack in the config wins over this one, and this one wins over
        ``deploy/tempo`` and the bundled pack. Call before or with
        :meth:`configure`. Tempo owns its lifetime: the pack it replaces is
        closed here, or by the last route build still reading it as that build
        ends.

        :param pack: the game pack to plan on; Tempo owns it from here
        """
        if pack is None:
            raise ValueError("pack must not be None")
        with cls._lock:
            old = cls._active_pack
            old_installed = cls._installed_pack
            cls._active_pack = pack
            cls._installed_pack = pack
            if old_installed is not None and old_installed is not old and old_installed is not pack:
                _build_inputs.retire(old_installed)
            if old is not None and old is not pack:
                # a route build still reading it closes it as it ends.
                _build_inputs.retire(old)

    @classmethod
    def reset_for_testing(cls) -> None:
        """reset all state. Tests only; never call in production."""
        from . import _live_config
        _live_config._reset_for_testing()
        from . import _auto_registry, _loop_priority, _native_auto
        _auto_registry.reset_for_testing()
        _loop_priority._reset_for_testing()
        _native_auto._forget_said_routes()
        from .logging import TempoLogging
        TempoLogging.off()
        with cls._lock:
            if cls._installed_pack is not None and cls._installed_pack is not cls._active_pack:
                _build_inputs.retire(cls._installed_pack)
            if cls._active_pack is not None:
                _build_inputs.retire(cls._active_pack)
                cls._active_pack = None
            cls._active_config = None
            cls._is_red_alliance = None
            cls._installed_pack = None
            cls._alliance_source = None
            if cls._extensions is not None:
                cls._extensions.clear()
            if cls._commands is not None:
                cls._commands.clear()


# the modules Tempo.update() runs, imported by configure() or else by the first
# update(): they import this module, and an import statement inside update()
# costs every loop a lookup.
_update_modules: tuple = ()


def _import_update_modules() -> tuple:
    global _update_modules
    from . import _auto_registry, _direct_runs, _loop_priority
    _update_modules = (_loop_priority, _auto_registry, _direct_runs)
    return _update_modules


_CONFIGURE_ARGUMENTS = ("get_pose", "reset_pose", "get_robot_relative_speeds",
                        "drive_robot_relative", "config", "is_red_alliance",
                        "drive_subsystem")

_CONFIGURE_FORMS = (
    "[Tempo] Tempo.configure(...) {problem}. Its forms are"
    " configure(get_pose, reset_pose, get_robot_relative_speeds, drive_robot_relative,"
    " config[, is_red_alliance][, drive_subsystem]) and"
    " configure(config[, is_red_alliance])")


def _is_subsystem(value: Any) -> bool:
    """whether ``value`` is a commands2 subsystem. An instance of one exists
    only once commands2 is imported, so a robot without it imports nothing."""
    commands2 = sys.modules.get("commands2")
    return commands2 is not None and isinstance(value, commands2.Subsystem)


def _require_alliance_check(value: Any) -> Callable[[], bool]:
    """``value`` as an ``is_red_alliance`` check. A class is refused: calling
    one builds an instance, which is truthy, and would read as red forever."""
    if callable(value) and not isinstance(value, type) and not _is_subsystem(value):
        return value
    got = f"the class {value.__name__}" if isinstance(value, type) else type(value).__name__
    raise TypeError(_CONFIGURE_FORMS.format(
        problem=f"takes a callable for is_red_alliance; got {got}"))


def _bind_config_only(args, kwargs) -> Optional[tuple]:
    """``(config, is_red_alliance)`` of a config-only call with a check, or
    None for any other call. Only a real config selects this form, so a pose
    getter and a pose setter stay the full form's first two arguments."""
    from .config import TempoConfig, _ResolvedConfig
    if len(args) == 2 and not kwargs:
        config, is_red_alliance = args
    elif len(args) == 1 and set(kwargs) == {"is_red_alliance"}:
        config, is_red_alliance = args[0], kwargs["is_red_alliance"]
    elif not args and set(kwargs) == {"config", "is_red_alliance"}:
        config, is_red_alliance = kwargs["config"], kwargs["is_red_alliance"]
    else:
        return None
    if not isinstance(config, (TempoConfig, _ResolvedConfig)):
        return None
    return config, _require_alliance_check(is_red_alliance)


def _bind_configure(args, kwargs) -> dict:
    """the full form's arguments by name, refusing a count, a name or a value
    that does not fit. A sixth positional argument with no seventh is the
    alliance check when it is callable and not a subsystem, and the subsystem
    otherwise."""
    if len(args) > len(_CONFIGURE_ARGUMENTS):
        raise TypeError(_CONFIGURE_FORMS.format(
            problem=f"takes at most seven arguments; got {len(args)}"))
    names = _CONFIGURE_ARGUMENTS
    if len(args) == 6 and (not callable(args[5]) or _is_subsystem(args[5])):
        names = names[:5] + names[6:]
    bound = dict(zip(names, args))
    for name, value in kwargs.items():
        if name not in _CONFIGURE_ARGUMENTS:
            raise TypeError(_CONFIGURE_FORMS.format(problem=f"has no argument named {name}"))
        if name in bound:
            raise TypeError(_CONFIGURE_FORMS.format(problem=f"got {name} twice"))
        bound[name] = value
    bound.setdefault("drive_subsystem", None)
    for name in _CONFIGURE_ARGUMENTS[:5]:
        if bound.get(name) is None:
            raise TypeError(_CONFIGURE_FORMS.format(problem=f"is missing {name}"))
    for name in _CONFIGURE_ARGUMENTS[:4]:
        if not callable(bound[name]):
            raise TypeError(_CONFIGURE_FORMS.format(
                problem=f"takes a callable for {name}; got {type(bound[name]).__name__}"))
    from .config import TempoConfig, _ResolvedConfig
    if not isinstance(bound["config"], (TempoConfig, _ResolvedConfig)):
        raise TypeError(_CONFIGURE_FORMS.format(
            problem=f"takes a TempoConfig for config; got {type(bound['config']).__name__}"))
    if "is_red_alliance" in bound:
        _require_alliance_check(bound["is_red_alliance"])
    else:
        bound["is_red_alliance"] = None
    return bound


class _Drivetrain:
    """the drivetrain requirement of a robot wired without a subsystem: no
    other command can name it."""

    def getName(self) -> str:
        return "Drive"

    # the name commands2 reads on robotpy 2027.0.0a7.
    get_name = getName
