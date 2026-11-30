"""a robot config and an authored route as the core holds them (``ffi.rs``
ROUTE-CONFIG block). A config is written to the core once per set of config
values (``tempo.route-config/v1``) and a frozen route once per definition or
Setlist occurrence (``tempo.authored-route/v1``); a runtime is built from the
pair with ``tempo_auto_new_v2``, which resolves each leg's Speed level, the
angular caps, the configured track width and the terrain caps in the core.
Every call goes through ``_lib``, so other Python threads run while the core
reads, resolves and builds.

A config is keyed by its values (``_build_inputs.config_key``), since an
object of robot code's that it holds, such as a motor model, can change. A key
that misses is read from a private copy of everything the key reads
(:func:`_snapshot`) and keyed again from that copy, so the key a handle is
filed under and the blob it was read from are one set of values. A config
holding an object of a team's type that the key reads through is read on
every call instead. A drive motor model whose current is a callable is
sampled once per reading.
"""

from __future__ import annotations

import copy
import ctypes
import enum
import json
import math
import weakref
from typing import Any, Callable, List, Optional, Sequence, Tuple

from . import _build_inputs
from ._native import _lib, last_error
from ._planning_mode import route_config
from ._value_key import _ROUTINES, _slot_names, same
from .tempo_facade import Tempo
from .types import TempoException, TrajectoryConstraints

# a robot holds one config, two while a setting is tuned live; a few more keep
# a config a test or a live change returns to.
_KEPT = 8
# the handles last read, newest first, each with the key of the values its
# blob was read from. Replaced as one list, so a helper thread and the loop
# never see a mixed one; two threads reading the same values at once each
# read a handle, and both are good.
_handles: List[Tuple[Any, "ConfigHandle"]] = []


class ConfigHandle:
    """the core's reading of one set of config values."""

    __slots__ = ("_ptr", "blob", "differential", "_physics_error", "core_refusal", "_levels",
                 "_angular", "_ceilings", "_drive_reading", "_finalizer", "__weakref__")

    def __init__(self, ptr: Optional[int], blob: str, differential: bool,
                 physics_error: Optional[BaseException], core_refusal: Optional[str]) -> None:
        self._ptr = ptr
        self.blob = blob
        self.differential = differential
        # what reading the drive model raised, raised where a level is read
        self._physics_error = physics_error
        # the core's reason for refusing the config's route settings, which a
        # runtime build reports as the core rejecting its route. The handle
        # then reads the same drive under default route settings, so speed
        # levels resolve as before.
        self.core_refusal = core_refusal
        # each level's limits or refusal text, read once
        self._levels: List[Any] = [None] * 4
        self._angular: Any = None
        self._ceilings: Optional[Tuple[float, float]] = None
        self._drive_reading: Optional["ConfigHandle"] = None
        self._finalizer = (weakref.finalize(self, _lib.tempo_config_free_v1, ptr)
                           if ptr else None)

    @property
    def ptr(self) -> Optional[int]:
        return self._ptr

    def speed(self, level: int) -> TrajectoryConstraints:
        """speed level ``level``'s limits (``0`` FULL to ``3`` CRAWL). A level
        the drive model cannot give raises ``ValueError`` with the core's
        text, as the ``speed`` authoring query did."""
        if self._physics_error is not None:
            raise self._physics_error.with_traceback(None)
        held = self._levels[level]
        if held is None:
            out = (ctypes.c_double * 8)()
            status = _lib.tempo_config_speed_v1(self._ptr, level, out)
            if status == 0:
                # a limit that is not a finite number reads as the query's
                # JSON answer read it: None
                held = TrajectoryConstraints(*(v if math.isfinite(v) else None for v in out))
            elif status == 1:
                held = last_error()
            else:
                raise RuntimeError(last_error())
            self._levels[level] = held
        if isinstance(held, str):
            raise ValueError(held)
        return held

    def angular(self) -> Tuple[Any, Any]:
        """the ``(velocity, acceleration)`` angular caps routes run under, 0
        for none. Where the default caps need a Speed.FULL the drive model
        cannot give, raises ``ValueError`` with the core's text."""
        held = self._angular
        if held is None:
            if self._physics_error is not None and not self.differential:
                raise self._physics_error.with_traceback(None)
            out = (ctypes.c_double * 2)()
            status = _lib.tempo_config_angular_v1(self._ptr, out)
            if status == 0:
                held = tuple(v if math.isfinite(v) else None for v in out)
            elif status == 1:
                held = last_error()
            else:
                raise RuntimeError(last_error())
            self._angular = held
        if isinstance(held, str):
            raise ValueError(held)
        return held

    def command_ceilings(self) -> Optional[Tuple[float, ...]]:
        """the ``(velocity, acceleration, centripetal acceleration, turn rate,
        angular acceleration)`` every command a route sends is bounded by
        (``ResolvedConfig::command_ceilings``): the drivetrain's
        simple-physics ceilings, which measured limits do not lower; infinite
        where unknown. ``None`` with no drive model, where each leg's limits
        bound its commands."""
        from ._authoring import query
        held = query({"op": "commandCeilings", "config": self.blob})
        if held is None:
            return None
        return tuple(math.inf if v is None else v for v in held)

    def angular_ceilings(self) -> Tuple[float, float]:
        """the drivetrain's ``(turn rate, angular acceleration)`` ceilings as
        the core reads them (``ResolvedConfig::angular_ceilings``): measured
        ones, else simple physics; infinite where unknown."""
        held = self._ceilings
        if held is None:
            from ._authoring import query
            held = tuple(math.inf if v is None else v
                         for v in query({"op": "angularCeilings", "config": self.blob}))
            self._ceilings = held
        return held

    def drive_reading(self) -> "ConfigHandle":
        """the reading a Setlist's drive to a route's start runs under: this
        one, or, where the core refuses this config's route settings, the
        core's reading of them with each number that is not finite spelled
        as ``"inf"``, ``"-inf"`` or ``"nan"``, as the core's ``connector``
        query wrote them into the drive's route. The core reads such a
        spelling as no number where a setting may be absent and refuses it
        elsewhere, as a route it does not read."""
        if self.core_refusal is None:
            return self
        held = self._drive_reading
        if held is None:
            from ._authoring import _numbers
            text = json.dumps(_numbers(json.loads(self.blob)))
            encoded = text.encode("utf-8")
            ptr = _lib.tempo_config_new_v1(encoded, len(encoded))
            held = ConfigHandle(ptr, text, self.differential, self._physics_error,
                                None if ptr else last_error())
            self._drive_reading = held
        return held

    def same_route(self, other: "ConfigHandle") -> bool:
        """whether every route resolves the same under this config and
        ``other``."""
        if self is other:
            return True
        if (not self._ptr or not other._ptr or self.core_refusal is not None
                or other.core_refusal is not None or self._physics_error is not None
                or other._physics_error is not None):
            return False
        return _lib.tempo_config_same_route_v1(self._ptr, other._ptr) == 1


class RouteHandle:
    """the core's reading of one authored route."""

    __slots__ = ("_ptr", "blob", "_texts", "_finalizer", "__weakref__")

    def __init__(self, ptr: int, blob: str) -> None:
        self._ptr = ptr
        self.blob = blob
        # the serialized route under each config it was last asked about,
        # newest first, the config held weakly
        self._texts: List[Tuple[Any, str]] = []
        self._finalizer = weakref.finalize(self, _lib.tempo_route_free_v1, ptr)

    @property
    def ptr(self) -> int:
        return self._ptr

    def text(self, config: ConfigHandle, pack: Any) -> str:
        """the serialized route (``tempo.sequencing-route/v1``) this route
        resolves to under ``config``, with no planning mode, read once per
        config. A pair that does not resolve raises what building a runtime
        from it raises, on ``pack``."""
        for held, text in self._texts:
            if held() is config:
                return text
        text = _route_json(self, config, pack)
        alive = [(held, kept) for held, kept in self._texts if held() is not None]
        self._texts = ([(weakref.ref(config), text)] + alive)[:4]
        return text


class RouteSlot:
    """a frozen route's authored routes, read by the first runtime build that
    needs one and shared by every later runtime of that route. A standard
    control writes the base the configured drivetrain resolves it to, and a
    runtime may change its look-ahead before it is built, so a route is kept
    for each drivetrain kind and look-ahead. The route's frame alone, with no
    legs, which a Setlist's drive to its start is made from
    (:func:`connector`), is kept under ``("frame", look-ahead)``. Any thread
    may ask."""

    __slots__ = ("_routes", "__weakref__")

    def __init__(self) -> None:
        self._routes: dict = {}

    def get(self, key: Any, read: Callable[[], RouteHandle]) -> RouteHandle:
        route = self._routes.get(key)
        if route is None:
            # read outside any lock: a loop asking meanwhile reads its own,
            # and the first one kept serves both from then on
            route = self._routes.setdefault(key, read())
        return route

    def latest(self, key: Any, values: Any, read: Callable[[], RouteHandle]) -> RouteHandle:
        """the route for ``key`` read under ``values``, the live settings its
        legs follow. Only the latest is kept, so tuning a value holds one
        route however many values it passes through."""
        held = self._routes.get(("latest", key))
        if held is not None and held[0] == values:
            return held[1]
        route = read()
        self._routes[("latest", key)] = (values, route)
        return route


def config_handle(config: Any) -> ConfigHandle:
    """the core's reading of ``config``'s values. A build reads the config
    it captured once (``_build_inputs``); anywhere else the values are keyed
    on every call."""
    inputs = _build_inputs.active()
    if inputs is not None and inputs.config is config:
        held = inputs.config_handle
        if held is None:
            held = inputs.config_handle = _handle_of(config)
        return held
    return _handle_of(config)


def within_drivetrain(config: Any) -> Tuple[TrajectoryConstraints, Tuple[float, float]]:
    """``config``'s limits and its robot-wide ``(turn rate, angular
    acceleration)`` caps as routes plan them: the velocity, acceleration and
    centripetal acceleration within ``Speed.FULL``'s, and a finite angular
    limit and a stated angular cap within the drivetrain's ceilings. A value
    within them stays as it is, and a config whose drive model gives no FULL
    keeps its values."""
    from dataclasses import replace
    c = config.constraints
    robot = (config.max_angular_velocity_radps, config.max_angular_acceleration_radps2)
    try:
        handle = config_handle(config)
        full = handle.speed(0)
        ceilings = handle.angular_ceilings()
    except (ValueError, RuntimeError):
        return c, robot

    def lower(value: float, ceiling: Optional[float]) -> float:
        return ceiling if ceiling is not None and value > ceiling else value

    def lower_finite(value: float, ceiling: float) -> float:
        return ceiling if math.isfinite(value) and value > ceiling else value

    c = replace(c,
                max_velocity_mps=lower(c.max_velocity_mps, full.max_velocity_mps),
                max_acceleration_mps2=lower(c.max_acceleration_mps2, full.max_acceleration_mps2),
                max_centripetal_mps2=lower(c.max_centripetal_mps2, full.max_centripetal_mps2),
                max_angular_velocity_rad_s=lower_finite(c.max_angular_velocity_rad_s, ceilings[0]),
                max_angular_acceleration_rad_s2=lower_finite(
                    c.max_angular_acceleration_rad_s2, ceilings[1]))
    return c, (lower(robot[0], ceilings[0]), lower(robot[1], ceilings[1]))


def read_ahead(config: Any, keep: bool) -> ConfigHandle:
    """the core's reading of ``config``, a live config just rebuilt. With
    ``keep``, for a config nothing in which can change, it stays on the config,
    so neither this read nor the loop that next needs it pays for a key: on
    x86 a rebuild with its reading took 187 us with the key and 99 us without."""
    global _handles
    blob, physics_error = config_blob(config)
    held = _handles
    handle = None
    if physics_error is None:
        handle = next((known for _, known in held
                       if known.blob == blob and known._physics_error is None), None)
    if handle is None:
        handle = _read_config(blob, physics_error, config)
        _handles = ([(object(), handle)] + held)[:_KEPT]
    if keep:
        object.__setattr__(config, "_core_handle", handle)
    return handle


def _handle_of(config: Any) -> ConfigHandle:
    global _handles
    prepared = getattr(config, "_core_handle", None)
    if prepared is not None:
        return prepared
    key = _build_inputs.config_key(config)
    for known, handle in _handles:
        if same(known, key):
            return handle
    shared: list = []
    snapshot = _snapshot(config, shared)
    snapshot_key = _build_inputs._config_value_key(snapshot)
    blob, physics_error = config_blob(snapshot)
    held = _handles
    handle = None
    if physics_error is None:
        # values that differ only where no route reads them share a handle
        for _, known in held:
            if known.blob == blob and known._physics_error is None:
                handle = known
                break
    if handle is None:
        handle = _read_config(blob, physics_error, snapshot)
    # an object of robot code's the copy shares may have changed while the
    # blob was written, and changed back: such a reading serves this call only
    if not shared:
        _handles = ([(snapshot_key, handle)] + held)[:_KEPT]
    return handle


# objects compared as themselves that nothing can change: WPILib's geometry
# and motor models are immutable values
_IMMUTABLE = (enum.Enum, complex, range)
_VALUE_MODULES = ("wpimath.", "wpilib.", "wpiutil.")


def _snapshot(value: Any, shared: list, depth: int = 0) -> Any:
    """a private copy of what ``_value_key`` reads of ``value``: its lists,
    tuples and dicts, and Tempo's own value objects. Any other
    object whose attributes the key reads (a team's motor model, callable or
    not, an object that owns a resource) and a container of its own type are
    shared and named in ``shared``. A game pack, a function and an object
    compared as itself are shared as the key holds them."""
    if isinstance(value, (bool, int, float, str, bytes, type(None))) or depth >= 16:
        return value
    depth += 1
    kind = type(value)
    if kind is list:
        return [_snapshot(item, shared, depth) for item in value]
    if kind is tuple:
        return tuple(_snapshot(item, shared, depth) for item in value)
    if kind is dict:
        return {key: _snapshot(item, shared, depth) for key, item in value.items()}
    if isinstance(value, (list, tuple, dict)):
        # a container of its own type (an offset with x_m and y_m) is read
        # through its interface
        shared.append(value)
        return value
    if isinstance(value, _ROUTINES):
        return value
    attributes = getattr(value, "__dict__", None)
    names = (tuple(attributes) if attributes is not None
             else _slot_names(type(value)))
    if attributes is None and not names:
        # compared as itself: shared where nothing in it can change
        if not isinstance(value, _IMMUTABLE) and not kind.__module__.startswith(_VALUE_MODULES):
            shared.append(value)
        return value
    # a game pack owns a native handle a copy would release a second time,
    # and no route reads the one a config names
    if kind.__module__ == "tempo.game_pack":
        return value
    if (not kind.__module__.startswith("tempo.") or hasattr(kind, "__del__")
            or hasattr(kind, "close")):
        shared.append(value)
        return value
    out = copy.copy(value)
    for name in names:
        if hasattr(value, name):
            object.__setattr__(out, name, _snapshot(getattr(value, name), shared, depth))
    return out


def _read_config(blob: str, physics_error: Optional[BaseException], config: Any) -> ConfigHandle:
    encoded = blob.encode("utf-8")
    ptr = _lib.tempo_config_new_v1(encoded, len(encoded))
    _warn_measured(ptr, blob)
    refusal = None
    if not ptr:
        refusal = last_error()
        # the same drive under default route settings, so the speed levels
        # and angular caps read as before
        fallback = json.loads(blob)
        fallback["route"] = _default_block(config)
        text = json.dumps(fallback)
        ptr = _lib.tempo_config_new_v1(text.encode("utf-8"), len(text.encode("utf-8")))
    return ConfigHandle(ptr, blob, config.drivetrain_type == "differential", physics_error,
                        refusal)


def _default_block(config: Any) -> dict:
    """the route settings of a default config with ``config``'s robot radius
    and mecanum settings, where the core reads them."""
    radius = config.robot_radius_m
    block: dict = {
        "robotRadiusM": radius if isinstance(radius, (int, float)) and math.isfinite(radius)
        and radius > 0.0 else 0.5,
        "gains": [0.0] * 6,
        "replan": {"enabled": False, "trackingErrorThresholdM": 0.25, "minIntervalS": 0.1,
                   "blendDurationS": 0.25},
        "translationTolM": 0.05,
        "rotationTolRad": 0.05,
    }
    mecanum = getattr(config, "mecanum", None)
    if mecanum is not None:
        turn = mecanum.turn_radius_m()
        part = {"strafeEfficiency": mecanum.strafe_efficiency,
                "mecanumMargin": mecanum.mecanum_margin}
        if turn is not None:
            part["turnRadiusM"] = turn
        if all(isinstance(v, (int, float)) and math.isfinite(v) for v in part.values()):
            block["mecanum"] = part
    return block


def config_blob(cfg: Any) -> Tuple[str, Optional[BaseException]]:
    """the ``tempo.route-config/v1`` blob for ``cfg``, and what reading its
    drive model raised, if anything: that blob then carries no drive model,
    and the error is raised where a speed level is read, as ``Speed.of``
    raised it."""
    from ._authoring import _numbers
    from ._route_serializer import route_settings_block
    from ._angular_defaults import _offset_xy

    c = cfg.constraints
    kind = cfg.drivetrain_type
    drivetrain = ("differential" if kind == "differential"
                  else "mecanum" if kind == "mecanum" else "swerve")
    physics_error = None
    try:
        physics = _physics(cfg)
    except Exception as error:  # noqa: BLE001 - raised where a level is read
        physics, physics_error = None, error
    if drivetrain == "mecanum":
        mecanum = cfg.mecanum
        offsets = ([tuple(o) for o in mecanum.wheel_offsets]
                   if mecanum is not None and mecanum.wheel_offsets is not None else [])
    elif cfg.module_offsets_m is not None:
        offsets = [_offset_xy(o) for o in cfg.module_offsets_m]
    else:
        offsets = []
    footprint = cfg.resolved_footprint()
    out: dict = {
        "schema": "tempo.route-config/v1",
        "route": route_settings_block(cfg),
        # written as Speed.of has always written them to the core
        "constraints": _numbers([
            c.max_velocity_mps, c.max_acceleration_mps2, c.max_centripetal_mps2,
            c.start_velocity_mps, c.end_velocity_mps, c.max_steer_rate_radps,
            c.max_angular_velocity_rad_s, c.max_angular_acceleration_rad_s2]),
        "angular": _numbers([cfg.max_angular_velocity_radps,
                             cfg.max_angular_acceleration_radps2]),
        "drivetrain": drivetrain,
        "physics": _numbers(physics),
        # a mecanum drive's lever arm is its wheels', a swerve drive's its modules'
        "wheelOffsets": _numbers([list(o) for o in offsets]),
        "outline": _numbers([[p.x_m, p.y_m] for p in footprint._vertices]),
        "trackWidthM": _numbers(cfg.track_width_m),
    }
    frame = footprint._frame_and_bumpers_m
    if frame is not None:
        out["frame"] = _numbers(list(frame[:2]))
        if len(frame) >= 6:
            out["bumpers"] = _numbers(list(frame[2:6]))
    terrain = cfg.terrain
    # sorted, so one config's blob reads the same however its dict was filled;
    # null leaves that terrain uncapped whatever the default, and a None entry
    # is unset, as cap_for reads it
    caps = {terrain_id: float(cap) for terrain_id, cap in sorted(terrain.per_id_caps.items())
            if cap is not None}
    out["terrainCaps"] = {terrain_id: cap if math.isfinite(cap) and cap > 0.0 else None
                          for terrain_id, cap in caps.items()}
    default = terrain.default_cap_mps
    out["terrainDefaultCapMps"] = None if default is None else _numbers(float(default))
    measured = getattr(cfg, "measured_limits", None)
    if measured is not None and not measured.is_empty():
        out["measured"] = _numbers(measured.to_json())
    return json.dumps(out), physics_error


def unmeasured_blob(cfg: Any) -> Tuple[str, Optional[BaseException]]:
    """:func:`config_blob` for ``cfg`` without its measured limits: the drive
    model's own reading, which a calibration compares with what it
    measures."""
    blob, physics_error = config_blob(cfg)
    out = json.loads(blob)
    out.pop("measured", None)
    return json.dumps(out), physics_error


def of_blob(blob: str, physics_error: Optional[BaseException], cfg: Any) -> ConfigHandle:
    """the core's reading of ``blob``, written for ``cfg``, not kept."""
    return _read_config(blob, physics_error, cfg)


# the measured-limit warnings already printed, so each prints once
_warned: set = set()


def _warn_measured(ptr: Optional[int], blob: str) -> None:
    """print the core's warning where the measured limits differ from the
    drive model, once per distinct text."""
    if not ptr or '"measured"' not in blob:
        return
    buffer = ctypes.create_string_buffer(1024)
    length = _lib.tempo_config_measured_warning_v1(ptr, buffer, len(buffer))
    if length > len(buffer):
        buffer = ctypes.create_string_buffer(length)
        length = _lib.tempo_config_measured_warning_v1(ptr, buffer, len(buffer))
    if length <= 0:
        return
    warning = buffer.raw[:length].decode("utf-8")
    if warning in _warned:
        return
    _warned.add(warning)
    from . import _console
    import sys
    _console.say(warning, file=sys.stderr)


def _physics(cfg: Any) -> Optional[dict]:
    """the drive model ``Speed.of`` has always taken: a swerve or mecanum
    robot's modules when it states four of them, else a differential drive's
    two sides."""
    if getattr(cfg, "has_module_physics", lambda: False)():
        module = cfg.module_config
        speed = module.max_drive_speed_mps
        group = _group(module.drive_motor, module.drive_current_limit_a,
                       module.drive_motor_count, speed, module.wheel_radius_m,
                       len(cfg.module_offsets_m))
        supply = getattr(module, "supply_current_limit_a", None)
        # the supply limit needs the motor's winding resistance and back EMF,
        # which a model given by current samples or torque alone lacks
        if supply is not None and "motor" in group and "stallSample" not in group:
            group["supplyCurrent"] = supply
        return {"speedMps": speed, "wheelCof": module.wheel_cof, "massKg": cfg.robot_mass_kg,
                "groups": [group]}
    drive = getattr(cfg, "differential_config", None)
    if drive is not None:
        speed = drive.max_drive_speed_mps
        return {"speedMps": speed, "wheelCof": drive.wheel_cof, "massKg": cfg.robot_mass_kg,
                "groups": [_group(side.drive_motor, side.drive_current_limit_a,
                                  side.motor_count, speed, side.wheel_radius_m, 1)
                           for side in (drive.left, drive.right)]}
    return None


def _group(motor: Any, current: float, count: int, speed: float, radius: float,
           wheels: int) -> dict:
    """one drive group as the core's drive model reads it, from the motor
    constants ``_wpi_compat._drive_model`` reads: WPILib's, a duck-typed
    model's current samples, or its net torque where it has no current."""
    from ._wpi_compat import (MOTOR_FREE_SPEED, MOTOR_STALL_CURRENT, MOTOR_STALL_TORQUE,
                              motor_wheel_torque, resolve)
    group: dict = {"radius": radius, "wheels": wheels}
    nominal = resolve(motor, "nominal_voltage", "nominalVoltage", "nominalVoltageVolts")
    stall = resolve(motor, *MOTOR_STALL_CURRENT)
    torque = resolve(motor, *MOTOR_STALL_TORQUE)
    free_current = resolve(motor, "free_current", "freeCurrent", "freeCurrentAmps")
    free_speed = resolve(motor, *MOTOR_FREE_SPEED)
    if any(value is None for value in (nominal, stall, torque, free_current, free_speed)):
        sample = resolve(motor, "current", "get_current", "getCurrent")
        if not callable(sample):
            # a torque-only model: its net torque at full and at CAREFUL's 85% current
            group["netTorque"] = [
                max(0.0, motor_wheel_torque(motor, current * fraction, 1)) * count
                for fraction in (1.0, 0.85)]
            return group
        group.update(stallSample=sample(0.0, 12.0), speedSample=sample(speed / radius, 12.0))
        nominal, stall, torque, free_current = 12.0, 1.0, motor.torque(1.0), 0.0
        free_speed = free_speed if free_speed is not None else 1e100
    group.update(current=current, count=count,
                 motor={"nominalVoltage": nominal, "stallCurrent": stall, "stallTorque": torque,
                        "freeCurrent": free_current, "freeSpeed": free_speed})
    return group


def prepare(auto: Any) -> Tuple[ConfigHandle, "RouteHandle", Tuple[int, Optional[float]]]:
    """``(config, route, planning)`` a build of ``auto`` under the active
    config reads: the core's reading of the config, the route as authored and
    the planning mode and wait, after the checks a build makes before the
    core sees them, in the order they were always made. Says the planning
    decision's line."""
    from ._route_serializer import require_crossings_in_pack
    planning = planning_of(route_config(auto._replays_planning, auto._robot_plan_wait_s))
    if not Tempo.is_ready():
        raise unconfigured()
    config = config_handle(Tempo.config())
    # each leg's Speed resolves first, then the angular caps
    levels = auto._speed_levels
    if levels:
        from .speed import _INDEX
        for level in levels[:len(auto._segments)]:
            if level is not None:
                config.speed(_INDEX[level])
    config.angular()
    route = auto._authored_route()
    require_crossings_in_pack(auto._segments)
    return config, route, planning


def unconfigured() -> RuntimeError:
    return RuntimeError(
        "[Tempo] a route cannot be driven before the robot states its config and"
        " game pack; call Tempo.configure(...) first")


def read_route(blob: str) -> RouteHandle:
    """the core's reading of an authored-route blob."""
    encoded = blob.encode("utf-8")
    ptr = _lib.tempo_route_new_v1(encoded, len(encoded))
    if not ptr:
        raise _rejected(last_error())
    return RouteHandle(ptr, blob)


def _rejected(why: str) -> TempoException:
    return TempoException(
        "the Tempo core rejected this route: " + why
        + ". This is a Tempo bug, please report the route and the log")


# authoring refusal codes by tempo_auto_new_v2's problem code, as
# _authoring.query raises them
_PROBLEMS = {1: ValueError, 2: ValueError, 3: ValueError, 4: RuntimeError, 5: ValueError,
             6: TempoException}


def route_problem(code: int, why: str) -> BaseException:
    """what ``tempo_auto_new_v2`` reports: ``code`` 0 is a route the core
    rejects, else the authoring refusal's type with the core's text."""
    kind = _PROBLEMS.get(code)
    return _rejected(why) if kind is None else kind(why)


def new_runtime(pack: Any, config: ConfigHandle, route: RouteHandle, alliance: int,
                planning: Tuple[int, Optional[float]]) -> int:
    """a core runtime built from ``config`` and ``route``; raises what the
    core refuses."""
    if config.core_refusal is not None:
        raise _rejected(config.core_refusal)
    code = ctypes.c_uint8(0)
    mode, wait = planning
    ptr = _lib.tempo_auto_new_v2(pack.handle(), config.ptr, route.ptr, alliance, mode,
                                 math.nan if wait is None else wait, ctypes.byref(code))
    if not ptr:
        # read on this thread, before anything else can overwrite it
        raise route_problem(code.value, last_error())
    return ptr


def new_warmup_runtime(pack: Any, config: ConfigHandle, route: RouteHandle,
                       alliance: int) -> int:
    """a core runtime built from ``config`` and ``route`` as a binding's
    warm-up (``config.warmup``): the core says nothing about how its legs
    drive. Raises what the core refuses."""
    document = json.loads(route.text(config, pack))
    document["config"]["warmup"] = True
    data = json.dumps(document).encode("utf-8")
    ptr = _lib.tempo_auto_new(pack.handle(), data, len(data), alliance)
    if not ptr:
        raise RuntimeError(last_error())
    return ptr


def _route_json(route: RouteHandle, config: ConfigHandle, pack: Any) -> str:
    if config.core_refusal is not None:
        raise _rejected(config.core_refusal)
    buffer = ctypes.create_string_buffer(8192)
    length = _lib.tempo_route_json_v1(route.ptr, config.ptr, buffer, len(buffer))
    if length > len(buffer):
        buffer = ctypes.create_string_buffer(length)
        length = _lib.tempo_route_json_v1(route.ptr, config.ptr, buffer, len(buffer))
    if length < 0:
        reason = last_error()
        # the pair does not resolve: a runtime built from it says why, and of
        # which type
        ptr = new_runtime(pack, config, route, 0, (0, None))
        _lib.tempo_auto_free(ptr)
        raise RuntimeError(reason)
    return buffer.raw[:length].decode("utf-8")


def route_frame(definition: Any) -> RouteHandle:
    """the frame of the frozen route ``definition`` as the core holds it: its
    start, origin alliance, zones and look-ahead, with one leg that stays on
    its start in place of its own. A drive to its start is made from it
    (:func:`connector`), which keeps none of the legs; read once per route
    and look-ahead."""
    from ._route_serializer import _document

    def read() -> RouteHandle:
        start = definition["start_pose"]
        frame = _document(start, definition["origin_alliance"], (),
                          definition["avoid_mask"], list(definition["custom_avoid_zones"]),
                          None, segment_levels=(), preplan_ahead=definition["preplan_ahead"])
        frame["segments"] = [{
            "target": [start.x_m, start.y_m], "constraints": [1.0, 1.0, 1.0, 0.0, 0.0, 0.0],
            "rotation": {"startHeadingRad": start.heading_rad, "faceTravel": False,
                         "keyframes": []},
            "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
            "hasUntil": False, "followBase": "TRAJECTORY", "followScalar": 0.0,
            "curveStyle": "SMOOTH"}]
        return read_route(json.dumps(frame))

    slot = definition.get("route_slot")
    if slot is None:
        return read()
    return slot.get(("frame", definition["preplan_ahead"]), read)


def connector(frame: RouteHandle, config: ConfigHandle, pack: Any, start: Any,
              radius_m: float, free_heading: bool) -> Tuple[RouteHandle, List[float]]:
    """the drive a Setlist runs from ``start`` to the start of the route whose
    frame is ``frame`` (``tempo_route_connector_v1``), and its one leg: target
    x, y, its eight limits, the heading it starts on and the heading it
    arrives on, NaN for none. A start off the field raises what the core's
    ``connector`` query raises for it."""
    pose = (ctypes.c_double * 3)(start.x_m, start.y_m, start.heading_rad)
    leg = (ctypes.c_double * 12)()
    code = ctypes.c_uint8(0)
    ptr = _lib.tempo_route_connector_v1(frame.ptr, config.ptr, pack.handle(), pose, radius_m,
                                        1 if free_heading else 0, leg, ctypes.byref(code))
    if not ptr:
        # read on this thread, before anything else can overwrite it
        why = last_error()
        if code.value == 7:
            # the start is off the field: the query names it in Python's spelling
            from ._authoring import query
            pose = [start.x_m, start.y_m, start.heading_rad]
            query({"op": "connector", "route": {}, "start": pose, "entry": pose,
                   "radius": radius_m, "constraints": [0.0] * 8}, pack)
            raise _rejected(why)
        raise route_problem(code.value, why)
    return RouteHandle(ptr, ""), list(leg)


def planning_of(keys: dict) -> Tuple[int, Optional[float]]:
    """the planning mode and plan wait ``tempo_auto_new_v2`` takes for a
    route's planning keys (``_planning_mode.route_config``)."""
    mode = keys.get("planningMode")
    return ({None: 0, "replay": 1, "robot": 2}[mode], keys.get("planWaitS"))


def forget_for_testing() -> None:
    """drop every config handle kept."""
    global _handles
    _handles = []
