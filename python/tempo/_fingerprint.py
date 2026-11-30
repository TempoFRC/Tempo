"""what an auto holds, as a string: two autos with equal strings drive and run
the same. The registry compares two autos made under one name by it. Equal
strings mean equal content within this process only; the strings are not
compared across languages.

A route is its serialized core route, the JSON its runtime is built from,
with its odometry setting and each hook by kind, leg and key. Only what can be
compared by its code is keyed by code: a plain function, or a lambda that
captures nothing, by its code's file, first line and name with its qualified
name, and Tempo's own hook wrappers by the function they wrap. Everything else
is keyed by identity: a command object, a function that captures values, a
``functools.partial``, a bound method, and every check a route or a run reads
(``run`` and ``when`` predicates, ``end_when`` and ``until`` checks). Two
autos that differ only in a captured value, a partial's arguments, a method's
object or a command's object therefore never compare equal. An identity key is
an ``id()`` whose object is held here, so the id is not reused while the key
can still be compared; the registry's reset releases them.
"""

from __future__ import annotations

import sys
import threading
import types
from typing import Any, Dict, Mapping, Optional

_held_lock = threading.Lock()
# the objects identity keys name, by id, held so no id is reused.
_held: Dict[int, Any] = {}

# values a Condition's value is compared by: they carry their content in their
# repr.
_PLAIN = (bool, int, float, str, bytes, type(None))


def identity_key(value: Any) -> str:
    """``value`` itself: equal only to the same object."""
    with _held_lock:
        _held[id(value)] = value
    return f"id:{id(value)}:{type(value).__module__}.{type(value).__qualname__}"


def callable_key(value: Any) -> str:
    """a plain function or a lambda that captures nothing by the code it runs;
    any other callable by identity."""
    if isinstance(value, types.FunctionType) and not value.__closure__:
        code = value.__code__
        return (f"{code.co_filename}:{code.co_firstlineno}:{code.co_name}:"
                f"{value.__qualname__}")
    return identity_key(value)


def hook_key(value: Any) -> str:
    """a hook: Tempo's wrappers of robot-code callables by what they wrap,
    any other hook by identity unless it is a callable keyed by its code."""
    from ._command_base import is_command
    from ._native_hooks import Window, _NativeHook
    if isinstance(value, _NativeHook):
        key = f"{type(value).__qualname__}({callable_key(value.source)}"
        if isinstance(value, Window) and value.on_end is not None:
            key += f", {callable_key(value.on_end)}"
        timeout = getattr(value, "timeout_s", None)
        if timeout is not None and timeout == timeout:
            key += f", timeout {timeout!r}"
        return key + f"|{sorted(identity_key(r) for r in value.requirements)})"
    if is_command(value) or not callable(value):
        return identity_key(value)
    return callable_key(value)


def condition_key(value: Any) -> str:
    """a check a route or a run reads: a ``Condition`` by its kind, name, a
    plain value and its predicate by identity; any other check by
    identity."""
    from .condition import Condition
    if isinstance(value, Condition):
        if value._parts:
            return (f"Condition({value._kind}, ["
                    + ", ".join(condition_key(part) for part in value._parts) + "])")
        held = value._value
        shown = repr(held) if isinstance(held, _PLAIN) else identity_key(held)
        predicate = value._predicate
        return (f"Condition({value._kind}, {value._name!r}, {shown},"
                f" {'' if predicate is None else identity_key(predicate)}, {value._point!r})")
    return identity_key(value)


def release_for_testing() -> None:
    """let go of every object an identity key holds."""
    with _held_lock:
        _held.clear()


def route(definition: Mapping[str, Any]) -> str:
    """a frozen route definition: its core route with its hooks."""
    from ._route_serializer import serialize
    from dataclasses import replace
    from .tempo_auto import _starting_at
    from ._geometry import _Point, _Pose
    from .config import _legs_under
    from .tempo_facade import Tempo
    start = definition["start_pose"]
    segments = list(definition["segments"])
    # what a leg leaves to the robot is compared under one robot config, so two
    # routes frozen on either side of a live change still compare equal
    if Tempo.is_ready():
        segments = list(_legs_under(segments, definition.get("leg_replanning", ()),
                                    Tempo.config().replan_settings))
    if start is None:
        # a route with no start pose is compared as authored, from a placeholder
        start = _Pose(0.0, 0.0, 0.0)
        segments = _starting_at(segments, 0.0)
    # a target a run reads stands in as the origin; what reads it is keyed below
    segments = [replace(spec, target=_Point(0.0, 0.0), target_supplier=None)
                if spec.target_supplier is not None else spec for spec in segments]
    serialized = serialize(
        start, definition["origin_alliance"], segments,
        definition["avoid_mask"], list(definition["custom_avoid_zones"]),
        definition["preplan_ahead"], start_bias=definition.get("start_bias"))
    if serialized is None:
        raise RuntimeError(
            "[Tempo] two autos named alike are compared once the robot states its"
            " config and game pack; call Tempo.configure(...) first")
    if definition["start_pose"] is None:
        serialized = "startless|" + serialized
    hooks = ";".join(f"{hook.kind}@{hook.leg}={hook_key(hook.command)}"
                     for hook in definition["hooks"])
    checks = []
    for leg, spec in enumerate(definition["segments"]):
        if spec.until is not None:
            checks.append(f"{leg}:until={condition_key(spec.until)}")
        for trigger in spec.timed_triggers:
            if trigger.condition is not None:
                checks.append(f"{leg}:at={condition_key(trigger.condition)}")
        if spec.target_supplier is not None:
            checks.append(f"{leg}:to={identity_key(spec.target_supplier.source())}")
        for aim in spec.aims:
            # the serialized route carries a supplied aim's kind alone.
            suppliers = (aim._angle_supplier, aim._point_supplier, aim._supplier,
                         aim._condition)
            checks.append(f"{leg}:aim=" + ",".join(
                "" if supplier is None else identity_key(supplier) for supplier in suppliers))
    finals = ",".join(identity_key(action) for action in definition.get("finally", ()))
    return (f"route({serialized}|reset={definition['reset_odometry']}|hooks={hooks}"
            f"|checks={';'.join(checks)}|finally={finals})")


def of(auto: Any) -> Optional[str]:
    """the content of a Setlist or a Composer, freezing it, or of a
    calibration auto; None for any other auto, whose content Tempo cannot
    see."""
    from .composer import Composer
    if isinstance(auto, Composer):
        return "composer:" + route(auto._freeze())
    setlists = sys.modules.get("tempo.wpi.setlist")
    if setlists is not None and isinstance(auto, setlists.Setlist):
        return "setlist:" + auto._fingerprint()
    calibration = sys.modules.get("tempo.calibration")
    if calibration is not None and isinstance(auto, calibration._Routine):
        return "calibration:" + auto._fingerprint()
    return None


def is_frozen(auto: Any) -> bool:
    """whether ``auto`` is a Setlist or a Composer that has frozen."""
    from .composer import Composer
    if isinstance(auto, Composer):
        return auto.is_frozen()
    setlists = sys.modules.get("tempo.wpi.setlist")
    return setlists is not None and isinstance(auto, setlists.Setlist) and auto._is_frozen()
