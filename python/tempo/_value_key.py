"""a config's values as one comparable tuple, for caches of what is derived
from it. A resolved config is frozen and keeps Tempo's own values to itself,
but an object of robot code's it holds, such as a motor model, can change, so
a cache keyed by the object alone could serve values the config no longer
states.

Plain values stand for themselves, with every NaN as one marker so a NaN field
compares equal to itself. Lists, tuples and dicts become tuples of their
items' keys, led by their type where it is one of robot code's own (an
offset tuple with its own units reads differently), and an object with a
``__dict__`` or ``__slots__`` its type and its attributes' keys, a callable
one held as itself as well. A live setting's supplier (:class:`ByIdentity`) is
keyed as itself and never entered: what it answers is compared where it is
sampled, and what it reaches, such as a whole robot, is no value of the config.
Anything else (a function, a WPILib motor model) is compared as itself: by
identity unless its type defines equality, and held by the key, so a later
object cannot take its place. On x86 keying a whole config
takes about 16 us, against about 290 us for the flow request it lets a rebuild
reuse; keying the inputs of the angular caps about 10 us, against about 85 us
to work them out.
"""

from __future__ import annotations

import functools
import types
from typing import Any

_PLAIN = (bool, int, str, bytes, type(None))
# deeper than any config nests; past it a value is compared as itself
_MAX_DEPTH = 16


class _NaN:
    """the one marker every NaN keys as."""

    def __repr__(self) -> str:
        return "NaN"


NAN = _NaN()


class _Typed:
    """the type of a list, tuple or dict of robot code's own, leading its key."""

    __slots__ = ("kind",)

    def __init__(self, kind: type) -> None:
        self.kind = kind

    def __eq__(self, other: Any) -> bool:
        return isinstance(other, _Typed) and other.kind is self.kind

    def __hash__(self) -> int:
        return hash(self.kind)


class ByIdentity:
    """what holds a live setting's supplier: keyed as itself, with nothing
    behind it read."""

    __slots__ = ()


# callables compared as themselves: functions, methods and the like, whose
# behaviour their identity names, and live settings' suppliers. A callable
# object of any other type, such as a motor model, is keyed by its attributes,
# which its calls may read.
_ROUTINES = (types.FunctionType, types.MethodType, types.BuiltinFunctionType,
             types.BuiltinMethodType, functools.partial, type, ByIdentity)


def value_key(value: Any, depth: int = 0) -> Any:
    """``value``'s contents as nested tuples: equal keys, equal values."""
    if isinstance(value, float):
        return NAN if value != value else value
    if isinstance(value, _PLAIN):
        return value
    if depth >= _MAX_DEPTH:
        return value
    depth += 1
    if isinstance(value, (tuple, list)):
        items = tuple(value_key(item, depth) for item in value)
        kind = type(value)
        return items if kind is tuple or kind is list else (_Typed(kind),) + items
    if isinstance(value, dict):
        kind = type(value)
        return (dict if kind is dict else _Typed(kind),) + tuple(
            (key, value_key(item, depth)) for key, item in value.items())
    if isinstance(value, _ROUTINES):
        return value
    attributes = getattr(value, "__dict__", None)
    if attributes is not None:
        # a callable object is also held as itself, as it always was, so two
        # of them never key alike whatever state their attributes miss
        lead = (type(value), value) if callable(value) else (type(value),)
        return lead + tuple(
            (name, value_key(item, depth)) for name, item in attributes.items())
    names = _slot_names(type(value))
    if names:
        lead = (type(value), value) if callable(value) else (type(value),)
        return lead + tuple(
            (name, value_key(getattr(value, name, None), depth)) for name in names)
    return value


_slots_by_type: dict = {}


def _slot_names(kind: type) -> tuple:
    """the slots ``kind`` and its bases declare."""
    names = _slots_by_type.get(kind)
    if names is None:
        found = []
        for cls in kind.__mro__:
            declared = cls.__dict__.get("__slots__", ())
            found.extend((declared,) if isinstance(declared, str) else declared)
        names = tuple(name for name in found if name not in ("__dict__", "__weakref__"))
        _slots_by_type[kind] = names
    return names


def same(left: Any, right: Any) -> bool:
    """whether two keys are equal; a held value whose equality cannot answer
    counts as different."""
    try:
        return bool(left == right)
    except Exception:  # noqa: BLE001 - an odd __eq__ only costs a cache miss
        return False
