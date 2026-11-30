"""the ``when`` checks a route's condition trees read, each in one slot.

Slots are numbered as the route serializer numbers them: leg by leg, each
leg's triggers and then its aims, each tree left to right, a check met before
keeping its slot. The robot code answers slot ``n`` in bit ``63 - n`` of a
tick's when bits, beside the low bits that answer a leg's own ``when``
triggers, so a route's slots and any one leg's triggers or aims number at most
64 together. Each tick asks only the checks that can matter then: those of the
current leg's trees and of every route-wide tree armed by a leg up to it. A
plain ``when`` trigger reading a check a tree also reads takes the same answer,
so no check is asked twice in one tick. Java's ``TreeSlots`` decides alike.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Callable, List, Sequence, Tuple

# tests/fixtures/api/commandWorkflow.json, messages.conditionBudget
BUDGET = ("[Tempo] this route reads {checks} distinct when checks and one of its legs has"
          " {triggers} run triggers or aims of its own; one loop answers at most 64 of them"
          " together. Read one check object where several conditions need it, or combine"
          " checks into one lambda")


@dataclass(frozen=True)
class TreeSlotLayout:
    """Immutable check numbering and leg membership shared by a frozen route's runs.

    Each tick asks the current leg's trees, route-wide trees armed by a leg
    up to it, and its plain ``when`` triggers, ``when`` aims and ``end_when``.
    One check object read in several of those places is asked once.
    Java's ``TreeSlots`` decides alike.
    """

    checks: Tuple[Callable[[], bool], ...]
    _leg_checks: Tuple[Tuple[Callable[[], bool], ...], ...]
    _leg_slots: Tuple[Tuple[int, ...], ...]
    _trigger_checks: Tuple[Tuple[int, ...], ...]
    _aim_checks: Tuple[Tuple[int, ...], ...]
    _until_check: Tuple[int, ...]
    answer_count: int

    @classmethod
    def build(cls, segments: Sequence[Any]) -> "TreeSlotLayout":
        checks: List[Callable[[], bool]] = []
        own = [0] * len(segments)
        wide = [0] * len(segments)
        for leg, spec in enumerate(segments):
            for t in spec.timed_triggers:
                c = t.condition
                if c is None or not c.is_tree:
                    continue
                mask = _slots_of(c, checks)
                if c.route_wide_tree:
                    wide[leg] |= mask
                else:
                    own[leg] |= mask
            for a in spec.aims:
                if a.condition is not None and a.condition.is_tree:
                    own[leg] |= _slots_of(a.condition, checks)
        _leg_checks: List[Tuple[Callable[[], bool], ...]] = []
        _leg_slots: List[Tuple[int, ...]] = []
        _trigger_checks: List[Tuple[int, ...]] = []
        _aim_checks: List[Tuple[int, ...]] = []
        _until_check: List[int] = []
        most = 0
        armed = 0
        for leg, spec in enumerate(segments):
            armed |= wide[leg]
            mask = armed | own[leg]
            asked: List[Callable[[], bool]] = []
            slots: List[int] = []
            for slot, check in enumerate(checks):
                if mask >> slot & 1:
                    asked.append(check)
                    slots.append(slot)
            _trigger_checks.append(tuple(
                _plain_check(t.condition, asked, slots) for t in spec.timed_triggers[:64]))
            _aim_checks.append(tuple(
                _plain_check(a.condition, asked, slots) for a in spec.aims[:64]))
            _until_check.append(
                -1 if spec.until is None else _index_of(spec.until, asked, slots))
            _leg_checks.append(tuple(asked))
            _leg_slots.append(tuple(slots))
            most = max(most, len(asked))
        triggers = max((max(len(spec.timed_triggers), len(spec.aims))
                        for spec in segments), default=0)
        if len(checks) + triggers > 64:
            raise ValueError(BUDGET.format(checks=len(checks), triggers=triggers))
        return cls(tuple(checks), tuple(_leg_checks), tuple(_leg_slots),
                   tuple(_trigger_checks), tuple(_aim_checks), tuple(_until_check), most)


class TreeSlots:
    """One runtime's answers to the shared layout's checks, sampled once per tick."""

    __slots__ = ("layout", "_answers", "_leg")

    def __init__(self, layout: TreeSlotLayout) -> None:
        self.layout = layout
        self._answers = [False] * layout.answer_count
        self._leg = -1

    def ask(self, leg: int) -> None:
        """ask each check that can matter on leg ``leg`` once, for this tick."""
        self._leg = leg if 0 <= leg < len(self.layout._leg_checks) else -1
        if self._leg < 0:
            return
        answers = self._answers
        for index, check in enumerate(self.layout._leg_checks[leg]):
            answers[index] = bool(check())

    def ask_bits(self, leg: int) -> Tuple[int, int, int]:
        """:meth:`ask` on leg ``leg``, then this tick's :meth:`until` as 0 or
        1, :meth:`when_bits` and :meth:`aim_bits`. A leg with no checks
        answers 0 for each, since every check index on it is -1."""
        self.ask(leg)
        if self._leg < 0 or not self.layout._leg_checks[self._leg]:
            return 0, 0, 0
        return (1 if self.until() else 0), self.when_bits(), self.aim_bits()

    def when_bits(self) -> int:
        """this tick's when bits: tree slots from bit 63 down, the leg's plain
        when triggers from bit 0 up."""
        if self._leg < 0:
            return 0
        answers = self._answers
        bits = 0
        for index, slot in enumerate(self.layout._leg_slots[self._leg]):
            if slot >= 0 and answers[index]:
                bits |= 1 << (63 - slot)
        for bit, check in enumerate(self.layout._trigger_checks[self._leg]):
            if check >= 0 and answers[check]:
                bits |= 1 << bit
        return bits

    def aim_bits(self) -> int:
        """this tick's answers to the leg's plain when aims, aim ``i`` in bit ``i``."""
        if self._leg < 0:
            return 0
        answers = self._answers
        bits = 0
        for bit, check in enumerate(self.layout._aim_checks[self._leg]):
            if check >= 0 and answers[check]:
                bits |= 1 << bit
        return bits

    def until(self) -> bool:
        """this tick's answer to the leg's end_when check; False for none."""
        if self._leg < 0:
            return False
        check = self.layout._until_check[self._leg]
        return check >= 0 and self._answers[check]


def _slots_of(condition: Any, checks: List[Callable[[], bool]]) -> int:
    """the slots ``condition``'s tree reads, numbering checks met for the
    first time, a resumed run_while's held check after its tree's."""
    from .condition import Kind
    condition.tree(checks)
    mask = 0
    for leaf in condition.leaves():
        if leaf.kind is not Kind.PREDICATE:
            continue
        for slot, check in enumerate(checks):
            if check is leaf.predicate:
                mask |= 1 << slot
    if condition.resumes:
        mask |= 1 << condition.resume_slot(checks)
    return mask


def _index_of(check: Callable[[], bool], asked: List[Callable[[], bool]],
              slots: List[int]) -> int:
    """the index of ``check`` among ``asked``, added with no tree slot when new."""
    for index, known in enumerate(asked):
        if known is check:
            return index
    asked.append(check)
    slots.append(-1)
    return len(asked) - 1


def _plain_check(condition: Any, asked: List[Callable[[], bool]], slots: List[int]) -> int:
    """the check index of a plain when condition, adding its check; else -1."""
    from .condition import Kind
    if condition is None or condition.kind is not Kind.PREDICATE or condition.predicate is None:
        return -1
    return _index_of(condition.predicate, asked, slots)
