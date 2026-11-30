"""the legs one occurrence of a route drives when a Setlist run adds its own
commands: copies of the route's legs with the run's leg commands merged in,
and footprint inference run again over them. The route's own legs never
change. Mirrors the Java ``RunMerge``."""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Any, Callable, List, NamedTuple, Optional, Sequence, Tuple


class RunTrigger(NamedTuple):
    """a ``run`` a run adds to a leg, and the end of its window when it has one."""
    condition: Any
    command: Any
    end_fraction: Optional[float] = None


@dataclass(frozen=True)
class LegHooks:
    """the commands one run of a route adds to one of its legs (``leg``
    counts from 0), merged into that occurrence alone: each list follows the
    path's own, ``end_when`` ends the leg when either check does, the shorter
    give-up time wins, and a ``run_on_failure`` beside the path's own runs
    with it."""
    leg: int
    run_before: Tuple[Any, ...] = ()
    run_after: Tuple[Any, ...] = ()
    triggers: Tuple[RunTrigger, ...] = ()
    end_when: Optional[Callable[[], bool]] = None
    give_up_after_s: Optional[float] = None
    run_on_failure: Any = None


@dataclass(frozen=True)
class RunEffects:
    """the commands a run runs across its whole route, which footprint
    inference reads as running before the first leg, during every leg and
    after the last."""
    before: Tuple[Any, ...] = ()
    during: Tuple[Any, ...] = ()
    after: Tuple[Any, ...] = ()
    drive_triggers: Tuple[RunTrigger, ...] = ()
    # the run's states its connecting drive watches, which that drive's one
    # leg carries.
    connector_triggers: Tuple[RunTrigger, ...] = ()

    def is_empty(self) -> bool:
        return not self.before and not self.during and not self.after and not self.drive_triggers


NO_EFFECTS = RunEffects()


class Recoveries:
    """the ``run_on_failure`` recoveries of one leg of one run when both the
    path and the run name one: the leg's single fail-case slot holds this, and
    the route adopts each member when the leg fails. It never runs itself."""

    __slots__ = ("members",)

    def __init__(self, path: Any, run: Any) -> None:
        self.members = (path, run)

    def getName(self) -> str:
        return " + ".join(_name(member) for member in self.members)

    # the name commands2 reads on robotpy 2027.0.0a7.
    get_name = getName


def _name(command: Any) -> str:
    from ._wpi_compat import name_of
    return name_of(command)


def prepare_segments(authored: Sequence[Any], legs: Sequence[LegHooks],
                    effects: RunEffects, registry: Any) -> tuple[List[Any], "TreeSlotLayout"]:
    """``authored``, the route's legs before footprint inference, with
    ``legs`` merged into their legs and the inferred footprint of every leg
    recomputed, counting ``effects`` as running before the first leg, during
    every leg and after the last."""
    from .extension_inference import infer_segment_extensions

    merged = list(authored)
    for leg in legs:
        merged[leg.leg] = _merge(merged[leg.leg], leg)
    if merged and effects.drive_triggers:
        from .composer import TimedTrigger
        from .condition import Kind
        triggers = list(merged[0].timed_triggers)
        for trigger in effects.drive_triggers:
            when = trigger.condition
            if when.kind is Kind.PROGRESS:
                triggers.append(TimedTrigger(trigger.command, when.value,
                    TimedTrigger.TimingMode.DRIVE_PROGRESS, len(triggers) + 1,
                    trigger.end_fraction))
            else:
                # a state the run watches rides on its first leg, armed to the
                # route's end.
                triggers.append(TimedTrigger(trigger.command, 0.0,
                    TimedTrigger.TimingMode.CONDITION, 0, None, when))
        merged[0] = replace(merged[0], timed_triggers=triggers)
    from ._tree_slots import TreeSlotLayout
    layout = TreeSlotLayout.build(merged)
    last = len(merged) - 1
    inference = [
        replace(spec,
                run_before=(list(effects.before) + list(spec.run_before)
                            if index == 0 else list(spec.run_before)),
                run_during=list(spec.run_during) + list(effects.during),
                run_after=(list(spec.run_after) + list(effects.after)
                           if index == last else list(spec.run_after)))
        for index, spec in enumerate(merged)]
    inferred = infer_segment_extensions(inference, registry)
    return [spec if inferred[index].extension == spec.extension
            else replace(spec, extension=inferred[index].extension)
            for index, spec in enumerate(merged)], layout


def _merge(spec: Any, leg: LegHooks) -> Any:
    """``spec`` with one run's commands for it merged in."""
    triggers = list(spec.timed_triggers)
    for trigger in leg.triggers:
        # an explicit trigger's identity is its position among all the leg's
        # triggers, as Composer.run numbers them.
        triggers.append(_timed_trigger(trigger, len(triggers) + 1))
    timeout_s = _shorter(spec.timeout_s, leg.give_up_after_s)
    fallback = spec.fail_case_fallback
    fail_timeout_s = spec.fail_case_timeout_s
    if leg.run_on_failure is not None:
        if fallback is None:
            # the leg's give-up time is its failure deadline, as it is for
            # Composer.
            fallback = leg.run_on_failure
            fail_timeout_s = timeout_s
        else:
            fallback = Recoveries(fallback, leg.run_on_failure)
    return replace(
        spec,
        run_before=list(spec.run_before) + list(leg.run_before),
        run_during=list(spec.run_during),
        run_after=list(spec.run_after) + list(leg.run_after),
        timed_triggers=triggers,
        until=_either(spec.until, leg.end_when),
        timeout_s=timeout_s,
        fail_case_timeout_s=fail_timeout_s,
        fail_case_fallback=fallback)


def _timed_trigger(trigger: RunTrigger, declaration_id: int) -> Any:
    """the trigger ``Composer.run`` builds for ``trigger``, at position
    ``declaration_id``."""
    from .composer import TimedTrigger
    from .condition import Kind

    when, command = trigger.condition, trigger.command
    kind = when.kind
    if kind is Kind.PROGRESS:
        return TimedTrigger(command, when.value, TimedTrigger.TimingMode.PATH_PROGRESS,
                            declaration_id, trigger.end_fraction)
    if kind is Kind.MATCH_TIME:
        return TimedTrigger(command, when.value, TimedTrigger.TimingMode.AUTO_SECONDS)
    if kind is Kind.REMAINING:
        return TimedTrigger(command, when.value, TimedTrigger.TimingMode.CONDITION, 0,
                            None, when)
    if kind in (Kind.PASSED, Kind.ENTERED, Kind.EXITED, Kind.INSIDE, Kind.PREDICATE,
                Kind.NEAR, Kind.AND, Kind.OR, Kind.NOT, Kind.WHILE, Kind.ROUTE):
        return TimedTrigger(command, 0.0, TimedTrigger.TimingMode.CONDITION, 0, None, when)
    raise ValueError("[Tempo] an always condition has no moment to run a command at")


def _shorter(first: Optional[float], second: Optional[float]) -> Optional[float]:
    if first is None:
        return second
    if second is None:
        return first
    return min(first, second)


def _either(first: Optional[Callable[[], bool]],
            second: Optional[Callable[[], bool]]) -> Optional[Callable[[], bool]]:
    if first is None:
        return second
    if second is None:
        return first
    return lambda: bool(first()) or bool(second())
