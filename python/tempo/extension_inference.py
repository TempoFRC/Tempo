"""Build-time footprint inference (spec §4): port of the editor's safe-envelope sticky walk."""
from dataclasses import replace
from typing import Any, List

from .robot_extension import RobotExtension
from .command_effect import CommandEffect
from .command_registry import CommandRegistry


def _during(spec) -> List[Any]:
    """during-phase commands: run_during + every timed-trigger command (at-phase).
    None commands (e.g. a TimedTrigger with command=None) are excluded here so callers
    never need to guard against None handles."""
    return [c for c in list(spec.run_during) + [t.command for t in spec.timed_triggers]
            if c is not None]


def infer_segment_extensions(specs, registry: CommandRegistry) -> list:
    """returns a new list of segment specs with inferred extensions (idempotent; input not mutated).
    the command sticky-walk is kept separate from each segment's explicit extension."""
    out = []
    sticky = RobotExtension.none()
    for spec in specs:
        # before-phase set/clear land before the drive
        for c in spec.run_before:
            if c is None:
                continue
            r = registry.effect_for(c)
            if r is None:
                continue
            if r.kind is CommandEffect.Kind.SET:
                sticky = r.ext
            elif r.kind is CommandEffect.Kind.CLEAR:
                sticky = RobotExtension.none()
        # planning footprint = sticky ∪ during/at set|while_running
        command_ext = sticky
        for c in _during(spec):
            r = registry.effect_for(c)
            if r is not None and r.kind in (CommandEffect.Kind.SET, CommandEffect.Kind.WHILE_RUNNING):
                command_ext = command_ext.union(r.ext)
        # explicit (non-none) extension wins; else the inferred command extension
        final_ext = command_ext if spec.extension.is_none else spec.extension
        out.append(spec if final_ext == spec.extension else replace(spec, extension=final_ext))
        # persist during/at then after set/clear (while_running never persists)
        for c in _during(spec):
            r = registry.effect_for(c)
            if r is None:
                continue
            if r.kind is CommandEffect.Kind.SET:
                sticky = r.ext
            elif r.kind is CommandEffect.Kind.CLEAR:
                sticky = RobotExtension.none()
        for c in spec.run_after:
            if c is None:
                continue
            r = registry.effect_for(c)
            if r is None:
                continue
            if r.kind is CommandEffect.Kind.SET:
                sticky = r.ext
            elif r.kind is CommandEffect.Kind.CLEAR:
                sticky = RobotExtension.none()
    return out
