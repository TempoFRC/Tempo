"""a command's physical footprint effect, used to infer per-segment/state RobotExtension."""
from dataclasses import dataclass
from enum import Enum
from typing import Optional, Union

from .robot_extension import RobotExtension


@dataclass(frozen=True)
class CommandEffect:
    """set/while_running target a named (Tempo.extensions()) or inline RobotExtension;
    clear reverts to none; none has no effect."""

    class Kind(Enum):
        NONE = "none"
        SET = "set"
        CLEAR = "clear"
        WHILE_RUNNING = "while_running"

    kind: "CommandEffect.Kind"
    inline_extension: Optional[RobotExtension] = None
    extension_name: Optional[str] = None

    @staticmethod
    def none() -> "CommandEffect":
        return CommandEffect(CommandEffect.Kind.NONE)

    @staticmethod
    def clear() -> "CommandEffect":
        return CommandEffect(CommandEffect.Kind.CLEAR)

    @staticmethod
    def set(target: Union[RobotExtension, str]) -> "CommandEffect":
        return CommandEffect._make(CommandEffect.Kind.SET, target)

    @staticmethod
    def while_running(target: Union[RobotExtension, str]) -> "CommandEffect":
        return CommandEffect._make(CommandEffect.Kind.WHILE_RUNNING, target)

    @staticmethod
    def _make(kind: "CommandEffect.Kind", target: Union[RobotExtension, str]) -> "CommandEffect":
        if isinstance(target, RobotExtension):
            return CommandEffect(kind, inline_extension=target)
        return CommandEffect(kind, extension_name=str(target))
