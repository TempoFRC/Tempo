"""Named-extension and command-effect registries (build-time footprint inference)."""
from dataclasses import dataclass
from typing import Any, Dict, Optional

from .robot_extension import RobotExtension
from .command_effect import CommandEffect
from ._native_hooks import source_of


class ExtensionRegistry:
    """named robot extensions, referenced by name in CommandEffect."""

    def __init__(self) -> None:
        self._by_name: Dict[str, RobotExtension] = {}

    def define(self, name: str, extension: RobotExtension) -> "ExtensionRegistry":
        self._by_name[name] = extension
        return self

    def get(self, name: str) -> Optional[RobotExtension]:
        return self._by_name.get(name)

    def clear(self) -> None:
        self._by_name.clear()


@dataclass(frozen=True)
class ResolvedEffect:
    """a command's effect with its extension resolved: none() for Clear / dangling name."""
    kind: CommandEffect.Kind
    ext: RobotExtension


class CommandRegistry:
    """binds commands to footprint effects, keyed by the command object (identity for objects,
    value for strings: both work as plain dict keys).

    Name resolution is LAZY: ``effect_for()`` looks up the named extension at call time so
    that ``bind()`` before ``define()`` still resolves correctly.
    """

    def __init__(self, extensions: ExtensionRegistry) -> None:
        self._extensions = extensions
        # store raw CommandEffect (kind != NONE only); resolution happens in effect_for().
        self._by_command: Dict[Any, CommandEffect] = {}
        self._by_id: Dict[str, Any] = {}

    def bind(self, id: str, command: Any, effect: CommandEffect) -> "CommandRegistry":
        if command is None:
            return self  # None is not a command; nothing to bind
        self._by_id[id] = command
        if effect.kind is not CommandEffect.Kind.NONE:
            self._by_command[command] = effect
        return self

    def get(self, id: str) -> Any:
        return self._by_id.get(id)

    def effect_for(self, command: Any) -> Optional[ResolvedEffect]:
        """resolve lazily (fresh each call: no caching) so binding order never matters."""
        effect = self._by_command.get(command)
        if effect is None:
            # a native hook answers for the callable it was made from.
            source = source_of(command)
            if source is not None:
                effect = self._by_command.get(source)
        if effect is None:
            return None
        # the extension is looked up here, at call time.
        if effect.kind is CommandEffect.Kind.CLEAR:
            ext = RobotExtension.none()
        elif effect.inline_extension is not None:
            ext = effect.inline_extension
        else:
            # named extension, dangling resolves to none()
            ext = self._extensions.get(effect.extension_name) or RobotExtension.none()
        return ResolvedEffect(effect.kind, ext)

    def clear(self) -> None:
        self._by_command.clear()
        self._by_id.clear()
