"""Startup pack discovery; explicit selections bypass filesystem access."""

from pathlib import Path
import sys
from typing import Callable, Optional, Set

from .game_pack import GamePack
from .types import TempoException


def deploy_directory() -> Path:
    try:
        import wpilib
    except ModuleNotFoundError as error:
        if error.name != "wpilib":
            raise
        return Path.cwd() / "deploy"
    from . import _wpi_compat
    return Path(_wpi_compat.deploy_directory())


_said: Set[str] = set()


def _say(warning: str) -> None:
    """print ``warning`` once per process, however often the config is applied."""
    if warning in _said:
        return
    _said.add(warning)
    from . import _console
    _console.say_here(warning, file=sys.stderr)


def load_active_pack(deploy: Path, warn: Optional[Callable[[str], None]] = None) -> GamePack:
    """the pack in ``deploy/tempo``, else the bundled default. ``game.toml`` is
    the pack whenever it is there, and the others are named to ``warn`` and
    ignored, as Java and C++ do for the packs a GradleRIO deploy leaves on the
    robot. The messages carry no ``build.gradle`` advice: ``robotpy deploy``
    replaces the deployed folder. A lone pack under another name loads with a
    warning.
    Several packs with no ``game.toml`` among them give no way to choose and
    are refused."""
    from .tempo_facade import Tempo
    if warn is None:
        warn = _say
    directory = deploy / "tempo"
    try:
        # by UTF-8 bytes, the order Java and C++ list them in
        names = sorted((p.name for p in directory.iterdir() if p.name.lower().endswith(".toml")),
                       key=lambda name: name.encode("utf-8", "surrogateescape"))
    except FileNotFoundError:
        return Tempo.bundled_game_pack()
    except NotADirectoryError:
        raise TempoException("[Tempo] deploy/tempo must be a directory") from None
    if not names:
        return Tempo.bundled_game_pack()
    if "game.toml" in names:
        name = "game.toml"
        if not (directory / name).is_file():
            raise TempoException("[Tempo] deploy/tempo/game.toml must be a regular file")
        if len(names) > 1:
            warn("[Tempo] ignoring extra game packs in deploy/tempo: "
                 + ", ".join(other for other in names if other != "game.toml")
                 + ". Only game.toml is loaded. Delete them from the project.")
    elif len(names) > 1:
        raise TempoException(
            "[Tempo] deploy/tempo holds several game packs and none is named game.toml ("
            + ", ".join(names) + "); name the one to load game.toml and delete the others.")
    else:
        name = names[0]
        if not (directory / name).is_file():
            raise TempoException(f"[Tempo] deploy/tempo/{name} must be a regular file")
        warn(f"[Tempo] loaded the game pack deploy/tempo/{name}; name it game.toml.")
    return GamePack.load(directory / name)
