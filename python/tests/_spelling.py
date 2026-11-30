"""the commands2 method spelling of the installed RobotPy, for a test's own
command written by protocol.

RobotPy 2026 and 2027.0.0a6.post1 call ``isFinished`` and ``getName``;
2027.0.0a7 calls ``is_finished`` and ``get_name``, and Tempo reads a command
under that one spelling. :func:`protocol_command` keeps each method a test
class defines under the spelling the installed commands2 calls, as robot code
for that year writes it. It imports nothing from RobotPy but commands2, so a
test that runs without RobotPy uses it too; there, Tempo reads the camelCase
spelling.
"""

from __future__ import annotations

try:
    import commands2  # type: ignore[import]
except ImportError:
    commands2 = None

#: whether the installed commands2 spells its methods in snake_case.
SNAKE = commands2 is not None and hasattr(commands2.Command, "is_finished")

#: the command and subsystem methods a test class overrides, under their 2026
#: spelling.
OVERRIDES = ("isFinished", "getRequirements", "getName", "runsWhenDisabled",
             "getInterruptionBehavior", "simulationPeriodic")


def snake_case(camel: str) -> str:
    """``isFinished`` -> ``is_finished``."""
    out = []
    for i, ch in enumerate(camel):
        if ch.isupper() and i and not camel[i - 1].isupper():
            out.append("_")
        out.append(ch.lower())
    return "".join(out)


def keep_native_spelling(cls: type) -> type:
    """``cls`` with each method in :data:`OVERRIDES` it defines under the
    installed commands2's spelling only."""
    if SNAKE:
        for camel in OVERRIDES:
            if camel in cls.__dict__:
                setattr(cls, snake_case(camel), cls.__dict__[camel])
                delattr(cls, camel)
    return cls


protocol_command = keep_native_spelling
