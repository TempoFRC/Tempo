"""the alliance source's answer as the robot loop read it, kept for the rest of
that loop's pre-planning.

While disabled, every warmed route checks on each loop that its runtime still
matches the alliance source (``TempoAuto.warm_consistent``). The registry's
look for routes to build again ahead of a pick (``_auto_registry``) compares
the same answer, and takes the loop's reading instead of asking the source
again: on a roboRIO one read through RobotPy costs a few hundred microseconds.
Only a read the loop's own thread makes counts, so a helper building a route
never stands in for the loop.
"""

from __future__ import annotations

import threading
from typing import Any, Optional, Tuple

_loop = 0
_thread: Optional[int] = None
_read_on = -1
_answer: Any = None


def loop_started() -> None:
    """a pre-planning loop starts on the calling thread."""
    global _loop, _thread
    _loop += 1
    _thread = threading.get_ident()


def note(answer: Any) -> Any:
    """``answer`` is what the alliance source said just now; it is kept for the
    rest of the loop when the loop's thread asked. Returns ``answer``."""
    global _read_on, _answer
    if threading.get_ident() == _thread:
        _answer = answer
        _read_on = _loop
    return answer


def this_loop() -> Tuple[bool, Any]:
    """whether the loop's thread read the alliance source in this loop, and
    what it answered."""
    return _read_on == _loop, _answer


def reset_for_testing() -> None:
    global _loop, _thread, _read_on, _answer
    _loop = 0
    _thread = None
    _read_on = -1
    _answer = None
