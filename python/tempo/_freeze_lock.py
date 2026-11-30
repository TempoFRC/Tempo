"""the one lock every freeze transaction takes.

lives outside tempo.wpi so that freezing a bare Composer (building a
TempoAuto for sim or tests) does not import the wpi layer, importing
tempo.wpi requires robotpy, and the core must work without it.
"""

from __future__ import annotations

import threading

lock = threading.RLock()
