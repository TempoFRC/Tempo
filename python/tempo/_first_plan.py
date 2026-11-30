"""The words every binding reports for what a route's first leg drove, by the
core's ``tempo_auto_first_plan_source_v1`` code: the warm-up's plan, or a live
plan and why the warmed one was not taken. Java's ``FirstPlanSources`` and
C++'s ``first_plan_label`` hold the same table; each is checked against
``tests/fixtures/api/firstPlanSource.json``."""

from typing import Optional

_LABELS = (
    None,
    "warm-adopted plan",
    "live plan (no warmed plan)",
    "live plan (start offset beyond tolerance)",
    "live plan (clearance check failed)",
    "live plan (heading beyond tolerance)",
    "live plan (warmed plan did not fit the robot's motion)",
)


def label(code: int) -> Optional[str]:
    """the words for ``code``; None for 0, not yet decided, and any unknown
    code."""
    return _LABELS[code] if 0 < code < len(_LABELS) else None
