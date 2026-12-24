"""Waiting on the wall clock, which can be set back while the rover drives.

Every time stamp here is wall-clock time, because the logs of both sides are
compared. A plain ``now - since >= period`` then waits for as long as the clock
was set back: a minute without keyframes, for example.
"""

from __future__ import annotations

# A smaller step back is only waited out.
CLOCK_STEP_NS = 1_000_000_000


def elapsed(now_ns: int, since_ns: int, period_ns: int) -> bool:
    """True once ``period_ns`` has passed, or when the clock was set back by it."""
    return abs(now_ns - since_ns) >= period_ns


def was_set_back(now_ns: int, newest_ns: int | None) -> bool:
    """True when ``newest_ns``, a time already seen, lies far ahead of now."""
    return newest_ns is not None and newest_ns - now_ns > CLOCK_STEP_NS
