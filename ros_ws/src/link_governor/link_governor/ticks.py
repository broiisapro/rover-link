"""When a tick of the one-second timer was due.

The timer fires a little late, and never equally late, so two ticks are often a
bit less than a second apart. Rules that count whole seconds, like "at most one
change a second", would then skip a tick by chance: the bitrate climbed about a
third slower than intended, and a cut could come a second late.
"""

from __future__ import annotations

TICK_S = 1.0
# Further from a whole second than this, it is no delay: the ticks have shifted.
MAX_SHIFT_S = 0.25


class TickTimes:
    """Moves each tick to the whole second, counted from the first, it belongs to."""

    def __init__(self) -> None:
        self._first_s: float | None = None

    def due(self, now_s: float) -> float:
        """The time to use for ``now_s``."""
        if self._first_s is not None:
            due_s = self._first_s + round((now_s - self._first_s) / TICK_S) * TICK_S
            if abs(now_s - due_s) <= MAX_SHIFT_S:
                return due_s
        self._first_s = now_s
        return now_s
