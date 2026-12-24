"""Telling a new heartbeat from a copy of one that already arrived.

The base can send every heartbeat twice, so that one lost packet costs nothing.
Only the first copy may count: the failsafe measures how long the base has been
silent, and a copy says nothing newer than the original did.
"""

from __future__ import annotations

from collections import deque

#: More than a second of heartbeats at the highest rate; copies come 5 ms later.
REMEMBERED = 64


class HeartbeatFilter:
    """Remember recent heartbeats by number and send stamp.

    The stamp is part of it because a restarted base counts from one again, and
    those heartbeats are new.
    """

    def __init__(self) -> None:
        self._recent: deque[tuple[int, int]] = deque(maxlen=REMEMBERED)

    def __len__(self) -> int:
        return len(self._recent)

    def is_new(self, seq: int, t_sent_ns: int) -> bool:
        """True the first time this heartbeat is seen."""
        key = (seq, t_sent_ns)
        if key in self._recent:
            return False
        self._recent.append(key)
        return True
