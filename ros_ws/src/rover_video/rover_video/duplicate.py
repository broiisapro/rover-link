"""A second copy of each frame while the bitrate is low.

One random loss burst rarely takes both copies when the second follows half a
frame interval later. Pure scheduling: the encoder node publishes.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Any

from rover_video.clock import elapsed

# A duplicate is sent half a nominal frame interval after the original. At
# 15 fps that is 33 ms, far enough apart that independent packet loss (and
# even a short burst) rarely takes both copies, and close enough that the
# receiver's displayable stream sees no visible extra delay.
DUPLICATE_SPACING_S = 1.0 / 30.0
MAX_PENDING_DUPLICATES = 30


# The one with two radios is tuned in every other respect too.
TUNED_PROFILES = ("tuned", "tuned-dual")


def duplicate_limit_for(profile: str, requested: int) -> int:
    """The effective duplication threshold: tuned profiles only, 0 disables.

    The baseline profile never duplicates, even when the shared parameter file
    carries a limit for the tuned profile.
    """
    if int(requested) < 0:
        raise ValueError("duplicate_max_kbps must not be negative")
    if profile not in TUNED_PROFILES:
        return 0
    return int(requested)


@dataclass(frozen=True)
class DuplicateCopy:
    """One scheduled re-publication of an access unit."""

    unit: Any
    frame_seq: int
    codec: str
    bitrate_kbps: int


class FrameDuplicator:
    """Schedules a second copy of each frame while the target is low.

    ``max_kbps`` 0 disables duplication. ``due`` returns the copies whose
    spacing has elapsed, oldest first, so the node can publish them from the
    same timer that drains the encoder (no extra thread and no callbacks from
    a foreign thread). ``overtaken`` returns the ones that must go out now
    because a newer frame is ready: the receiver ignores a copy of an older one.
    An encoder gives out frames faster than their nominal interval after a stall
    or, with H.265, after a change of bitrate. ``max_pending`` bounds the memory held for copies if
    the timer stalls: the oldest scheduled copy is dropped, which is the one
    least likely to help by the time it could be sent.
    """

    def __init__(
        self,
        max_kbps: int,
        *,
        spacing_s: float = DUPLICATE_SPACING_S,
        max_pending: int = MAX_PENDING_DUPLICATES,
    ) -> None:
        if max_kbps < 0:
            raise ValueError("max_kbps must not be negative")
        if spacing_s <= 0:
            raise ValueError("spacing_s must be positive")
        if max_pending < 1:
            raise ValueError("max_pending must be positive")
        self._max_kbps = int(max_kbps)
        self._spacing_ns = int(spacing_s * 1e9)
        self._max_pending = int(max_pending)
        self._pending: deque[tuple[int, DuplicateCopy]] = deque()
        self.scheduled = 0
        self.dropped = 0

    @property
    def enabled(self) -> bool:
        return self._max_kbps > 0

    @property
    def max_kbps(self) -> int:
        return self._max_kbps

    def should_duplicate(self, bitrate_kbps: int) -> bool:
        """True while the current target is small enough to fit twice."""
        return self.enabled and int(bitrate_kbps) <= self._max_kbps

    def schedule(self, copy: DuplicateCopy, now_ns: int) -> None:
        if not self.enabled:
            return
        if len(self._pending) >= self._max_pending:
            self._pending.popleft()
            self.dropped += 1
        self._pending.append((int(now_ns), copy))
        self.scheduled += 1

    def due(self, now_ns: int) -> list[DuplicateCopy]:
        copies: list[DuplicateCopy] = []
        while self._pending and elapsed(int(now_ns), self._pending[0][0], self._spacing_ns):
            copies.append(self._pending.popleft()[1])
        return copies

    def overtaken(self) -> list[DuplicateCopy]:
        """Every waiting copy, whether or not its spacing has elapsed."""
        copies = [copy for _, copy in self._pending]
        self._pending.clear()
        return copies

    def clear(self) -> None:
        """Forget every scheduled copy."""
        self._pending.clear()
