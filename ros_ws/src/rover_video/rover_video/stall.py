"""Running stall accounting for the video receiver.

Definitions match the sweep's ``metrics.stall_stats``: with the nominal
interval ``T = 1/15 s``, a stall is any gap between consecutive *displayable* frames greater than
``3T``. The stall time of such a gap is ``gap - T`` (one nominal interval is
discounted per stall), and the stall percentage is the summed stall time over
the window duration. Non-displayable frames never end a stall, because only
displayable frames are fed in.

The 10 s percentage is computed over a sliding window that starts at the first
received frame for the first ten seconds of the stream. As in the sweep, the
start and the end of the window count as displayable frames. So a gap counts
with the part of it that lies in the window, a stream that never shows anything
is all stall, and the percentage can't pass 100. In the first second the
displayable rate is at most the nominal one: a single frame 5 ms after the start
is not 200 a second.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from itertools import pairwise

from rover_video.clock import was_set_back

FPS = 15.0
STALL_FACTOR = 3.0
DEFAULT_WINDOW_S = 10.0
FIRST_SECOND_NS = 1_000_000_000


@dataclass(frozen=True)
class StallStats:
    """What the receiver publishes in ``VideoStats``."""

    fps_displayable: float
    stall_active: bool
    stall_pct_10s: float


class StallTracker:
    """Accumulates displayable frames and reports the running stall state."""

    def __init__(
        self,
        fps: float = FPS,
        stall_factor: float = STALL_FACTOR,
        window_s: float = DEFAULT_WINDOW_S,
    ) -> None:
        if fps <= 0:
            raise ValueError("fps must be positive")
        if stall_factor <= 0:
            raise ValueError("stall_factor must be positive")
        if window_s <= 0:
            raise ValueError("window_s must be positive")
        self._nominal_ns = 1e9 / fps
        self._stall_gap_ns = stall_factor * self._nominal_ns
        self._window_ns = int(window_s * 1e9)

        self._displayable: deque[int] = deque()
        self._first_frame_ns: int | None = None
        self._last_displayable_ns: int | None = None
        self._displayable_total = 0

    @property
    def displayable_count(self) -> int:
        return self._displayable_total

    @property
    def last_displayable_ns(self) -> int | None:
        return self._last_displayable_ns

    def add_frame(self, t_ns: int, displayable: bool) -> None:
        """Feed one received frame; only displayable frames affect the state."""
        t_ns = int(t_ns)
        self._check_clock(t_ns)
        if self._first_frame_ns is None or t_ns < self._first_frame_ns:
            self._first_frame_ns = t_ns
        if not displayable:
            return
        self._displayable.append(t_ns)
        self._last_displayable_ns = t_ns
        self._displayable_total += 1
        self._prune(t_ns)

    def _check_clock(self, now_ns: int) -> None:
        """Start again after the clock was set back; old stamps mean nothing then."""
        if was_set_back(now_ns, self._last_displayable_ns):
            self._displayable.clear()
            self._last_displayable_ns = None
            self._first_frame_ns = now_ns

    def _prune(self, now_ns: int) -> None:
        """Forget the displayable stamps older than the window."""
        cutoff = now_ns - self._window_ns
        while self._displayable[0] < cutoff:
            self._displayable.popleft()

    def stats(self, now_ns: int) -> StallStats:
        """The running stats at ``now_ns`` (wall clock)."""
        now_ns = int(now_ns)
        self._check_clock(now_ns)
        if self._first_frame_ns is None:
            return StallStats(fps_displayable=0.0, stall_active=False, stall_pct_10s=0.0)

        window_start = max(now_ns - self._window_ns, self._first_frame_ns)
        duration_ns = now_ns - window_start
        if duration_ns <= 0:
            return StallStats(fps_displayable=0.0, stall_active=False, stall_pct_10s=0.0)

        stamps = [t for t in self._displayable if window_start <= t <= now_ns]
        stall_ns = 0.0
        for before, after in pairwise([window_start, *stamps, now_ns]):
            gap_ns = after - before
            if gap_ns > self._stall_gap_ns:
                stall_ns += gap_ns - self._nominal_ns

        rate_ns = max(duration_ns, min(FIRST_SECOND_NS, len(stamps) * self._nominal_ns))
        reference_ns = (
            self._last_displayable_ns
            if self._last_displayable_ns is not None
            else self._first_frame_ns
        )
        stall_active = (now_ns - reference_ns) > self._stall_gap_ns
        return StallStats(
            fps_displayable=len(stamps) / (rate_ns / 1e9),
            stall_active=stall_active,
            stall_pct_10s=100.0 * stall_ns / duration_ns,
        )
