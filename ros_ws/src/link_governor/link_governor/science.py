"""What the science reserve means while ``science_floor`` is on.

By default the reserve is a line in the budget: when the capacity estimate
falls, science is the first class to be cut. On a lossy link the estimate falls
because of video frames, so science pays for video's losses.

With the floor on, the reserve is a promise that depends on science itself:

* While science has data waiting, video never gets the reserve, and science
  keeps its rate whatever the estimate says.
* When the reliable traffic really delivers less than science sends, the rate
  follows what arrives, so samples do not pile up in the router. Video does not
  get the difference: its load may be the reason for the slow delivery.
* While science has nothing to send, video may use the reserve.

``ScienceFloor`` decides from two things the rover can see: the samples its own
science node hands over, and the base's link report, which counts every byte
that arrived. That count minus the receiver report's rate of all video is the reliable
traffic. Once the router is full, samples wait before it, and the governor's own
copies wait with them, so a count of samples sent would miss the queue. How long
a copy took to get here shows it. Without a fresh report there is no floor and
the estimate decides, or an outage would fill the queue at the full rate.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

# One 32 KiB sample every 8 s: slow enough for a very poor link, and enough
# traffic to notice when it gets better.
MIN_FLOOR_KBPS = 32.0
# Telemetry, probe echoes and link reports in the base's count. On recorded runs
# the count was 10 to 20 kbit/s above the science that arrived.
OTHER_TRAFFIC_KBPS = 15.0
# The window of the base's link report. Samples sent are counted over the same.
LINK_WINDOW_S = 5.0
# Four readings of the receiver report's 2 s window, one per tick, cover those
# 5 s with the same average delay. Otherwise a step in the video rate would look
# like reliable traffic, or like a lack of it.
VIDEO_READINGS = 4
# Samples are large and rare, so single readings jump by 50 kbit/s.
AVERAGE_READINGS = 5
# Samples estimated to be waiting between the rover and the base. Up to one is
# normal at the full rate: it is on its way.
QUEUED_SAMPLES = 3.0
DRAINED_SAMPLES = 1.5
# The estimate is a sum of small differences. Forgetting a hundredth per second
# keeps an error of 5 kbit/s in the count below 500 kbit, under two samples.
QUEUE_LEAK_PER_S = 0.01
# Below what arrives, or the queue would never drain.
BACKOFF_RATIO = 0.7
# Share of the reserve per second: from nothing to all of it in half a minute.
RECOVERY_PER_S = 0.03
MAX_AGE_S = 2.0
IDLE_MIN_S = 3.0
DRAINING_KBPS = 50.0
# A sample reaches the governor within milliseconds unless the router is full.
# One late sample can be a busy computer; behind a full router the next is late too.
BLOCKED_S = 1.0
BLOCKED_SAMPLES = 2
# After a late sample the next one may take long: at 5 kbit/s one needs 52 s.
# When none has come for this long, the source has stopped.
GIVE_UP_S = 60.0


@dataclass(frozen=True)
class ScienceHold:
    """What science needs from this tick's allocation."""

    # Science has data waiting: video has to leave the reserve alone.
    waiting: bool
    # The rate science may count on, or None without a fresh measurement.
    floor_kbps: float | None


class ScienceFloor:
    """Tracks what science sends and what arrives, once per governor tick."""

    def __init__(self, reserve_kbps: float) -> None:
        if not reserve_kbps > 0.0:
            raise ValueError("reserve_kbps must be positive")
        self.reserve_kbps = float(reserve_kbps)
        self.floor_kbps = self.reserve_kbps
        self._sent: deque[tuple[float, float]] = deque()
        self._sample_kbit = 0.0
        self._last_sent_s: float | None = None
        self._late_in_a_row = 0
        self._arrivals: tuple[float, float] | None = None
        self._video: deque[float] = deque(maxlen=VIDEO_READINGS)
        self._delivered: deque[float] = deque(maxlen=AVERAGE_READINGS)
        self._last_update_s: float | None = None
        self._queue_kbit = 0.0
        self._draining = False
        self._waiting = True

    def note_sample(self, nbytes: int, sent_s: float, now_s: float) -> None:
        """A sample the science node sent at ``sent_s`` got here at ``now_s``."""
        self._late_in_a_row = self._late_in_a_row + 1 if now_s - sent_s > BLOCKED_S else 0
        self._sample_kbit = nbytes * 8.0 / 1000.0
        self._sent.append((now_s, self._sample_kbit))
        self._last_sent_s = now_s

    def note_arrivals(self, total_kbps: float, now_s: float) -> None:
        """The base reported the rate of everything it receives."""
        total = float(total_kbps)
        if math.isfinite(total) and total >= 0.0:
            self._arrivals = (now_s, total)

    def update(
        self, video_rx_kbps: float, now_s: float, rate_kbps: float, report_age_s: float = 0.0
    ) -> ScienceHold:
        """Decide for one tick; ``rate_kbps`` is the rate science has now."""
        if self._last_sent_s is None:
            # Nothing sent yet: hold the reserve for as long as a source may
            # need to start.
            self._last_sent_s = now_s
        elapsed_s = 0.0 if self._last_update_s is None else max(0.0, now_s - self._last_update_s)
        self._last_update_s = now_s
        while self._sent and self._sent[0][0] <= now_s - LINK_WINDOW_S:
            self._sent.popleft()
        if self._late_in_a_row and now_s - self._last_sent_s > GIVE_UP_S:
            self._late_in_a_row = 0
            self._queue_kbit = 0.0
            self._draining = False

        delivered = self._delivered_kbps(float(video_rx_kbps), now_s, report_age_s)
        if delivered is not None:
            sent = sum(kbit for _, kbit in self._sent) / LINK_WINDOW_S
            self._delivered.append(delivered)
            self._adapt(sent - delivered, elapsed_s)

        # A gate set to a low rate lets samples through rarely. That is waiting.
        period_s = self._sample_kbit / rate_kbps if rate_kbps > 0.0 else math.inf
        # Behind a full router the next one comes even later.
        wait_s = GIVE_UP_S if self._late_in_a_row else 0.0
        recent = now_s - self._last_sent_s <= max(IDLE_MIN_S, 2.0 * period_s + 1.0, wait_s)
        arriving = delivered is not None and delivered > DRAINING_KBPS
        self._waiting = recent or self._draining or (self._waiting and arriving)
        return ScienceHold(self._waiting, None if delivered is None else self.floor_kbps)

    @property
    def _blocked(self) -> bool:
        return self._late_in_a_row >= BLOCKED_SAMPLES

    def _delivered_kbps(
        self, video_rx_kbps: float, now_s: float, report_age_s: float
    ) -> float | None:
        """Reliable traffic that arrived, or None without fresh reports."""
        if report_age_s > MAX_AGE_S or not math.isfinite(video_rx_kbps):
            self._video.clear()
            return None
        self._video.append(video_rx_kbps)
        if self._arrivals is None or now_s - self._arrivals[0] > MAX_AGE_S:
            return None
        video = sum(self._video) / len(self._video)
        return max(0.0, self._arrivals[1] - video - OTHER_TRAFFIC_KBPS)

    def _adapt(self, queueing_kbps: float, elapsed_s: float) -> None:
        """Slow down until the waiting samples are gone, then climb back."""
        queue = self._queue_kbit * max(0.0, 1.0 - QUEUE_LEAK_PER_S * elapsed_s)
        self._queue_kbit = max(0.0, queue + queueing_kbps * elapsed_s)
        if self._blocked:
            # The link is busy with what waits already, so sending less costs
            # nothing until the way is free.
            self._queue_kbit = max(self._queue_kbit, QUEUED_SAMPLES * self._sample_kbit)
            self._draining = True
            self.floor_kbps = MIN_FLOOR_KBPS
            return
        if self._queue_kbit > QUEUED_SAMPLES * self._sample_kbit:
            self._draining = True
        elif self._queue_kbit < DRAINED_SAMPLES * self._sample_kbit:
            self._draining = False
        if self._draining:
            arriving = sum(self._delivered) / len(self._delivered)
            floor = min(self.floor_kbps, BACKOFF_RATIO * arriving)
        else:
            floor = self.floor_kbps + RECOVERY_PER_S * self.reserve_kbps * elapsed_s
        self.floor_kbps = min(self.reserve_kbps, max(MIN_FLOOR_KBPS, floor))
