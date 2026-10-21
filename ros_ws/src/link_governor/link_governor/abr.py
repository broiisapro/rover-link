"""Adaptive bitrate controller (FR-1.12).

The controller is pure and AIMD-shaped: it sees only receiver reports and
link-quality samples, never the impairment settings. It multiplies the
bitrate down on loss or a rising round-trip time and adds a fixed step per
second when the receiver keeps up, emits at most one change per second, and
holds for 3 s after a decrease.

The additive step is 200 kbit/s per second. The receiver report averages over
its own 2 s window, so after a step the next reports still describe the
previous rate and the "receiver kept up" gate blocks ticks: on the real stack
the realised climb is about 40-80 kbit/s per second, which is what brings the
controller from the 150 kbit/s floor back above 1500 kbit/s inside the 40 s
recovery the closed-loop test requires. The step is clamped by the video
budget every tick, so it cannot overshoot a rate cap on its own.

The 150 kbit/s floor always applies: when the video budget is below it, the
controller holds the minimum instead of emitting a zero or sub-minimum
bitrate that the encoder cannot represent as a stream.
"""

from __future__ import annotations

import math
from collections import deque
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from rover_link_msgs.msg import LinkQuality, ReceiverReport

DEFAULT_INITIAL_KBPS = 2000
MIN_KBPS = 150.0
MAX_KBPS = 2500.0
DECREASE_FACTOR = 0.85
INCREASE_STEP_KBPS = 200.0
LOSS_TRIGGER_PCT = 5.0
RTT_TRIGGER_RATIO = 1.5
RTT_MIN_WINDOW_S = 10.0
CHANGE_INTERVAL_S = 1.0
HOLD_AFTER_DECREASE_S = 3.0


class AbrController:
    """AIMD bitrate controller with a 10 s RTT minimum and a post-cut hold."""

    def __init__(self, initial_kbps: int = DEFAULT_INITIAL_KBPS) -> None:
        self.current_kbps = int(initial_kbps)
        self._rtt_samples: deque[tuple[float, float]] = deque()
        self._last_change_s = float("-inf")
        self._hold_until_s = float("-inf")

    def _record_rtt(self, rtt_ms: float, now_s: float) -> None:
        if math.isnan(rtt_ms) or rtt_ms <= 0:
            return
        self._rtt_samples.append((now_s, float(rtt_ms)))
        cutoff = now_s - RTT_MIN_WINDOW_S
        while self._rtt_samples and self._rtt_samples[0][0] < cutoff:
            self._rtt_samples.popleft()

    def _rtt_min(self) -> float | None:
        if not self._rtt_samples:
            return None
        return min(rtt for _, rtt in self._rtt_samples)

    def step(
        self,
        report: ReceiverReport,
        link: LinkQuality,
        budget_video_kbps: float,
        now_s: float,
    ) -> int | None:
        """Advance the controller and return a new bitrate, or None."""
        now = float(now_s)
        rtt_ms = float(link.rtt_p50_ms)
        self._record_rtt(rtt_ms, now)

        if now - self._last_change_s < CHANGE_INTERVAL_S:
            return None
        if now < self._hold_until_s:
            return None

        high = min(MAX_KBPS, float(budget_video_kbps))
        low = MIN_KBPS
        loss_pct = float(report.frame_loss_pct)
        rtt_min = self._rtt_min()

        decrease = (not math.isnan(loss_pct) and loss_pct > LOSS_TRIGGER_PCT) or (
            rtt_min is not None and not math.isnan(rtt_ms) and rtt_ms > RTT_TRIGGER_RATIO * rtt_min
        )
        if decrease:
            target = self.current_kbps * DECREASE_FACTOR
        elif float(report.video_rx_kbps) >= 0.9 * self.current_kbps:
            target = self.current_kbps + INCREASE_STEP_KBPS
        else:
            target = float(self.current_kbps)

        new_kbps = int(round(max(low, min(target, high))))
        if new_kbps == self.current_kbps:
            return None
        if new_kbps < self.current_kbps:
            self._hold_until_s = now + HOLD_AFTER_DECREASE_S
        self._last_change_s = now
        self.current_kbps = new_kbps
        return new_kbps
