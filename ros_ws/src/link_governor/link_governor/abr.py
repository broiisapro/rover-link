"""Adaptive bitrate controller.

The controller is pure and AIMD-shaped: it sees only receiver reports and
link-quality samples, never the impairment settings. It multiplies the
bitrate down on loss or a rising round-trip time and adds a fixed step per
second when the receiver keeps up, emits at most one change per second, and
holds for 3 s after a decrease.

The conservative start (issue #142) opens below every plausible capacity, so
the first probe runs as a slow start: it increases by the step each second
without waiting for receiver evidence and ends on the first congestion
signal. From then on the "receiver kept up" gate applies; without the slow
start a source that undershoots its target by more than 10 % could never pass
that gate from the floor. The RTT trigger also needs an absolute rise of at
least 50 ms, so scheduler jitter on the 1-2 ms loopback is not read as a
queue while the 100-600 ms gate conditions keep the 50 % rule.

The additive step is 200 kbit/s per second. The receiver report averages over
its own 2 s window, so after a step the next reports still describe the
previous rate and the "receiver kept up" gate blocks ticks. The climb on the
real stack is therefore slower than the step. ``GovernorCore`` passes the second
a tick was due, not when it came, or the limit of one change per second would
skip ticks by chance (see ``link_governor.ticks``). The step is clamped by the video
budget every tick, so it cannot overshoot a rate cap on its own.

The 150 kbit/s floor always applies: when the video budget is below it, the
controller holds the minimum instead of emitting a zero or sub-minimum
bitrate that the encoder cannot represent as a stream.

In the governor's loss-aware mode the caller passes ``LossSignals`` (see
``link_governor.congestion``), which replace the fixed 5 % loss trigger. The
controller then cuts when the loss rises above the link's own, and also while
most frames are lost: a large frame spans many packets and rarely survives a
lossy link, so a lower target is the only way to get pictures through. The
"receiver kept up" gate is the same in both modes and compares with what was
actually delivered. On a link that loses more than about 10 % it therefore
stops the climb once the slow start is over, which keeps the frames small.
"""

from __future__ import annotations

import math
from collections import deque
from typing import TYPE_CHECKING

from link_governor.congestion import report_loss_pct

if TYPE_CHECKING:
    from rover_link_msgs.msg import LinkQuality, ReceiverReport

    from link_governor.congestion import LossSignals

DEFAULT_INITIAL_KBPS = 2000
MIN_KBPS = 150.0
MAX_KBPS = 2500.0
DECREASE_FACTOR = 0.85
INCREASE_STEP_KBPS = 200.0
# The conservative start is far below any plausible capacity, so the first
# probe climbs faster than the steady AIMD step (issue #142). The budget still
# clamps every tick, so this cannot overshoot the video allocation.
SLOW_START_STEP_KBPS = 400.0
LOSS_TRIGGER_PCT = 5.0
RTT_TRIGGER_RATIO = 1.5
# The 50 % rule alone treats scheduler jitter on a 1-2 ms loopback as a queue.
# An absolute floor keeps micro-jitter from cutting while remaining negligible
# against the 100-600 ms gate conditions, where the ratio dominates.
RTT_TRIGGER_MIN_MS = 50.0
RTT_MIN_WINDOW_S = 10.0
CHANGE_INTERVAL_S = 1.0
HOLD_AFTER_DECREASE_S = 3.0


class AbrController:
    """AIMD bitrate controller with a 10 s RTT minimum and a post-cut hold."""

    def __init__(self, initial_kbps: int = DEFAULT_INITIAL_KBPS, slow_start: bool = True) -> None:
        self.current_kbps = int(initial_kbps)
        self._rtt_samples: deque[tuple[float, float]] = deque()
        self._last_change_s = float("-inf")
        self._hold_until_s = float("-inf")
        # Slow start (issue #142): the conservative start is below every
        # plausible capacity, so the first probe does not need receiver
        # evidence. It ends on the first congestion signal, after which the
        # steady AIMD rules take over. Without it a source that legitimately
        # undershoots its target by more than 10 % can never pass the
        # "receiver kept up" gate and the target sits at the floor forever.
        self._slow_start = slow_start

    def _rtt_inflated(self, rtt_ms: float, rtt_min: float | None) -> bool:
        if rtt_min is None or math.isnan(rtt_ms):
            return False
        return rtt_ms - rtt_min >= max((RTT_TRIGGER_RATIO - 1.0) * rtt_min, RTT_TRIGGER_MIN_MS)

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
        signals: LossSignals | None = None,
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
        rtt_min = self._rtt_min()

        if signals is None:
            loss_signal = report_loss_pct(report) > LOSS_TRIGGER_PCT  # False for NaN
        else:
            loss_signal = signals.loss_rising or signals.frames_undeliverable
        if loss_signal or self._rtt_inflated(rtt_ms, rtt_min):
            target = self.current_kbps * DECREASE_FACTOR
            self._slow_start = False
        elif self._slow_start:
            target = self.current_kbps + SLOW_START_STEP_KBPS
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
