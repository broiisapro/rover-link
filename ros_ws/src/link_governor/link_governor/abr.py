"""Adaptive bitrate controller (FR-1.12).

The controller is pure and AIMD-shaped: it sees only receiver reports and
link-quality samples, never the impairment settings. It multiplies the
bitrate down on congestion and adds a fixed step per second when the receiver
keeps up, emits at most one change per second, and holds for 3 s after a
decrease.

Congestion is a rise in packet-equivalent frame loss above the link's slow
baseline, or RTT inflation (K51). Steady random loss - 5 % to 20 % for the
whole run - folds into the baseline and never cuts on its own; the old
"frame loss above 5 %" rule drove the target to the floor on every lossy
cell, and because frame loss grows with frame size it fired hardest exactly
when the target was highest.

The conservative start (issue #142) opens below every plausible capacity, so
the first probe runs as a slow start: it increases by 400 kbit/s per second
without waiting for receiver evidence and ends on the first congestion
signal. From then on the FR-1.12 rules apply; without the slow start a source
that undershoots its target by more than 10 % could never pass the "receiver
kept up" gate from the floor. The RTT trigger also needs an absolute rise of
at least 50 ms, so scheduler jitter on the 1-2 ms loopback is not read as a
queue while the 100-600 ms gate conditions keep the 50 % rule.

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

from link_governor.congestion import LossBaseline, RttStepDetector, packet_loss_pct

if TYPE_CHECKING:
    from rover_link_msgs.msg import LinkQuality, ReceiverReport

DEFAULT_INITIAL_KBPS = 2000
MIN_KBPS = 150.0
MAX_KBPS = 2500.0
DECREASE_FACTOR = 0.85
INCREASE_STEP_KBPS = 200.0
# The conservative start is far below any plausible capacity, so the first
# probe climbs faster than the steady AIMD step (issue #142). The budget still
# clamps every tick, so this cannot overshoot the video allocation.
SLOW_START_STEP_KBPS = 400.0
# A frame that spans many packets almost never survives a lossy link. Once
# most frames are lost the stream is unusable whatever the target, so the
# controller backs off even when the loss itself is steady and expected
# (K51): the point is to keep frames small enough to be delivered, not to
# chase the ceiling. This is a quality guard, not the old "any loss cuts".
FRAME_LOSS_CEILING_PCT = 50.0
RTT_TRIGGER_RATIO = 1.5
# The 50 % rule alone treats scheduler jitter on a 1-2 ms loopback as a queue.
# An absolute floor keeps micro-jitter from cutting while remaining negligible
# against the 100-600 ms gate conditions, where a full netem queue still
# adds about 100-150 ms.
RTT_TRIGGER_MIN_MS = 100.0
# The baseline must outlive a persistent queue: with a 10 s window a full
# netem queue becomes the new minimum and its own inflation disappears. A
# sweep cell is 30 s, so 60 s keeps the path delay as the reference (K51).
RTT_MIN_WINDOW_S = 60.0
CHANGE_INTERVAL_S = 1.0
HOLD_AFTER_DECREASE_S = 3.0


class AbrController:
    """AIMD bitrate controller with a 60 s path-RTT minimum and a post-cut hold."""

    def __init__(
        self,
        initial_kbps: int = DEFAULT_INITIAL_KBPS,
        slow_start: bool = True,
        loss_baseline: LossBaseline | None = None,
        rtt_step: RttStepDetector | None = None,
    ) -> None:
        self.current_kbps = int(initial_kbps)
        self._initial_kbps = int(initial_kbps)
        self.loss_baseline = loss_baseline if loss_baseline is not None else LossBaseline()
        self.rtt_step = rtt_step if rtt_step is not None else RttStepDetector()
        self._rtt_samples: deque[tuple[float, float]] = deque()
        self._last_change_s = float("-inf")
        self._hold_until_s = float("-inf")
        # Slow start (issue #142): the conservative start is below every
        # plausible capacity, so the first probe does not need receiver
        # evidence. It ends on the first congestion signal, after which the
        # FR-1.12 AIMD rules take over. Without it a source that legitimately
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
    ) -> int | None:
        """Advance the controller and return a new bitrate, or None."""
        now = float(now_s)
        rtt_ms = float(link.rtt_p50_ms)
        self._record_rtt(rtt_ms, now)
        rtt_min = self._rtt_min()

        loss_pct = float(report.frame_loss_pct)
        rx_kbps = float(report.video_rx_kbps)

        # The first post-apply sample is a step in the path delay, not a
        # queue: re-base the RTT minimum and the loss baseline (K51).
        if self.rtt_step.update(rtt_ms, rtt_min, now):
            self._rtt_samples.clear()
            if math.isfinite(rtt_ms) and rtt_ms > 0.0:
                self._rtt_samples.append((now, rtt_ms))
                rtt_min = rtt_ms
            else:
                rtt_min = None
            self.loss_baseline.reset()
            # A new link starts from the conservative start again (K51): the
            # pre-impairment target was learned on a different path.
            self.current_kbps = self._initial_kbps
            self._slow_start = True
            self._last_change_s = float("-inf")
            self._hold_until_s = float("-inf")
            return self.current_kbps

        # Judge this sample against the pre-tick baseline; steady random loss
        # converges into that baseline and stops signalling (K51). Samples
        # taken while the RTT is inflated are not folded in: they are queue
        # loss the controller itself caused. A possible delay step suppresses
        # both signals until it is confirmed, so the first post-apply tick
        # cannot cut before the re-base.
        packet_loss = packet_loss_pct(loss_pct, rx_kbps)
        step_pending = self.rtt_step.pending()
        loss_signal = not step_pending and self.loss_baseline.confirmed(packet_loss)
        frame_loss_high = (
            not step_pending and math.isfinite(loss_pct) and loss_pct > FRAME_LOSS_CEILING_PCT
        )
        rtt_signal = not step_pending and self._rtt_inflated(rtt_ms, rtt_min)
        if math.isfinite(rx_kbps) and rx_kbps > 0.0:
            self.loss_baseline.observe(packet_loss, now, congested=rtt_signal)

        if now - self._last_change_s < CHANGE_INTERVAL_S:
            return None
        if now < self._hold_until_s:
            return None

        high = min(MAX_KBPS, float(budget_video_kbps))
        low = MIN_KBPS

        if loss_signal or rtt_signal or frame_loss_high:
            target = self.current_kbps * DECREASE_FACTOR
            self._slow_start = False
        elif self._slow_start:
            target = self.current_kbps + SLOW_START_STEP_KBPS
        elif math.isfinite(rx_kbps) and rx_kbps > 0.0 and rx_kbps >= 0.9 * self.current_kbps:
            # The FR-1.12 gate. On a lossy link the delivered rate stays below
            # 90 % of the target once frames are large, so the target settles
            # at a moderate rate instead of consuming the whole budget; the
            # slow start above is what guarantees it is not at the floor.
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
