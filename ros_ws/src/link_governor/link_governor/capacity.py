"""Link capacity estimate for the bandwidth budget (FR-1.12 support).

The governor may not read the impairment settings, so capacity comes from
what the receiver and the link monitor report:

* A receiver report's ``total_rx_kbps`` is demand-limited: when the offered
  rate is below the link's capacity, the delivered rate is less than what the
  link could carry. The **maximum** delivered rate over a short window is
  therefore the best available lower bound on capacity: the link has
  demonstrably carried that much recently.
* A report with no received throughput carries no evidence at all (the video
  stream may simply not have started), so it is ignored and the previous
  estimate is held; the estimator starts from ``initial_kbps``, the encoder's
  nominal rate.
* Valid samples are corrected upward by the reported frame loss (capped at
  25 %) because lost bytes never reached the receiver, and samples older than
  ``window_s`` are dropped, so the estimate follows a bandwidth cap down
  after roughly one window.
* The link monitor's own ``rx_kbps`` raises a sample through max() but never
  creates one on its own: non-video traffic proves the link works, not that
  video bandwidth is absent.
"""

from __future__ import annotations

import math
from collections import deque

DEFAULT_WINDOW_S = 5.0
DEFAULT_INITIAL_KBPS = 2000.0
DEFAULT_MIN_KBPS = 10.0
DEFAULT_MAX_KBPS = 20000.0
DEFAULT_MAX_LOSS_PCT = 25.0


def loss_corrected_kbps(
    delivered_kbps: float,
    loss_pct: float,
    max_loss_pct: float = DEFAULT_MAX_LOSS_PCT,
) -> float:
    """Inflate delivered throughput by the loss fraction the link swallowed.

    The correction is capped at ``max_loss_pct`` so a heavily lossy window
    cannot inflate the estimate arbitrarily.
    """
    delivered = 0.0 if math.isnan(delivered_kbps) else max(0.0, float(delivered_kbps))
    if math.isnan(loss_pct) or loss_pct <= 0.0:
        return delivered
    loss = min(float(loss_pct), float(max_loss_pct))
    return delivered / (1.0 - loss / 100.0)


class CapacityEstimator:
    """Windowed maximum of loss-corrected delivered throughput."""

    def __init__(
        self,
        window_s: float = DEFAULT_WINDOW_S,
        min_kbps: float = DEFAULT_MIN_KBPS,
        max_kbps: float = DEFAULT_MAX_KBPS,
        max_loss_pct: float = DEFAULT_MAX_LOSS_PCT,
        initial_kbps: float = DEFAULT_INITIAL_KBPS,
    ) -> None:
        if window_s <= 0:
            raise ValueError("window_s must be positive")
        if min_kbps <= 0 or max_kbps < min_kbps:
            raise ValueError("require 0 < min_kbps <= max_kbps")
        self.window_s = float(window_s)
        self.min_kbps = float(min_kbps)
        self.max_kbps = float(max_kbps)
        self.max_loss_pct = float(max_loss_pct)
        self.capacity_kbps = max(self.min_kbps, min(self.max_kbps, float(initial_kbps)))
        self._samples: deque[tuple[float, float]] = deque()

    def update(self, report, link, now_s: float) -> float:
        """Fold one receiver report and link-quality sample into the estimate."""
        reported = [
            value
            for value in (float(report.video_rx_kbps), float(report.total_rx_kbps))
            if not math.isnan(value)
        ]
        if not reported or max(reported) <= 0.0:
            return self.capacity_kbps

        delivered_values = [max(reported)]
        link_rx = float(link.rx_kbps)
        if not math.isnan(link_rx) and link_rx > 0.0:
            delivered_values.append(link_rx)
        delivered = max(delivered_values)
        sample = loss_corrected_kbps(delivered, float(report.frame_loss_pct), self.max_loss_pct)
        now = float(now_s)
        self._samples.append((now, sample))
        cutoff = now - self.window_s
        while self._samples and self._samples[0][0] < cutoff:
            self._samples.popleft()
        peak = max(value for _, value in self._samples)
        self.capacity_kbps = max(self.min_kbps, min(self.max_kbps, peak))
        return self.capacity_kbps
