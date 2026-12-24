"""Tell a link that always loses some packets from a congested one.

``frame_loss_pct`` is the share of video frames that never arrived. One lost
packet loses the whole frame, so at a constant packet loss the number grows
with the frame size: a 2000 kbit/s stream loses far more frames than a
150 kbit/s one on the same link. The default rule, "frame loss above 5 % is
congestion", therefore reads every lossy link as congested.

The loss-aware mode replaces that rule in three steps:

* ``packet_loss_pct`` converts frame loss to the packet loss that explains it
  at the current frame size, so the number describes the link and not the
  encoder's bitrate.
* ``LossBaseline`` learns that packet loss slowly. Loss near the baseline is
  how the link always behaves; loss clearly above it is congestion.
* ``LossMonitor`` runs both once per governor tick. It asks for two consecutive
  reports before it signals, because a single report whose window held no frame
  reads as 100 % loss on a healthy link.

With error correction on, the receiver counts lost packets itself, before any
repair, in ``packet_loss_pct``. ``report_loss_pct`` brings that into both modes.

The baseline does not learn while the round-trip time is inflated or unknown:
that loss may come from a queue the rover's own traffic built. The round-trip
time remains a congestion signal of its own in the capacity estimator and the
bitrate controller, with the same rules and the same 10 s window as in the
default mode. A longer window would hold both down for its whole length each
time the path itself gets slower, which costs the science class its rate.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from rover_link_msgs.msg import LinkQuality, ReceiverReport

# The encoder's frame rate and the video bytes one packet carries. They only
# have to be close: they set how many packets a frame is assumed to need.
NOMINAL_FPS = 15.0
PACKET_BYTES = 1400.0

BASELINE_TAU_S = 15.0
# A rise has to clear both margins. The absolute one covers a quiet link, where
# a relative margin would be next to nothing. The relative one covers a very
# lossy link, where a 2 s report holds about 30 frames and is noisy.
RISE_MARGIN_PCT = 8.0
RISE_RELATIVE_MARGIN = 0.5
CONFIRMING_REPORTS = 2
# With more than half of the frames lost the picture is unusable whatever the
# cause, and only smaller frames can help.
FRAME_LOSS_CEILING_PCT = 50.0


def packet_loss_pct(frame_loss_pct: float, video_rx_kbps: float) -> float:
    """Packet loss that explains a frame loss at the current frame size.

    A frame of ``n`` packets survives independent packet loss ``p`` with
    probability ``(1 - p) ** n``. ``n`` follows from the sent rate, which is
    the delivered rate divided by the share of frames that arrived. Without a
    delivered rate the frame size is unknown and the frame loss is returned.
    """
    loss = float(frame_loss_pct)
    if math.isnan(loss):
        return math.nan
    loss = min(max(loss, 0.0), 100.0)
    rx_kbps = float(video_rx_kbps)
    if loss in (0.0, 100.0) or not math.isfinite(rx_kbps) or rx_kbps <= 0.0:
        return loss
    arrived = 1.0 - loss / 100.0
    frame_bytes = rx_kbps / arrived * 1000.0 / 8.0 / NOMINAL_FPS
    packets = max(1, math.ceil(frame_bytes / PACKET_BYTES))
    return 100.0 * (1.0 - arrived ** (1.0 / packets))


def _reported_packet_loss_pct(report: ReceiverReport) -> float:
    """Packet loss the receiver counted before any repair, NaN if there is none.

    0 is no news: it is also what a message field reads that nobody fills.
    """
    loss = float(getattr(report, "packet_loss_pct", math.nan))
    return loss if loss > 0.0 else math.nan


def _larger(a: float, b: float) -> float:
    """The larger number; NaN only when both are."""
    if math.isnan(a) or math.isnan(b):
        return b if math.isnan(a) else a
    return max(a, b)


def report_loss_pct(report: ReceiverReport) -> float:
    """The loss a receiver report shows, in frames or in packets.

    With error correction on, repaired frames hide the loss on the link and only
    the packet count shows it. The larger of the two is used, so that a packet
    count that is missing or 0 never hides lost frames.
    """
    return _larger(float(report.frame_loss_pct), _reported_packet_loss_pct(report))


class LossBaseline:
    """Slow average of the packet loss the link shows without a queue."""

    def __init__(self, minimum_pct: float, tau_s: float = BASELINE_TAU_S) -> None:
        if tau_s <= 0:
            raise ValueError("tau_s must be positive")
        self.minimum_pct = float(minimum_pct)
        self.tau_s = float(tau_s)
        self.loss_pct: float | None = None
        self._last_s = 0.0

    def is_above(self, loss_pct: float) -> bool:
        """Whether a sample is clearly above the learned loss."""
        base = 0.0 if self.loss_pct is None else self.loss_pct
        return loss_pct > max(
            self.minimum_pct,
            base + RISE_MARGIN_PCT,
            base * (1.0 + RISE_RELATIVE_MARGIN),
        )

    def observe(self, loss_pct: float, now_s: float, frozen: bool = False) -> None:
        """Move towards a sample; the first one sets the baseline.

        A frozen baseline keeps its value, and the frozen time does not count
        towards the next step.
        """
        elapsed = max(0.0, now_s - self._last_s)
        self._last_s = now_s
        if frozen or math.isnan(loss_pct):
            return
        if self.loss_pct is None:
            self.loss_pct = loss_pct
            return
        self.loss_pct += (loss_pct - self.loss_pct) * (1.0 - math.exp(-elapsed / self.tau_s))


@dataclass(frozen=True)
class LossSignals:
    """What the receiver reports say about loss, confirmed over two reports."""

    # Packet loss is clearly above the link's own: congestion.
    loss_rising: bool
    # Most frames do not arrive: the frames are too large for this link.
    frames_undeliverable: bool


class LossMonitor:
    """Turns receiver reports into confirmed loss signals, once per tick."""

    def __init__(
        self,
        loss_threshold_pct: float,
        rtt_inflation_ratio: float,
        rtt_window_s: float,
        rtt_inflation_min_ms: float = 0.0,
    ) -> None:
        self.baseline = LossBaseline(minimum_pct=loss_threshold_pct)
        self.rtt_inflation_ratio = float(rtt_inflation_ratio)
        self.rtt_window_s = float(rtt_window_s)
        self.rtt_inflation_min_ms = float(rtt_inflation_min_ms)
        self._rtts: deque[tuple[float, float]] = deque()
        self._last_tick_s: float | None = None
        self._reports_rising = 0
        self._reports_undeliverable = 0

    def _queue_possible(self, rtt_ms: float, now_s: float) -> bool:
        if math.isnan(rtt_ms) or rtt_ms <= 0.0:
            return True
        self._rtts.append((now_s, rtt_ms))
        while self._rtts[0][0] < now_s - self.rtt_window_s:
            self._rtts.popleft()
        rtt_min = min(rtt for _, rtt in self._rtts)
        return (
            rtt_ms > self.rtt_inflation_ratio * rtt_min
            and rtt_ms - rtt_min >= self.rtt_inflation_min_ms
        )

    def update(
        self,
        report: ReceiverReport,
        link: LinkQuality,
        now_s: float,
        report_age_s: float = 0.0,
    ) -> LossSignals:
        """Fold one tick in and return the signals that are confirmed now.

        The governor ticks on a timer and reuses the last report until a new
        one arrives, so a report older than the previous tick has already been
        counted and leaves the signals as they are.
        """
        now = float(now_s)
        queue_possible = self._queue_possible(float(link.rtt_p50_ms), now)
        is_new = self._last_tick_s is None or report_age_s < now - self._last_tick_s
        self._last_tick_s = now

        frame_loss = float(report.frame_loss_pct)
        rx_kbps = float(report.video_rx_kbps)
        loss = _larger(packet_loss_pct(frame_loss, rx_kbps), _reported_packet_loss_pct(report))
        if is_new and not math.isnan(loss):
            rising = self.baseline.is_above(loss)
            self._reports_rising = self._reports_rising + 1 if rising else 0
            undeliverable = frame_loss > FRAME_LOSS_CEILING_PCT
            self._reports_undeliverable = self._reports_undeliverable + 1 if undeliverable else 0
            # Without a delivered frame there is no frame size to convert with,
            # so the sample can signal but not teach.
            self.baseline.observe(loss, now, frozen=queue_possible or not rx_kbps > 0.0)
        return LossSignals(
            loss_rising=self._reports_rising >= CONFIRMING_REPORTS,
            frames_undeliverable=self._reports_undeliverable >= CONFIRMING_REPORTS,
        )
