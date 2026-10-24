"""Loss signals that do not mistake steady random loss for congestion (K51).

The receiver report carries ``frame_loss_pct``: the share of video frames that
never arrived, computed from ``frame_seq`` gaps. At a constant packet-loss
rate that number grows with frame size, so a 2000 kbit/s stream loses many
more frames than a 150 kbit/s one even when the link is behaving exactly as
before. Reading "frame loss above 5 %" as congestion therefore drove the
video target to the floor and the capacity estimate down on every steady
lossy link, which starved the reserved classes (wave-04 gate G4/G6).

This module converts frame loss back to the packet-loss rate that would
produce it for the current frame size, and keeps a slow baseline of that rate
while the round-trip time is not inflated (loss that is not caused by a queue
we built). Loss counts as congestion only when it rises clearly above that
baseline; a constant 5-20 % random loss converges into the baseline and stops
signalling. Queueing stays detected by RTT inflation, which does not depend
on frame size.
"""

from __future__ import annotations

import math

NOMINAL_FPS = 15.0
FRAGMENT_BYTES = 1400.0
FRAME_SEQ_WINDOW_S = 0.5

DEFAULT_TAU_S = 15.0
DEFAULT_MARGIN_PCT = 8.0
DEFAULT_RELATIVE_MARGIN = 0.5

DEFAULT_RTT_STEP_RATIO = 6.0
DEFAULT_RTT_STEP_HOLD_S = 2.0


def packet_loss_pct(
    frame_loss_pct: float,
    video_rx_kbps: float,
    *,
    fps: float = NOMINAL_FPS,
    fragment_bytes: float = FRAGMENT_BYTES,
) -> float:
    """Estimate the packet-loss rate behind a frame-loss sample.

    A frame is carried by ``n`` packets, so with independent packet loss
    ``p`` the frame loss is ``1 - (1 - p) ** n`` and ``p`` is recovered by
    inverting that with the frame size implied by the delivered rate. The
    delivered rate is what the receiver actually saw, so the sent rate is
    ``rx / (1 - frame_loss)``; dividing by the nominal frame rate gives the
    bytes per frame. Without throughput evidence the raw frame loss is
    returned, because there is no frame size to normalise with.
    """
    loss = float(frame_loss_pct)
    if not math.isfinite(loss):
        return float("nan")
    loss = min(max(loss, 0.0), 100.0)
    if loss <= 0.0:
        return 0.0
    if loss >= 99.9:
        return 100.0
    rx = float(video_rx_kbps)
    if not math.isfinite(rx) or rx <= 0.0 or fps <= 0.0 or fragment_bytes <= 0.0:
        return loss
    sent_kbps = rx / (1.0 - loss / 100.0)
    bytes_per_frame = sent_kbps * 1000.0 / 8.0 / fps
    fragments = max(1.0, float(math.ceil(bytes_per_frame / fragment_bytes)))
    return 100.0 * (1.0 - (1.0 - loss / 100.0) ** (1.0 / fragments))


class LossBaseline:
    """Slow baseline of packet-equivalent loss, frozen while RTT is inflated.

    ``observe`` is called once per governor tick with the sample the
    estimators are about to judge. The baseline tracks the link's own loss
    rate and only counts as congestion when a sample sits clearly above it
    (an absolute margin plus a relative margin, so both a quiet link and a
    very lossy one are judged sensibly). Samples taken while the RTT is
    inflated are not folded into the baseline: that loss came from the queue
    the controller itself built, and must not raise the level that later
    samples are compared against.
    """

    def __init__(
        self,
        tau_s: float = DEFAULT_TAU_S,
        margin_pct: float = DEFAULT_MARGIN_PCT,
        relative_margin: float = DEFAULT_RELATIVE_MARGIN,
        minimum_pct: float = 0.0,
        confirmations: int = 2,
    ) -> None:
        if tau_s <= 0:
            raise ValueError("tau_s must be positive")
        if margin_pct < 0:
            raise ValueError("margin_pct must not be negative")
        if relative_margin < 0:
            raise ValueError("relative_margin must not be negative")
        if minimum_pct < 0:
            raise ValueError("minimum_pct must not be negative")
        if confirmations < 1:
            raise ValueError("confirmations must be at least 1")
        self.tau_s = float(tau_s)
        self.margin_pct = float(margin_pct)
        self.relative_margin = float(relative_margin)
        self.minimum_pct = float(minimum_pct)
        self.confirmations = int(confirmations)
        self.loss_pct: float | None = None
        self._last_s: float | None = None
        self._streak = 0

    def threshold_pct(self) -> float:
        """The loss above which a sample is 'clearly above' the baseline."""
        if self.loss_pct is None:
            return self.minimum_pct
        return max(
            self.minimum_pct,
            self.loss_pct + self.margin_pct,
            self.loss_pct * (1.0 + self.relative_margin),
        )

    def is_above(self, loss_pct: float) -> bool:
        """Whether a packet-equivalent loss sample is congestion evidence."""
        if self.loss_pct is None or not math.isfinite(loss_pct):
            return False
        return loss_pct > self.threshold_pct()

    def confirmed(self, loss_pct: float) -> bool:
        """Whether the rise is sustained enough to act on.

        One above-threshold sample is not enough: a receiver report whose
        window happened to contain no frame (a stall, a keyframe gap) reads
        100 % loss and would otherwise end the slow start and cut on a clean
        link. Two consecutive ticks are required.
        """
        if self.is_above(loss_pct):
            self._streak += 1
        else:
            self._streak = 0
        return self._streak >= self.confirmations

    def observe(self, loss_pct: float, now_s: float, *, congested: bool) -> None:
        """Fold one sample into the baseline.

        The first finite sample seeds the baseline. Later samples move it with
        a first-order filter whose time constant is ``tau_s``; a sample under
        congestion is ignored so queue loss cannot raise the baseline.
        """
        if not math.isfinite(loss_pct):
            return
        value = min(max(float(loss_pct), 0.0), 100.0)
        now = float(now_s)
        if self.loss_pct is None:
            self.loss_pct = value
            self._last_s = now
            return
        last = self._last_s if self._last_s is not None else now
        self._last_s = now
        if congested or not math.isfinite(now):
            return
        elapsed = max(0.0, min(now - last, 60.0))
        alpha = 1.0 - math.exp(-elapsed / self.tau_s)
        self.loss_pct += (value - self.loss_pct) * alpha

    def reset(self) -> None:
        """Forget the baseline so the next sample seeds it again."""
        self.loss_pct = None
        self._last_s = None
        self._streak = 0


class RttStepDetector:
    """Detect that the path's own delay changed, rather than a queue.

    ``tc netem`` conditions are applied to a stack that has already been
    running on a clean link, so the first post-apply RTT sample is a step of
    one or two orders of magnitude. A rolling minimum calls that "inflation"
    for a full window even though the path itself changed and no queue was
    built. This detector waits for the step to persist for ``hold_s`` and then
    reports a link change, so the caller can re-base its RTT window and its
    loss baseline. A queue that builds gradually keeps the rolling minimum
    close to the current RTT and does not reach ``ratio`` times it.
    """

    def __init__(
        self,
        ratio: float = DEFAULT_RTT_STEP_RATIO,
        hold_s: float = DEFAULT_RTT_STEP_HOLD_S,
    ) -> None:
        if ratio <= 1.0:
            raise ValueError("ratio must be above 1")
        if hold_s < 0:
            raise ValueError("hold_s must not be negative")
        self.ratio = float(ratio)
        self.hold_s = float(hold_s)
        self._since_s: float | None = None

    def pending(self) -> bool:
        """True while a possible delay step is being confirmed."""
        return self._since_s is not None

    def update(self, rtt_ms: float, rtt_min: float | None, now_s: float) -> bool:
        """Return True once, when the step has persisted for ``hold_s``."""
        if rtt_min is None or not math.isfinite(rtt_ms) or rtt_ms <= self.ratio * rtt_min:
            self._since_s = None
            return False
        now = float(now_s)
        if self._since_s is None:
            self._since_s = now
            return False
        if now - self._since_s < self.hold_s:
            return False
        self._since_s = None
        return True
