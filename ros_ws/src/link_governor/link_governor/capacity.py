"""Link capacity estimate for the bandwidth budget (FR-1.12 support).

The governor may not read the impairment settings, so capacity comes from
what the receiver and the link monitor report. A receiver report's delivered
throughput is demand-limited: when the offered rate is below the link's
capacity, the delivered rate says nothing about how much the link could
carry. Taking a windowed maximum of delivered throughput therefore throttles
the budget down to whatever happened to be offered (decision K41: the tuned
profile collapsed to the 150 kbit/s video floor on a clean link).

The estimator is instead congestion-window shaped:

* It starts at ``initial_kbps`` (a conservative value, K51) and runs a
  TCP-style slow start: while no congestion signal has been seen it
  multiplies the estimate by ``slow_start_factor`` per second. The first
  signal ends the slow start for good.
* After that it probes **upward** by ``increase_kbps_per_s`` per second.
  Congestion means either a *rise* in the packet-equivalent frame loss (see
  ``link_governor.congestion``: steady random loss converges into a slow
  baseline and is not a signal, decision K51) or the link monitor's RTT p50
  above ``rtt_inflation_ratio`` times its minimum over the last
  ``rtt_window_s`` seconds (a queue building on the path).
* On a congestion signal it backs off multiplicatively by
  ``decrease_factor`` per second.
* The estimate never falls below the largest delivered throughput seen in
  the last ``delivered_window_s`` seconds: the link has demonstrably carried
  that much, so it is a lower bound even while the controller backs off.
* Everything is clamped to ``[min_kbps, max_kbps]`` from the profile's
  ``budget.yaml`` (the ``capacity:`` section; defaults apply when absent).

A report with no received throughput carries no evidence at all (the video
stream may simply not have started), so it is ignored and the previous
estimate is held; the link monitor's ``rx_kbps`` can raise the delivered
floor but cannot create an update on its own. Loss or RTT inflation in such a
report is a congestion signal on its own, though, and backs the estimate off:
a receiver that is getting nothing while the link drops frames or queues is
not evidence that the link is fine.

Receiver reports that stop arriving are themselves a congestion signal
(decision K44). Once the newest report is older than ``staleness_s``, every
update applies the multiplicative decrease for the elapsed interval instead
of holding the last estimate or probing up. Delivered-throughput evidence
expires with the reports that carried it, so a pre-blackout floor cannot pin
the estimate while the link is silent; when fresh reports return they seed
the delivered window again and normal probing resumes.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import yaml
from rover_link_common.paths import config_dir

from link_governor.congestion import LossBaseline, RttStepDetector, packet_loss_pct

DEFAULT_WINDOW_S = 5.0
DEFAULT_INITIAL_KBPS = 2000.0
DEFAULT_MIN_KBPS = 10.0
DEFAULT_MAX_KBPS = 20000.0
DEFAULT_MAX_LOSS_PCT = 25.0
DEFAULT_INCREASE_KBPS_PER_S = 100.0
DEFAULT_SLOW_START_FACTOR = 2.0
DEFAULT_DECREASE_FACTOR = 0.8
DEFAULT_LOSS_THRESHOLD_PCT = 5.0
DEFAULT_RTT_INFLATION_RATIO = 1.5
DEFAULT_RTT_WINDOW_S = 60.0
DEFAULT_STALENESS_S = 2.0
DEFAULT_LOSS_BASELINE_TAU_S = 15.0
DEFAULT_LOSS_MARGIN_PCT = 8.0
DEFAULT_LOSS_RELATIVE_MARGIN = 0.5
DEFAULT_RTT_STEP_RATIO = 6.0
DEFAULT_RTT_STEP_HOLD_S = 2.0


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


@dataclass(frozen=True)
class CapacityConfig:
    """Bounds and probe/backoff constants for the capacity estimator."""

    initial_kbps: float = DEFAULT_INITIAL_KBPS
    min_kbps: float = DEFAULT_MIN_KBPS
    max_kbps: float = DEFAULT_MAX_KBPS
    increase_kbps_per_s: float = DEFAULT_INCREASE_KBPS_PER_S
    slow_start_factor: float = DEFAULT_SLOW_START_FACTOR
    decrease_factor: float = DEFAULT_DECREASE_FACTOR
    loss_threshold_pct: float = DEFAULT_LOSS_THRESHOLD_PCT
    rtt_inflation_ratio: float = DEFAULT_RTT_INFLATION_RATIO
    rtt_window_s: float = DEFAULT_RTT_WINDOW_S
    delivered_window_s: float = DEFAULT_WINDOW_S
    staleness_s: float = DEFAULT_STALENESS_S
    loss_baseline_tau_s: float = DEFAULT_LOSS_BASELINE_TAU_S
    loss_margin_pct: float = DEFAULT_LOSS_MARGIN_PCT
    loss_relative_margin: float = DEFAULT_LOSS_RELATIVE_MARGIN
    rtt_step_ratio: float = DEFAULT_RTT_STEP_RATIO
    rtt_step_hold_s: float = DEFAULT_RTT_STEP_HOLD_S


def _number(section: dict, key: str, default: float) -> float:
    value = section.get(key, default)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"capacity.{key} must be a number")
    return float(value)


def load_capacity_config(profile: str) -> CapacityConfig:
    """Read the optional ``capacity:`` section of the profile's budget.yaml."""
    path = config_dir() / "profiles" / profile / "budget.yaml"
    if not path.is_file():
        raise ValueError(f"unknown profile: {path} is missing")
    with path.open(encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    if not isinstance(data, dict):
        raise ValueError(f"{path}: expected a mapping")

    raw = data.get("capacity")
    if raw is None:
        return CapacityConfig()
    if not isinstance(raw, dict):
        raise ValueError(f"{path}: 'capacity' must be a mapping")
    known = {
        "initial_kbps",
        "min_kbps",
        "max_kbps",
        "increase_kbps_per_s",
        "slow_start_factor",
        "decrease_factor",
        "loss_threshold_pct",
        "rtt_inflation_ratio",
        "rtt_window_s",
        "delivered_window_s",
        "staleness_s",
        "loss_baseline_tau_s",
        "loss_margin_pct",
        "loss_relative_margin",
        "rtt_step_ratio",
        "rtt_step_hold_s",
    }
    unknown = set(raw) - known
    if unknown:
        raise ValueError(f"{path}: capacity has unknown field(s): {sorted(unknown)}")

    cfg = CapacityConfig(
        initial_kbps=_number(raw, "initial_kbps", DEFAULT_INITIAL_KBPS),
        min_kbps=_number(raw, "min_kbps", DEFAULT_MIN_KBPS),
        max_kbps=_number(raw, "max_kbps", DEFAULT_MAX_KBPS),
        increase_kbps_per_s=_number(raw, "increase_kbps_per_s", DEFAULT_INCREASE_KBPS_PER_S),
        slow_start_factor=_number(raw, "slow_start_factor", DEFAULT_SLOW_START_FACTOR),
        decrease_factor=_number(raw, "decrease_factor", DEFAULT_DECREASE_FACTOR),
        loss_threshold_pct=_number(raw, "loss_threshold_pct", DEFAULT_LOSS_THRESHOLD_PCT),
        rtt_inflation_ratio=_number(raw, "rtt_inflation_ratio", DEFAULT_RTT_INFLATION_RATIO),
        rtt_window_s=_number(raw, "rtt_window_s", DEFAULT_RTT_WINDOW_S),
        delivered_window_s=_number(raw, "delivered_window_s", DEFAULT_WINDOW_S),
        staleness_s=_number(raw, "staleness_s", DEFAULT_STALENESS_S),
        loss_baseline_tau_s=_number(raw, "loss_baseline_tau_s", DEFAULT_LOSS_BASELINE_TAU_S),
        loss_margin_pct=_number(raw, "loss_margin_pct", DEFAULT_LOSS_MARGIN_PCT),
        loss_relative_margin=_number(raw, "loss_relative_margin", DEFAULT_LOSS_RELATIVE_MARGIN),
        rtt_step_ratio=_number(raw, "rtt_step_ratio", DEFAULT_RTT_STEP_RATIO),
        rtt_step_hold_s=_number(raw, "rtt_step_hold_s", DEFAULT_RTT_STEP_HOLD_S),
    )
    if cfg.min_kbps <= 0 or cfg.max_kbps < cfg.min_kbps:
        raise ValueError(f"{path}: require 0 < capacity.min_kbps <= capacity.max_kbps")
    if not 0.0 < cfg.decrease_factor < 1.0:
        raise ValueError(f"{path}: capacity.decrease_factor must be in (0, 1)")
    if cfg.increase_kbps_per_s <= 0:
        raise ValueError(f"{path}: capacity.increase_kbps_per_s must be positive")
    if cfg.slow_start_factor <= 1.0:
        raise ValueError(f"{path}: capacity.slow_start_factor must be above 1")
    if cfg.rtt_inflation_ratio <= 1.0:
        raise ValueError(f"{path}: capacity.rtt_inflation_ratio must be above 1")
    if cfg.rtt_window_s <= 0 or cfg.delivered_window_s <= 0:
        raise ValueError(f"{path}: capacity windows must be positive")
    if cfg.staleness_s <= 0:
        raise ValueError(f"{path}: capacity.staleness_s must be positive")
    if not 0.0 <= cfg.loss_threshold_pct < 100.0:
        raise ValueError(f"{path}: capacity.loss_threshold_pct must be in [0, 100)")
    if cfg.loss_baseline_tau_s <= 0:
        raise ValueError(f"{path}: capacity.loss_baseline_tau_s must be positive")
    if cfg.loss_margin_pct < 0 or cfg.loss_relative_margin < 0:
        raise ValueError(f"{path}: capacity.loss margins must not be negative")
    if cfg.rtt_step_ratio <= 1.0:
        raise ValueError(f"{path}: capacity.rtt_step_ratio must be above 1")
    if cfg.rtt_step_hold_s < 0:
        raise ValueError(f"{path}: capacity.rtt_step_hold_s must not be negative")
    return cfg


class CapacityEstimator:
    """Congestion-window capacity estimate with upward probing (K41)."""

    def __init__(
        self,
        window_s: float = DEFAULT_WINDOW_S,
        min_kbps: float = DEFAULT_MIN_KBPS,
        max_kbps: float = DEFAULT_MAX_KBPS,
        max_loss_pct: float = DEFAULT_MAX_LOSS_PCT,
        initial_kbps: float = DEFAULT_INITIAL_KBPS,
        increase_kbps_per_s: float = DEFAULT_INCREASE_KBPS_PER_S,
        slow_start_factor: float = DEFAULT_SLOW_START_FACTOR,
        decrease_factor: float = DEFAULT_DECREASE_FACTOR,
        slow_start: bool = True,
        loss_threshold_pct: float = DEFAULT_LOSS_THRESHOLD_PCT,
        rtt_inflation_ratio: float = DEFAULT_RTT_INFLATION_RATIO,
        rtt_window_s: float = DEFAULT_RTT_WINDOW_S,
        staleness_s: float = DEFAULT_STALENESS_S,
        loss_baseline_tau_s: float = DEFAULT_LOSS_BASELINE_TAU_S,
        loss_margin_pct: float = DEFAULT_LOSS_MARGIN_PCT,
        loss_relative_margin: float = DEFAULT_LOSS_RELATIVE_MARGIN,
        rtt_step_ratio: float = DEFAULT_RTT_STEP_RATIO,
        rtt_step_hold_s: float = DEFAULT_RTT_STEP_HOLD_S,
    ) -> None:
        if window_s <= 0:
            raise ValueError("window_s must be positive")
        if min_kbps <= 0 or max_kbps < min_kbps:
            raise ValueError("require 0 < min_kbps <= max_kbps")
        if rtt_window_s <= 0:
            raise ValueError("rtt_window_s must be positive")
        if staleness_s <= 0:
            raise ValueError("staleness_s must be positive")
        if not 0.0 < decrease_factor < 1.0:
            raise ValueError("decrease_factor must be in (0, 1)")
        if increase_kbps_per_s <= 0:
            raise ValueError("increase_kbps_per_s must be positive")
        if slow_start_factor <= 1.0:
            raise ValueError("slow_start_factor must be above 1")
        self.window_s = float(window_s)
        self.min_kbps = float(min_kbps)
        self.max_kbps = float(max_kbps)
        self.max_loss_pct = float(max_loss_pct)
        self.initial_kbps = float(initial_kbps)
        self.increase_kbps_per_s = float(increase_kbps_per_s)
        self.slow_start_factor = float(slow_start_factor)
        self.slow_start = bool(slow_start)
        self.decrease_factor = float(decrease_factor)
        self.loss_threshold_pct = float(loss_threshold_pct)
        self.rtt_inflation_ratio = float(rtt_inflation_ratio)
        self.rtt_window_s = float(rtt_window_s)
        self.staleness_s = float(staleness_s)
        self.loss_baseline = LossBaseline(
            tau_s=loss_baseline_tau_s,
            margin_pct=loss_margin_pct,
            relative_margin=loss_relative_margin,
            minimum_pct=loss_threshold_pct,
        )
        self.rtt_step = RttStepDetector(ratio=rtt_step_ratio, hold_s=rtt_step_hold_s)
        self.capacity_kbps = self._clamp(self.initial_kbps)
        self._delivered: deque[tuple[float, float]] = deque()
        self._rtts: deque[tuple[float, float]] = deque()
        self._last_update_s: float | None = None

    @classmethod
    def from_config(cls, cfg: CapacityConfig) -> CapacityEstimator:
        """Build an estimator from a profile's capacity settings."""
        return cls(
            window_s=cfg.delivered_window_s,
            min_kbps=cfg.min_kbps,
            max_kbps=cfg.max_kbps,
            initial_kbps=cfg.initial_kbps,
            increase_kbps_per_s=cfg.increase_kbps_per_s,
            slow_start_factor=cfg.slow_start_factor,
            decrease_factor=cfg.decrease_factor,
            loss_threshold_pct=cfg.loss_threshold_pct,
            rtt_inflation_ratio=cfg.rtt_inflation_ratio,
            rtt_window_s=cfg.rtt_window_s,
            staleness_s=cfg.staleness_s,
            loss_baseline_tau_s=cfg.loss_baseline_tau_s,
            loss_margin_pct=cfg.loss_margin_pct,
            loss_relative_margin=cfg.loss_relative_margin,
            rtt_step_ratio=cfg.rtt_step_ratio,
            rtt_step_hold_s=cfg.rtt_step_hold_s,
        )

    def _clamp(self, value: float) -> float:
        return max(self.min_kbps, min(self.max_kbps, float(value)))

    def _record_rtt(self, rtt_ms: float, now_s: float) -> float | None:
        if math.isnan(rtt_ms) or rtt_ms <= 0.0:
            return None
        self._rtts.append((now_s, float(rtt_ms)))
        cutoff = now_s - self.rtt_window_s
        while self._rtts and self._rtts[0][0] < cutoff:
            self._rtts.popleft()
        return min(value for _, value in self._rtts)

    def _recent_delivered(self) -> float:
        if not self._delivered:
            return 0.0
        return max(value for _, value in self._delivered)

    def update(self, report, link, now_s: float, report_age_s: float = 0.0) -> float:
        """Fold one receiver report and link-quality sample into the estimate.

        ``report_age_s`` is how long ago the newest receiver report actually
        arrived; the node passes the age of its cached report because it ticks
        on a fixed timer regardless of arrivals. An age beyond
        ``staleness_s`` (or a non-finite age, which is not trustworthy
        freshness evidence) makes this a stale tick: the estimate is
        multiplied down for the elapsed interval and the delivered evidence
        is discarded.

        A fresh report with no throughput carries no evidence: the estimate is
        held. Otherwise the estimate probes up, backs off on a rise in
        packet-equivalent loss above the link's slow baseline or on RTT
        inflation, is floored by recent delivered throughput and clamped to
        the profile bounds. Returns the new capacity estimate.
        """
        now = float(now_s)
        age = float(report_age_s)
        elapsed = 0.0 if self._last_update_s is None else max(0.0, now - self._last_update_s)
        if not math.isfinite(age) or age > self.staleness_s:
            self.slow_start = False
            self._delivered.clear()
            self.capacity_kbps = self._clamp(self.capacity_kbps * (self.decrease_factor**elapsed))
            self._last_update_s = now
            return self.capacity_kbps

        rtt_ms = float(link.rtt_p50_ms)
        rtt_min = self._record_rtt(rtt_ms, now)
        reported = [
            value
            for value in (float(report.video_rx_kbps), float(report.total_rx_kbps))
            if not math.isnan(value)
        ]
        throughput = max(reported) if reported else 0.0
        has_throughput = throughput > 0.0
        # Frame loss is converted to its packet-loss equivalent first, so the
        # signal does not move when the encoder's frame size changes (K51).
        packet_loss = packet_loss_pct(float(report.frame_loss_pct), throughput)

        # A netem condition is applied to a stack that was already running on
        # a clean link, so the first post-apply RTT is a step in the path's
        # own delay, not a queue. Re-base the window and the loss baseline
        # instead of backing off for a full rolling-minimum window.
        if self.rtt_step.update(rtt_ms, rtt_min, now):
            self._rtts.clear()
            if math.isfinite(rtt_ms) and rtt_ms > 0.0:
                self._rtts.append((now, rtt_ms))
                rtt_min = rtt_ms
            else:
                rtt_min = None
            self.loss_baseline.reset()
            # A new link starts from the conservative start again (K51): the
            # delivered floor and the probe learned on the old path do not
            # describe this one.
            self._delivered.clear()
            self.capacity_kbps = self._clamp(self.initial_kbps)
            self.slow_start = True

        # The baseline is judged before this sample is folded in, and it is
        # frozen while the RTT is inflated: that loss came from our own queue.
        # A possible delay step suppresses both signals until it is confirmed,
        # so the first post-apply tick cannot cut before the re-base.
        step_pending = self.rtt_step.pending()
        loss_signal = not step_pending and self.loss_baseline.confirmed(packet_loss)
        rtt_signal = (
            not step_pending
            and rtt_min is not None
            and not math.isnan(rtt_ms)
            and rtt_ms > self.rtt_inflation_ratio * rtt_min
        )
        if has_throughput:
            self.loss_baseline.observe(packet_loss, now, congested=rtt_signal)

        if not has_throughput:
            # No throughput normally means no evidence and the estimate is
            # held (the sender may simply have nothing to send). Loss or RTT
            # inflation is evidence on its own, though: a report from a
            # receiver that is receiving nothing but sees the link dropping
            # frames or queueing is a congestion signal, and holding the
            # estimate there keeps the budget at a rate the link cannot carry.
            if loss_signal or rtt_signal:
                self.capacity_kbps = self._clamp(
                    self.capacity_kbps * (self.decrease_factor**elapsed)
                )
                self._last_update_s = now
            return self.capacity_kbps

        delivered_values = [max(reported)]
        link_rx = float(link.rx_kbps)
        if not math.isnan(link_rx) and link_rx > 0.0:
            delivered_values.append(link_rx)
        delivered = max(delivered_values)
        self._delivered.append((now, delivered))
        cutoff = now - self.window_s
        while self._delivered and self._delivered[0][0] < cutoff:
            self._delivered.popleft()

        if loss_signal or rtt_signal:
            self.slow_start = False
            estimate = self.capacity_kbps * (self.decrease_factor**elapsed)
        elif self.slow_start:
            estimate = self.capacity_kbps * (self.slow_start_factor**elapsed)
        else:
            estimate = self.capacity_kbps + self.increase_kbps_per_s * elapsed

        estimate = max(estimate, self._recent_delivered())
        self.capacity_kbps = self._clamp(estimate)
        self._last_update_s = now
        return self.capacity_kbps
