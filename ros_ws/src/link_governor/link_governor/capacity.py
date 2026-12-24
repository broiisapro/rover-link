"""Link capacity estimate for the bandwidth budget (FR-1.12 support).

The governor may not read the impairment settings, so capacity comes from
what the receiver and the link monitor report. A receiver report's delivered
throughput is demand-limited: when the offered rate is below the link's
capacity, the delivered rate says nothing about how much the link could
carry. Taking a windowed maximum of delivered throughput therefore throttles
the budget down to whatever happened to be offered (measured: the tuned
profile collapsed to the 150 kbit/s video floor on a clean link).

The estimator is instead congestion-window shaped:

* It starts at ``initial_kbps`` (a conservative value) and runs a
  TCP-style slow start: while no congestion signal has been seen it
  multiplies the estimate by ``slow_start_factor`` per second. The first
  signal ends the slow start for good.
* After that it probes **upward** by ``increase_kbps_per_s`` per second.
  Congestion means either the report's frame loss is above
  ``loss_threshold_pct`` or the link monitor's RTT p50 is
  above ``rtt_inflation_ratio`` times its minimum over the last
  ``rtt_window_s`` seconds and has risen by at least ``rtt_inflation_min_ms``
  (a queue building on the path). The ratio alone would call 2 ms of
  scheduling noise on a 3 ms link a queue.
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

Receiver reports that stop arriving are themselves a congestion signal: a
link that carries nothing back is not known to be fine. Once the newest
report is older than ``staleness_s``, every update applies the
multiplicative decrease for the elapsed interval instead of holding the last
estimate or probing up. Delivered-throughput evidence expires with the
reports that carried it, so a pre-blackout floor cannot pin the estimate
while the link is silent; when fresh reports return they seed the delivered
window again and normal probing resumes.

In the governor's loss-aware mode the caller passes ``LossSignals`` (see
``link_governor.congestion``), which replace the ``loss_threshold_pct`` rule,
and ``probe=False`` while video sends less than it was given. Nothing tests the
estimate then, so after the slow start it is held instead of raised: silence
from a link that is not being filled says nothing about its capacity. RTT
inflation, the delivered floor and the staleness decay work the same in both
modes.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import TYPE_CHECKING

import yaml
from rover_link_common.paths import config_dir

from link_governor.congestion import report_loss_pct

if TYPE_CHECKING:
    from link_governor.congestion import LossSignals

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
DEFAULT_RTT_INFLATION_MIN_MS = 0.0
DEFAULT_RTT_WINDOW_S = 10.0
DEFAULT_STALENESS_S = 2.0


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
    rtt_inflation_min_ms: float = DEFAULT_RTT_INFLATION_MIN_MS
    rtt_window_s: float = DEFAULT_RTT_WINDOW_S
    delivered_window_s: float = DEFAULT_WINDOW_S
    staleness_s: float = DEFAULT_STALENESS_S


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
        "rtt_inflation_min_ms",
        "rtt_window_s",
        "delivered_window_s",
        "staleness_s",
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
        rtt_inflation_min_ms=_number(raw, "rtt_inflation_min_ms", DEFAULT_RTT_INFLATION_MIN_MS),
        rtt_window_s=_number(raw, "rtt_window_s", DEFAULT_RTT_WINDOW_S),
        delivered_window_s=_number(raw, "delivered_window_s", DEFAULT_WINDOW_S),
        staleness_s=_number(raw, "staleness_s", DEFAULT_STALENESS_S),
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
    if cfg.rtt_inflation_min_ms < 0:
        raise ValueError(f"{path}: capacity.rtt_inflation_min_ms must not be negative")
    if cfg.rtt_window_s <= 0 or cfg.delivered_window_s <= 0:
        raise ValueError(f"{path}: capacity windows must be positive")
    if cfg.staleness_s <= 0:
        raise ValueError(f"{path}: capacity.staleness_s must be positive")
    if not 0.0 <= cfg.loss_threshold_pct < 100.0:
        raise ValueError(f"{path}: capacity.loss_threshold_pct must be in [0, 100)")
    return cfg


class CapacityEstimator:
    """Congestion-window capacity estimate with upward probing."""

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
        rtt_inflation_min_ms: float = DEFAULT_RTT_INFLATION_MIN_MS,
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
        if rtt_inflation_min_ms < 0:
            raise ValueError("rtt_inflation_min_ms must not be negative")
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
        self.rtt_inflation_min_ms = float(rtt_inflation_min_ms)
        self.rtt_window_s = float(rtt_window_s)
        self.staleness_s = float(staleness_s)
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
            rtt_inflation_min_ms=cfg.rtt_inflation_min_ms,
            rtt_window_s=cfg.rtt_window_s,
            staleness_s=cfg.staleness_s,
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

    def pause(self, now_s: float) -> None:
        """Keep the estimate over a time without usable measurements.

        Without this, the next update would grow or shrink the estimate for the
        whole pause at once.
        """
        self._last_update_s = float(now_s)

    def update(
        self,
        report,
        link,
        now_s: float,
        report_age_s: float = 0.0,
        signals: LossSignals | None = None,
        probe: bool = True,
    ) -> float:
        """Fold one receiver report and link-quality sample into the estimate.

        ``report_age_s`` is how long ago the newest receiver report actually
        arrived; the node passes the age of its cached report because it ticks
        on a fixed timer regardless of arrivals. An age beyond
        ``staleness_s`` (or a non-finite age, which is not trustworthy
        freshness evidence) makes this a stale tick: the estimate is
        multiplied down for the elapsed interval and the delivered evidence
        is discarded.

        A fresh report with no throughput carries no evidence: the estimate is
        held. Otherwise the estimate probes up, backs off on loss or RTT
        inflation, is floored by recent delivered throughput and clamped to the
        profile bounds. ``signals`` replaces the fixed loss threshold when it
        is given, and ``probe=False`` skips the additive increase. Returns the
        new capacity estimate.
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
        if signals is None:
            # Not a number is not above the threshold either.
            loss_signal = report_loss_pct(report) > self.loss_threshold_pct
        else:
            loss_signal = signals.loss_rising
        rtt_signal = (
            rtt_min is not None
            and not math.isnan(rtt_ms)
            and rtt_ms > self.rtt_inflation_ratio * rtt_min
            and rtt_ms - rtt_min >= self.rtt_inflation_min_ms
        )

        reported = [
            value
            for value in (float(report.video_rx_kbps), float(report.total_rx_kbps))
            if not math.isnan(value)
        ]
        if not reported or max(reported) <= 0.0:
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
        elif probe:
            estimate = self.capacity_kbps + self.increase_kbps_per_s * elapsed
        else:
            estimate = self.capacity_kbps

        estimate = max(estimate, self._recent_delivered())
        self.capacity_kbps = self._clamp(estimate)
        self._last_update_s = now
        return self.capacity_kbps
