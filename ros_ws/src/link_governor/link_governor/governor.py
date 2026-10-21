"""Governor decision pipeline and its side-effect runner (FR-1.9, FR-1.12).

``GovernorCore`` is pure: receiver report + link quality -> capacity estimate,
budget allocation, bitrate command, telemetry tier and science rate.
``GovernorRunner`` applies a decision through small interfaces (publisher and
parameter sinks) so the node can be unit-tested with fakes. The governor sees
only topics; it never reads impairment parameters or run files.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import TYPE_CHECKING, Protocol

from rover_link_common.budget import BudgetConfig, allocate
from rover_link_common.classes import TopicClass

from link_governor.abr import DEFAULT_INITIAL_KBPS, AbrController
from link_governor.capacity import CapacityConfig, CapacityEstimator

if TYPE_CHECKING:
    from rover_link_msgs.msg import LinkQuality, ReceiverReport

MIN_SCIENCE_KBPS = 1.0
BASELINE_BITRATE_KBPS = 2000


@dataclass(frozen=True)
class GovernorDecision:
    """Everything one governor tick decided, before any side effect."""

    enabled: bool
    capacity_kbps: float
    allocation: dict[TopicClass, float] | None
    bitrate_kbps: int | None
    tier_hz: float | None
    science_rate_kbps: float | None


def tier_hz_for(allocation_kbps: float, tiers: list[tuple[float, float]]) -> float:
    """Pick the telemetry rate for an allocation from (min_kbps, hz) tiers."""
    for min_kbps, hz in tiers:
        if allocation_kbps >= min_kbps:
            return float(hz)
    return float(tiers[-1][1])


class GovernorPublisher(Protocol):
    """Outputs the runner writes to."""

    def publish_allocation(
        self, capacity_kbps: float, allocation: dict[TopicClass, float], t_ns: int
    ) -> None: ...

    def publish_bitrate(self, bitrate_kbps: int, reason: str) -> None: ...


class ParameterSink(Protocol):
    """One remote node's parameter interface."""

    remote_name: str

    def ready(self) -> bool: ...

    def set(self, name: str, value: float) -> None: ...


class GovernorCore:
    """Capacity estimate -> budget -> ABR -> tier/science decisions."""

    def __init__(
        self,
        cfg: BudgetConfig,
        initial_kbps: int = DEFAULT_INITIAL_KBPS,
        capacity_cfg: CapacityConfig | None = None,
    ) -> None:
        self.cfg = cfg
        self.abr = AbrController(initial_kbps)
        self.capacity = (
            CapacityEstimator.from_config(capacity_cfg)
            if capacity_cfg is not None
            else CapacityEstimator(initial_kbps=initial_kbps)
        )

    def update(
        self,
        report: ReceiverReport,
        link: LinkQuality,
        now_s: float,
        report_age_s: float = 0.0,
    ) -> GovernorDecision:
        if not self.cfg.enabled:
            # Baseline: no measured budget and no ABR, but the frozen
            # readiness contract expects both governor topics, so a static
            # zero allocation and the fixed pin are returned every tick.
            return GovernorDecision(
                enabled=False,
                capacity_kbps=0.0,
                allocation={cls: 0.0 for cls in TopicClass},
                bitrate_kbps=BASELINE_BITRATE_KBPS,
                tier_hz=None,
                science_rate_kbps=None,
            )

        capacity_kbps = self.capacity.update(report, link, now_s, report_age_s=report_age_s)
        allocation = allocate(capacity_kbps, self.cfg)
        self.abr.step(report, link, allocation[TopicClass.VIDEO], now_s)
        tier_hz = tier_hz_for(allocation[TopicClass.TELEMETRY], self.cfg.telemetry_tiers)
        science_rate_kbps = max(allocation[TopicClass.SCIENCE], MIN_SCIENCE_KBPS)
        return GovernorDecision(
            enabled=True,
            capacity_kbps=capacity_kbps,
            allocation=allocation,
            bitrate_kbps=self.abr.current_kbps,
            tier_hz=tier_hz,
            science_rate_kbps=science_rate_kbps,
        )


class GovernorRunner:
    """Applies decisions, setting remote parameters only when they change."""

    def __init__(
        self,
        core: GovernorCore,
        publisher: GovernorPublisher,
        tier_sink: ParameterSink,
        science_sink: ParameterSink,
        log: Callable[[str], None] | None = None,
    ) -> None:
        self.core = core
        self.publisher = publisher
        self.tier_sink = tier_sink
        self.science_sink = science_sink
        self._log = log
        self._last: dict[str, float] = {}
        self._warned: dict[str, bool] = {}

    def _warn_once(self, key: str, message: str) -> None:
        if self._warned.get(key):
            return
        self._warned[key] = True
        if self._log is not None:
            self._log(message)

    def _apply(self, sink: ParameterSink, name: str, value: float) -> None:
        last = self._last.get(name)
        if last is not None and abs(value - last) < 1e-9:
            return
        if not sink.ready():
            self._warn_once(name, f"{sink.remote_name} not reachable; will retry {name}")
            return
        sink.set(name, value)
        self._warned[name] = False
        self._last[name] = value

    def tick(
        self,
        report: ReceiverReport,
        link: LinkQuality,
        now_s: float,
        t_ns: int | None = None,
        report_age_s: float = 0.0,
    ) -> GovernorDecision:
        """Run one governor cycle and apply its side effects.

        The allocation and the current bitrate target are published every
        tick, not only when a value changes: a one-shot best-effort command
        can be lost on a lossy link, and the frozen readiness contract waits
        for at least one message on each governor topic.
        """
        decision = self.core.update(report, link, now_s, report_age_s=report_age_s)
        stamp = int(now_s * 1e9) if t_ns is None else int(t_ns)
        assert decision.allocation is not None
        assert decision.bitrate_kbps is not None
        self.publisher.publish_allocation(decision.capacity_kbps, decision.allocation, stamp)
        reason = "abr" if decision.enabled else "baseline"
        self.publisher.publish_bitrate(decision.bitrate_kbps, reason)
        if decision.tier_hz is not None:
            self._apply(self.tier_sink, "tier_hz", decision.tier_hz)
        if decision.science_rate_kbps is not None:
            self._apply(self.science_sink, "science_rate_kbps", decision.science_rate_kbps)
        return decision
