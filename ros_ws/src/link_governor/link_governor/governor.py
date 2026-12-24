"""Governor decision pipeline and its side-effect runner (FR-1.9, FR-1.12).

``GovernorCore`` is pure: receiver report + link quality -> capacity estimate,
budget allocation, bitrate command, telemetry tier and science rate.
``GovernorRunner`` applies a decision through small interfaces (publisher and
parameter sinks) so the node can be unit-tested with fakes. The governor sees
only topics; it never reads impairment parameters or run files.

``GovernorSettings`` switches optional behaviour on. With ``loss_aware`` the
core judges loss against what the link always loses, caps video below the
capacity estimate (see ``_allocate``) and raises the estimate only while video
fills its share. With ``science_floor`` the science reserve follows what science
sends and what arrives (see ``science.py``). With the default settings none of
this runs.

On a profile with two radios the core also follows the video mode of
``failover.py``. While video is reduced to small pictures there is nothing to
measure on the video radio, so the estimate and the bitrate stay as they were.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, replace
from typing import TYPE_CHECKING, Protocol

from rover_link_common.budget import BudgetConfig, allocate
from rover_link_common.classes import TopicClass

from link_governor.abr import DEFAULT_INITIAL_KBPS, MIN_KBPS, AbrController
from link_governor.capacity import CapacityConfig, CapacityEstimator
from link_governor.congestion import LossMonitor
from link_governor.failover import THUMBNAIL, FailoverControl, VideoLink
from link_governor.science import ScienceFloor, ScienceHold
from link_governor.settings import GovernorSettings

if TYPE_CHECKING:
    from rover_link_msgs.msg import LinkQuality, ReceiverReport

MIN_SCIENCE_KBPS = 1.0
BASELINE_BITRATE_KBPS = 2000
# The receiver report covers 2 s and arrives twice a second. Until it no longer
# contains the pause, it reads as loss on a healthy radio.
SETTLE_AFTER_RETURN_S = 2.5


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
        settings: GovernorSettings | None = None,
    ) -> None:
        self.cfg = cfg
        # The bitrate starts from the same conservative value as the capacity
        # estimate. When a profile ships a capacity section, its
        # ``initial_kbps`` is the single configured start for both: a bitrate
        # that opened above the estimate would fill the queue before the
        # first receiver report arrives, which is the burst this start
        # avoids. Without a capacity section the historical 2000 default is
        # kept, so baseline and the pure unit tests are unchanged.
        start_kbps = (
            int(round(capacity_cfg.initial_kbps)) if capacity_cfg is not None else int(initial_kbps)
        )
        self.abr = AbrController(start_kbps)
        self.capacity = (
            CapacityEstimator.from_config(capacity_cfg)
            if capacity_cfg is not None
            else CapacityEstimator(initial_kbps=start_kbps)
        )
        self.settings = settings if settings is not None else GovernorSettings()
        self.loss_monitor = (
            LossMonitor(
                loss_threshold_pct=self.capacity.loss_threshold_pct,
                rtt_inflation_ratio=self.capacity.rtt_inflation_ratio,
                rtt_window_s=self.capacity.rtt_window_s,
                rtt_inflation_min_ms=self.capacity.rtt_inflation_min_ms,
            )
            if self.settings.loss_aware
            else None
        )
        self._video_share_kbps = 0.0
        science = cfg.classes.get(TopicClass.SCIENCE)
        self.science: ScienceFloor | None = None
        if self.settings.science_floor and cfg.enabled and science and science.reserve_kbps > 0:
            self.science = ScienceFloor(science.reserve_kbps)
            self._idle_cfg = replace(
                cfg,
                classes={**cfg.classes, TopicClass.SCIENCE: replace(science, reserve_kbps=0.0)},
            )
        self._science_rate_kbps = 0.0
        self.failover: FailoverControl | None = None
        video_radio = cfg.radio_of(TopicClass.VIDEO)
        backup_radio = cfg.radio_of(TopicClass.VIDEO_THUMB)
        if cfg.enabled and video_radio and backup_radio and video_radio != backup_radio:
            self.failover = FailoverControl(
                video_radio, backup_radio, self.settings.recover_hold_ms
            )
        self._paused_s: float | None = None

    def _allocate(
        self, capacity_kbps: float, hold: ScienceHold | None = None
    ) -> dict[TopicClass, float]:
        """Split the capacity, and in loss-aware mode hold video below its share.

        The allocator gives video everything the reserves leave. That is safe
        while any loss cuts the target. A mode that tolerates loss would let
        video fill the link, and the reliable class would have no room to send
        lost packets again. Video is therefore limited to the capacity minus
        the headroom minus what the other classes were granted, but not below
        its minimum rate.

        ``hold`` comes from the science floor. The rate science is held at does
        not change what video gets: video is kept off the whole reserve while
        science waits, and may use all of it while science is idle.
        """
        idle = hold is not None and not hold.waiting
        allocation = allocate(capacity_kbps, self._idle_cfg if idle else self.cfg)
        if self.settings.loss_aware:
            video = allocation[TopicClass.VIDEO]
            # Only the classes on the same radio compete with video.
            others = sum(
                allocation[cls]
                for cls in self.cfg.sharing_with(TopicClass.VIDEO)
                if cls is not TopicClass.VIDEO
            )
            ceiling = capacity_kbps * (1.0 - self.settings.reliable_headroom_frac) - others
            allocation[TopicClass.VIDEO] = min(video, max(ceiling, self.cfg.video_min_kbps))
        if hold is not None and hold.waiting and hold.floor_kbps is not None:
            allocation[TopicClass.SCIENCE] = hold.floor_kbps
        if self.failover is not None:
            # Only one of the two streams is sent. Science shares the radio with
            # full video and stops with it: sent anyway, it would pile up, or
            # move to the control radio and crowd out what is needed to drive.
            if self.failover.mode == THUMBNAIL:
                allocation[TopicClass.VIDEO] = 0.0
                allocation[TopicClass.SCIENCE] = 0.0
            else:
                allocation[TopicClass.VIDEO_THUMB] = 0.0
        return allocation

    def _baseline_decision(self) -> GovernorDecision:
        return GovernorDecision(
            enabled=False,
            capacity_kbps=0.0,
            allocation={cls: 0.0 for cls in TopicClass},
            bitrate_kbps=BASELINE_BITRATE_KBPS,
            tier_hz=None,
            science_rate_kbps=None,
        )

    def _hold_decision(self, now_s: float) -> GovernorDecision:
        """The decision while the video radio cannot be measured."""
        self.capacity.pause(now_s)
        if self.loss_monitor is not None:
            self.loss_monitor.baseline.observe(math.nan, now_s)
        if self.science is not None:
            # What was on its way before the outage says nothing any more.
            self.science = ScienceFloor(self.science.reserve_kbps)
        allocation = self._allocate(self.capacity.capacity_kbps)
        self._science_rate_kbps = max(allocation[TopicClass.SCIENCE], MIN_SCIENCE_KBPS)
        return GovernorDecision(
            enabled=True,
            capacity_kbps=self.capacity.capacity_kbps,
            allocation=allocation,
            bitrate_kbps=self.abr.current_kbps,
            tier_hz=tier_hz_for(allocation[TopicClass.TELEMETRY], self.cfg.telemetry_tiers),
            science_rate_kbps=self._science_rate_kbps,
        )

    def bootstrap(self) -> GovernorDecision:
        """The decision to publish before the first receiver report exists.

        The encoder starts on its own parameter default and the governor's
        first regular tick needs a receiver report and a link sample, so
        without this the stream would run at the encoder default until both
        topics arrive. The startup decision applies the conservative
        capacity and the budget to it immediately, and is republished by the
        node until the first real tick.
        """
        if not self.cfg.enabled:
            return self._baseline_decision()
        capacity_kbps = self.capacity.capacity_kbps
        allocation = self._allocate(capacity_kbps)
        # The bitrate may not exceed the video share of this conservative
        # capacity, so the first command is the allocation at the start
        # estimate (the 150 kbit/s floor when the share is below it).
        bitrate_kbps = int(round(min(float(self.abr.current_kbps), allocation[TopicClass.VIDEO])))
        return GovernorDecision(
            enabled=True,
            capacity_kbps=capacity_kbps,
            allocation=allocation,
            bitrate_kbps=max(int(MIN_KBPS), bitrate_kbps),
            tier_hz=tier_hz_for(allocation[TopicClass.TELEMETRY], self.cfg.telemetry_tiers),
            science_rate_kbps=max(allocation[TopicClass.SCIENCE], MIN_SCIENCE_KBPS),
        )

    def update(
        self,
        report: ReceiverReport,
        link: LinkQuality | VideoLink,
        now_s: float,
        report_age_s: float = 0.0,
    ) -> GovernorDecision:
        if not self.cfg.enabled:
            # Baseline: no measured budget and no ABR, but the frozen
            # readiness contract expects both governor topics, so a static
            # zero allocation and the fixed pin are returned every tick.
            return self._baseline_decision()

        if self.failover is not None:
            if self.failover.mode == THUMBNAIL:
                self._paused_s = now_s
            if self._paused_s is not None and now_s - self._paused_s < SETTLE_AFTER_RETURN_S:
                return self._hold_decision(now_s)
            if report_age_s > self.capacity.staleness_s and not self.failover.backup_up:
                # The reports use the control radio. Their silence says nothing
                # about the video radio, which is up.
                return self._hold_decision(now_s)
            # The ordinary probes use the control radio on this profile.
            link = VideoLink(self.failover.video_rtt_ms, float(link.rx_kbps))

        signals = None
        probe = True
        if self.loss_monitor is not None:
            signals = self.loss_monitor.update(report, link, now_s, report_age_s=report_age_s)
            # Loss that is tolerated also keeps the target from climbing. The
            # estimate would then rise unopposed, and a ceiling taken from it
            # would leave no headroom on the real link.
            probe = self.abr.current_kbps >= int(self._video_share_kbps)
        capacity_kbps = self.capacity.update(
            report, link, now_s, report_age_s=report_age_s, signals=signals, probe=probe
        )
        hold = None
        if self.science is not None:
            hold = self.science.update(
                float(report.total_rx_kbps), now_s, self._science_rate_kbps, report_age_s
            )
        allocation = self._allocate(capacity_kbps, hold)
        self._video_share_kbps = allocation[TopicClass.VIDEO]
        _before, _slow = self.abr.current_kbps, self.abr._slow_start
        self.abr.step(report, link, allocation[TopicClass.VIDEO], now_s, signals=signals)
        import json as _json
        import os as _os

        _base = self.loss_monitor.baseline.loss_pct if self.loss_monitor else None
        with open(_os.environ["RL_RUN_DIR"] + "/rover/governor_trace.jsonl", "a") as _f:
            _f.write(
                _json.dumps(
                    {
                        "t": now_s,
                        "was": _before,
                        "now": self.abr.current_kbps,
                        "slow": _slow,
                        "rx": round(float(report.video_rx_kbps)),
                        "frame": round(float(report.frame_loss_pct), 1),
                        "packet": round(float(getattr(report, "packet_loss_pct", -1)), 1),
                        "base": _base and round(_base, 1),
                        "rising": signals and signals.loss_rising,
                        "rtt": round(float(link.rtt_p50_ms)),
                        "share": round(allocation[TopicClass.VIDEO]),
                        "cap": round(capacity_kbps),
                    }
                )
                + "\n"
            )
        tier_hz = tier_hz_for(allocation[TopicClass.TELEMETRY], self.cfg.telemetry_tiers)
        science_kbps = allocation[TopicClass.SCIENCE]
        if hold is not None and not hold.waiting:
            # Idle science is granted nothing, but its gate stays open: the next
            # sample has to get out for the governor to see it.
            science_kbps = (
                allocate(capacity_kbps, self.cfg)[TopicClass.SCIENCE]
                if hold.floor_kbps is None
                else hold.floor_kbps
            )
        science_rate_kbps = max(science_kbps, MIN_SCIENCE_KBPS)
        self._science_rate_kbps = science_rate_kbps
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

    def publish_startup(self, now_s: float = 0.0, t_ns: int | None = None) -> GovernorDecision:
        """Publish the conservative start until the first real tick.

        Called from the node's constructor and by a short-lived fast timer.
        Republishing is harmless: the encoder ignores a command equal to its
        current bitrate, and the startup decision carries the same allocation
        the first regular tick will publish.
        """
        decision = self.core.bootstrap()
        stamp = int(now_s * 1e9) if t_ns is None else int(t_ns)
        assert decision.allocation is not None
        assert decision.bitrate_kbps is not None
        self.publisher.publish_allocation(decision.capacity_kbps, decision.allocation, stamp)
        reason = "startup" if decision.enabled else "baseline"
        self.publisher.publish_bitrate(decision.bitrate_kbps, reason)
        return decision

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
