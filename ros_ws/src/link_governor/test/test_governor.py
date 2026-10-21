"""Governor pipeline behaviour with fake publishers and parameter sinks."""

import pytest
from link_governor.governor import (
    MIN_SCIENCE_KBPS,
    GovernorCore,
    GovernorRunner,
    tier_hz_for,
)
from rover_link_common.budget import load_budget
from rover_link_common.classes import TopicClass
from rover_link_msgs.msg import LinkQuality, ReceiverReport


class FakePublisher:
    def __init__(self) -> None:
        self.allocations: list = []
        self.bitrates: list = []

    def publish_allocation(self, capacity_kbps, allocation, t_ns) -> None:
        self.allocations.append((capacity_kbps, dict(allocation), t_ns))

    def publish_bitrate(self, bitrate_kbps, reason) -> None:
        self.bitrates.append((bitrate_kbps, reason))


class FakeSink:
    def __init__(self, remote_name: str = "sim_node", available: bool = True) -> None:
        self.remote_name = remote_name
        self.available = available
        self.calls: list = []

    def ready(self) -> bool:
        return self.available

    def set(self, name: str, value: float) -> None:
        self.calls.append((name, value))


def _report(total_rx_kbps: float = 0.0, loss: float = 0.0) -> ReceiverReport:
    msg = ReceiverReport()
    msg.t_sent_ns = 0
    msg.window_s = 0.5
    msg.video_rx_kbps = float(total_rx_kbps)
    msg.total_rx_kbps = float(total_rx_kbps)
    msg.frame_loss_pct = float(loss)
    msg.max_gap_ms = 0.0
    return msg


def _make_link(rtt_p50_ms: float = 5.0, rx_kbps: float = 0.0) -> LinkQuality:
    msg = LinkQuality()
    msg.side = "rover"
    msg.rtt_p50_ms = float(rtt_p50_ms)
    msg.rx_kbps = float(rx_kbps)
    msg.rssi_source = "simulated"
    return msg


def _runner(profile: str = "tuned"):
    cfg = load_budget(profile)
    publisher = FakePublisher()
    tier = FakeSink("sim_node")
    science = FakeSink("science_node")
    logs: list[str] = []
    runner = GovernorRunner(GovernorCore(cfg), publisher, tier, science, log=logs.append)
    return runner, publisher, tier, science, logs


def test_tuned_tick_publishes_allocation_and_bitrate():
    runner, publisher, tier, science, _ = _runner()
    decision = runner.tick(_report(2000.0), _make_link(rx_kbps=2000.0), 0.0)

    assert decision.enabled is True
    assert len(publisher.allocations) == 1
    capacity_kbps, allocation, t_ns = publisher.allocations[0]
    assert capacity_kbps == pytest.approx(2000.0)
    assert t_ns == 0
    assert set(allocation) == set(TopicClass)
    assert sum(allocation.values()) <= capacity_kbps
    assert allocation[TopicClass.SCIENCE] == pytest.approx(275.0)
    assert allocation[TopicClass.VIDEO] == pytest.approx(1655.0)

    # The video budget caps the ABR ramp.
    assert publisher.bitrates == [(1655, "abr")]
    assert tier.calls == [("tier_hz", 10.0)]
    assert science.calls == [("science_rate_kbps", 275.0)]


def test_baseline_publishes_only_the_static_pin():
    runner, publisher, tier, science, _ = _runner("baseline")
    decision = runner.tick(_report(2000.0), _make_link(rx_kbps=2000.0), 0.0)
    runner.tick(_report(2000.0), _make_link(rx_kbps=2000.0), 1.0)

    assert decision.enabled is False
    assert decision.tier_hz is None
    assert decision.science_rate_kbps is None
    assert len(publisher.allocations) == 2
    for capacity_kbps, allocation, _ in publisher.allocations:
        assert capacity_kbps == 0.0
        assert set(allocation) == set(TopicClass)
        assert all(value == 0.0 for value in allocation.values())
    assert publisher.bitrates == [(2000, "baseline"), (2000, "baseline")]

    # No ABR and no parameter writes on baseline.
    assert all(reason == "baseline" for _, reason in publisher.bitrates)
    assert tier.calls == []
    assert science.calls == []


def test_parameters_are_set_only_on_change():
    runner, publisher, tier, science, _ = _runner()
    runner.tick(_report(2000.0), _make_link(rx_kbps=2000.0), 0.0)
    runner.tick(_report(2000.0), _make_link(rx_kbps=2000.0), 1.0)

    assert tier.calls == [("tier_hz", 10.0)]
    assert science.calls == [("science_rate_kbps", 275.0)]
    # The bitrate target is republished every tick so a lost best-effort
    # command cannot leave the encoder stale.
    assert publisher.bitrates == [(1655, "abr"), (1655, "abr")]


def test_absent_parameter_node_is_retried():
    runner, _, tier, science, logs = _runner()
    tier.available = False

    runner.tick(_report(2000.0), _make_link(rx_kbps=2000.0), 0.0)
    runner.tick(_report(2000.0), _make_link(rx_kbps=2000.0), 1.0)
    assert tier.calls == []
    assert len(logs) == 1
    assert science.calls == [("science_rate_kbps", 275.0)]

    tier.available = True
    runner.tick(_report(2000.0), _make_link(rx_kbps=2000.0), 2.0)
    assert tier.calls == [("tier_hz", 10.0)]


def test_starved_link_pauses_science_and_drops_to_low_tier():
    runner, _, tier, science, _ = _runner()
    # A tiny link reveals itself through sustained loss, not through low
    # demand (K41): the estimator backs off until it reaches the delivered
    # floor, which is where every reserve is starved.
    decision = None
    for second in range(25):
        decision = runner.tick(_report(50.0, loss=50.0), _make_link(rx_kbps=50.0), float(second))

    assert decision is not None
    assert decision.capacity_kbps == pytest.approx(50.0)
    assert decision.allocation is not None
    assert decision.allocation[TopicClass.SCIENCE] == 0.0
    assert decision.allocation[TopicClass.VIDEO] == 0.0
    assert decision.science_rate_kbps == MIN_SCIENCE_KBPS
    assert decision.tier_hz == 2.0
    assert decision.bitrate_kbps == 150
    assert tier.calls[-1] == ("tier_hz", 2.0)
    assert science.calls[-1] == ("science_rate_kbps", MIN_SCIENCE_KBPS)


def test_stale_report_tick_decays_capacity():
    """The node's cached report expires and the tick backs off (K44)."""
    runner, publisher, _, _, _ = _runner()
    runner.tick(_report(2000.0), _make_link(rx_kbps=2000.0), 0.0)
    decision = runner.tick(_report(2000.0), _make_link(rx_kbps=2000.0), 1.0, report_age_s=5.0)

    assert decision.capacity_kbps == pytest.approx(1600.0)
    assert publisher.allocations[-1][0] == pytest.approx(1600.0)


def test_tier_hz_mapping():
    tiers = [(15.0, 10.0), (5.0, 5.0), (0.0, 2.0)]
    assert tier_hz_for(15.0, tiers) == 10.0
    assert tier_hz_for(10.0, tiers) == 5.0
    assert tier_hz_for(4.9, tiers) == 2.0
    assert tier_hz_for(0.0, tiers) == 2.0
