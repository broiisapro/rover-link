"""Governor pipeline behaviour with fake publishers and parameter sinks."""

import pytest
from link_governor.capacity import load_capacity_config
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
    # A tiny link reveals itself through a queue (RTT inflation), not through
    # steady random loss (K51): 50 kbit/s delivered with the RTT climbing from
    # an idle 5 ms to 250 ms backs the estimate down to the delivered floor,
    # which is where every reserve is starved.
    decision = None
    for second in range(25):
        # A queue that keeps growing: the RTT is always well above its value
        # ten seconds ago, so the inflation signal persists.
        rtt_ms = 5.0 * 1.2**second
        decision = runner.tick(
            _report(50.0, loss=0.0),
            _make_link(rtt_p50_ms=rtt_ms, rx_kbps=50.0),
            float(second),
        )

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


def _runner_with_capacity(profile: str = "tuned"):
    cfg = load_budget(profile)
    publisher = FakePublisher()
    tier = FakeSink("sim_node")
    science = FakeSink("science_node")
    runner = GovernorRunner(
        GovernorCore(cfg, capacity_cfg=load_capacity_config(profile)), publisher, tier, science
    )
    return runner, publisher, tier, science


def test_tuned_start_is_conservative():
    """K51: both the capacity and the bitrate start at the tuned 500 kbit/s."""
    core = GovernorCore(load_budget("tuned"), capacity_cfg=load_capacity_config("tuned"))
    assert core.capacity.capacity_kbps == pytest.approx(500.0)
    assert core.abr.current_kbps == 500

    decision = core.bootstrap()
    assert decision.enabled is True
    assert decision.capacity_kbps == pytest.approx(500.0)
    assert decision.allocation is not None
    # The conservative capacity leaves 155 kbit/s for video after the fixed
    # reserves, so the first command is that share, not the raw 500.
    assert decision.allocation[TopicClass.VIDEO] == pytest.approx(155.0)
    assert decision.bitrate_kbps == 155
    assert decision.tier_hz == 10.0
    assert decision.science_rate_kbps == pytest.approx(275.0)


def test_baseline_start_still_pins_2000():
    core = GovernorCore(load_budget("baseline"))
    decision = core.bootstrap()
    assert decision.enabled is False
    assert decision.bitrate_kbps == 2000
    assert decision.capacity_kbps == 0.0
    assert decision.allocation is not None
    assert all(value == 0.0 for value in decision.allocation.values())


def test_runner_publishes_the_startup_decision():
    runner, publisher, tier, science = _runner_with_capacity()
    decision = runner.publish_startup(now_s=0.0, t_ns=0)

    assert decision.bitrate_kbps == 155
    assert publisher.bitrates == [(155, "startup")]
    assert publisher.allocations[0][0] == pytest.approx(500.0)
    assert publisher.allocations[0][2] == 0
    # The parameter sinks are left to the first regular tick, when the
    # remote nodes have had time to declare their services.
    assert tier.calls == []
    assert science.calls == []


def test_conservative_start_reaches_the_maxima_within_60_s():
    """Checkpoint for #142: a clean link still gets to capacity/bitrate max."""
    core = GovernorCore(load_budget("tuned"), capacity_cfg=load_capacity_config("tuned"))
    link = _make_link(rtt_p50_ms=50.0)
    capacities: list[float] = []
    bitrates: list[int] = []
    for second in range(60):
        # A clean link delivers what the encoder sends, so the ABR's
        # "receiver kept up" gate stays open as the target climbs.
        decision = core.update(_report(float(core.abr.current_kbps)), link, float(second))
        capacities.append(decision.capacity_kbps)
        assert decision.bitrate_kbps is not None
        bitrates.append(decision.bitrate_kbps)

    assert capacities[-1] == pytest.approx(2500.0)
    assert bitrates[-1] == 2155


def test_tier_hz_mapping():
    tiers = [(15.0, 10.0), (5.0, 5.0), (0.0, 2.0)]
    assert tier_hz_for(15.0, tiers) == 10.0
    assert tier_hz_for(10.0, tiers) == 5.0
    assert tier_hz_for(4.9, tiers) == 2.0
    assert tier_hz_for(0.0, tiers) == 2.0


def test_telemetry_tier_steps_down_and_recovers_with_capacity():
    """The governor writes the 5 and 2 Hz tiers, then returns to 10 (K45).

    The fixed-priority allocator only thins telemetry once capacity falls
    below the higher-priority reserves plus the telemetry reserve (55 + 15
    kbit/s in the tuned profile), so this drives the real capacity estimator
    to a delivered floor inside each tier band instead of setting the
    allocation directly.
    """
    core = GovernorCore(load_budget("tuned"), capacity_cfg=load_capacity_config("tuned"))

    def tick(second: int, delivered_kbps: float, rtt_ms: float):
        return core.update(
            _report(delivered_kbps, loss=0.0),
            _make_link(rtt_p50_ms=rtt_ms, rx_kbps=delivered_kbps),
            float(second),
        )

    # A 63 kbit/s link with a growing queue: the RTT keeps rising, so the
    # estimate backs down to the delivered floor. 8 kbit/s are left for
    # telemetry, the 5 Hz tier.
    decisions = [tick(second, 63.0, 5.0 * 1.2**second) for second in range(30)]
    assert decisions[-1].capacity_kbps == pytest.approx(63.0)
    assert decisions[-1].allocation is not None
    assert decisions[-1].allocation[TopicClass.TELEMETRY] == pytest.approx(8.0)
    assert decisions[-1].tier_hz == 5.0

    # A 30 kbit/s delivered rate starves telemetry below 5 kbit/s: 2 Hz.
    decisions = [tick(second, 30.0, 5.0 * 1.2**second) for second in range(30, 45)]
    assert decisions[-1].capacity_kbps == pytest.approx(30.0)
    assert decisions[-1].tier_hz == 2.0

    # The clean link returns and the estimate probes back up; the tier does
    # too, instead of staying at the lowest rate.
    decisions = [tick(second, 30.0, 5.0) for second in range(45, 70)]
    assert decisions[-1].tier_hz == 10.0
    assert all(decision.tier_hz is not None for decision in decisions)
