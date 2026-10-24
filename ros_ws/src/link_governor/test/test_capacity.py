"""Capacity estimate behaviour (FR-1.12 support, decision K41)."""

from types import SimpleNamespace

import pytest
from link_governor.capacity import (
    CapacityEstimator,
    load_capacity_config,
    loss_corrected_kbps,
)
from rover_link_common.budget import allocate, load_budget


def _report(total_rx_kbps: float = 0.0, frame_loss_pct: float = 0.0) -> SimpleNamespace:
    return SimpleNamespace(
        video_rx_kbps=total_rx_kbps,
        total_rx_kbps=total_rx_kbps,
        frame_loss_pct=frame_loss_pct,
    )


def _link(rx_kbps: float = 0.0, rtt_p50_ms: float = 50.0) -> SimpleNamespace:
    return SimpleNamespace(rx_kbps=rx_kbps, rtt_p50_ms=rtt_p50_ms)


def test_loss_correction():
    assert loss_corrected_kbps(800.0, 0.0) == 800.0
    assert loss_corrected_kbps(640.0, 20.0) == pytest.approx(800.0)
    assert loss_corrected_kbps(640.0, 50.0) == pytest.approx(640.0 / 0.75)
    assert loss_corrected_kbps(float("nan"), 10.0) == 0.0


def test_capacity_probes_up_without_congestion():
    estimator = CapacityEstimator(
        initial_kbps=500.0,
        min_kbps=100.0,
        max_kbps=2500.0,
        increase_kbps_per_s=100.0,
        slow_start=False,
    )
    values = [
        estimator.update(_report(total_rx_kbps=200.0), _link(), float(second))
        for second in range(25)
    ]

    # The first update has no elapsed interval to measure, so it holds the
    # initial value; after that the estimate climbs 100 kbit/s per second
    # although demand stays at 200 kbit/s.
    assert values[0] == pytest.approx(500.0)
    assert values[1] == pytest.approx(600.0)
    assert values[2] == pytest.approx(700.0)
    assert values[-1] == pytest.approx(2500.0)
    assert all(later >= earlier for earlier, later in zip(values, values[1:], strict=False))


def test_capacity_probes_through_steady_loss():
    """K51: constant random loss is the link's baseline, not congestion."""
    estimator = CapacityEstimator(
        initial_kbps=500.0,
        min_kbps=100.0,
        max_kbps=2500.0,
        increase_kbps_per_s=100.0,
    )
    # About 20 % packet loss carried by 10-fragment frames: ~90 % frame loss
    # at 160 kbit/s delivered, the same at every tick for the whole run.
    values = [
        estimator.update(_report(total_rx_kbps=160.0, frame_loss_pct=90.0), _link(), float(second))
        for second in range(30)
    ]
    # The delivered floor (160) raises the first estimate, then it probes up.
    assert values[0] == pytest.approx(500.0)
    assert values[-1] == pytest.approx(2500.0)
    assert all(later >= earlier for earlier, later in zip(values, values[1:], strict=False))


def test_capacity_backs_off_when_loss_rises_above_the_baseline():
    estimator = CapacityEstimator(
        initial_kbps=1000.0,
        min_kbps=100.0,
        max_kbps=2500.0,
        decrease_factor=0.8,
    )
    for second in range(6):
        estimator.update(_report(total_rx_kbps=800.0, frame_loss_pct=10.0), _link(), float(second))
    before = estimator.capacity_kbps

    # Near-total frame loss with almost no throughput is far above the
    # baseline; the second consecutive sample confirms it and backs off.
    first = estimator.update(_report(total_rx_kbps=100.0, frame_loss_pct=95.0), _link(), 6.0)
    assert first == pytest.approx(before)
    after = estimator.update(_report(total_rx_kbps=100.0, frame_loss_pct=95.0), _link(), 7.0)
    assert after == pytest.approx(before * 0.8)
    assert after < before


def test_capacity_backs_off_on_rtt_inflation():
    delayed = CapacityEstimator(
        initial_kbps=1000.0,
        min_kbps=100.0,
        max_kbps=2500.0,
        increase_kbps_per_s=100.0,
        slow_start=False,
        rtt_inflation_ratio=1.5,
        rtt_window_s=10.0,
    )
    for second in range(12):
        delayed.update(_report(total_rx_kbps=500.0), _link(rtt_p50_ms=50.0), float(second))
    before = delayed.capacity_kbps
    backed_off = delayed.update(_report(total_rx_kbps=500.0), _link(rtt_p50_ms=160.0), 12.0)
    assert before == pytest.approx(2100.0)
    assert backed_off == pytest.approx(1680.0)
    assert backed_off < before


def test_no_death_spiral_when_demand_limited():
    """Allocation feeds back into offered load on an uncapped link.

    A windowed-maximum estimator settles at the offered load, which its own
    allocation just limited; the probing estimator must keep climbing to the
    configured maximum instead.
    """
    budget_cfg = load_budget("tuned")
    capacity_cfg = load_capacity_config("tuned")
    estimator = CapacityEstimator.from_config(capacity_cfg)
    history: list[float] = []
    offered_history: list[float] = []

    capacity = estimator.capacity_kbps
    for second in range(90):
        allocation = allocate(capacity, budget_cfg)
        offered = sum(allocation.values())
        offered_history.append(offered)
        capacity = estimator.update(_report(total_rx_kbps=offered), _link(), float(second))
        history.append(capacity)

    assert history[-1] == pytest.approx(capacity_cfg.max_kbps)
    assert offered_history[-1] > 2000.0
    assert all(later >= earlier for earlier, later in zip(history, history[1:], strict=False))


def test_reports_without_throughput_hold_the_estimate():
    estimator = CapacityEstimator(initial_kbps=1500.0)
    # Non-video traffic alone is not evidence that video bandwidth is absent.
    assert estimator.update(_report(total_rx_kbps=0.0), _link(rx_kbps=1000.0), 0.0) == 1500.0
    assert estimator.update(_report(total_rx_kbps=0.0), _link(rx_kbps=1000.0), 1.0) == 1500.0


def test_empty_report_still_backs_off_on_congestion():
    """Loss or RTT inflation is evidence even when nothing was delivered."""
    estimator = CapacityEstimator(
        initial_kbps=2000.0,
        min_kbps=100.0,
        max_kbps=2500.0,
        decrease_factor=0.8,
        staleness_s=2.0,
    )
    # A few reports with video establish the link's own loss baseline.
    for second in range(3):
        estimator.update(_report(total_rx_kbps=800.0, frame_loss_pct=5.0), _link(), float(second))
    before = estimator.capacity_kbps

    # The receiver then gets nothing: full frame loss is far above that
    # baseline, so the estimate backs off instead of holding above the cap.
    values = [
        estimator.update(_report(total_rx_kbps=0.0, frame_loss_pct=100.0), _link(), float(second))
        for second in range(3, 6)
    ]
    # One above-threshold sample is held; the confirmation then backs off.
    assert values[0] == pytest.approx(before)
    assert values[1] < values[0]
    assert values[2] < values[1]

    # RTT inflation alone does the same.
    delayed = CapacityEstimator(initial_kbps=2000.0, decrease_factor=0.8, staleness_s=2.0)
    delayed.update(_report(total_rx_kbps=0.0), _link(rtt_p50_ms=10.0), 0.0)
    # The first signalled tick has no elapsed interval to scale by yet.
    assert delayed.update(_report(total_rx_kbps=0.0), _link(rtt_p50_ms=50.0), 1.0) == pytest.approx(
        2000.0
    )
    assert delayed.update(_report(total_rx_kbps=0.0), _link(rtt_p50_ms=50.0), 2.0) == pytest.approx(
        1600.0
    )

    # With no congestion signal at all the estimate is still held.
    quiet = CapacityEstimator(initial_kbps=1500.0)
    quiet.update(_report(total_rx_kbps=0.0), _link(rtt_p50_ms=50.0), 0.0)
    assert quiet.update(_report(total_rx_kbps=0.0), _link(rtt_p50_ms=50.0), 1.0) == 1500.0


def test_capacity_decays_when_reports_stale():
    """A silent receiver is a congestion signal, not a reason to hold (K44)."""
    estimator = CapacityEstimator(
        initial_kbps=2000.0,
        min_kbps=100.0,
        max_kbps=2500.0,
        increase_kbps_per_s=100.0,
        decrease_factor=0.8,
        staleness_s=2.0,
        slow_start=False,
    )
    # Fresh reports: the estimate probes up and records a delivered floor of
    # 800 kbit/s.
    for second in range(5):
        estimator.update(_report(total_rx_kbps=800.0), _link(), float(second))
    assert estimator.capacity_kbps == pytest.approx(2400.0)

    # The receiver goes silent and the governor keeps ticking the cached
    # report, whose age grows past the staleness window.
    values = [
        estimator.update(
            _report(total_rx_kbps=800.0), _link(), float(second), report_age_s=second - 4.0
        )
        for second in range(5, 13)
    ]

    # Ages of 1 s and 2 s are still fresh ("longer than staleness_s"), so the
    # estimate keeps probing; decay starts on the first stale tick and applies
    # once per tick.
    assert values[0] == pytest.approx(2500.0)
    assert values[1] == pytest.approx(2500.0)
    decay = values[2:]
    assert decay[0] == pytest.approx(2000.0)
    for earlier, later in zip(decay, decay[1:], strict=False):
        assert later == pytest.approx(earlier * 0.8)
    # Delivered evidence from before the silence expires with the reports, so
    # the old 800 kbit/s floor cannot pin the estimate.
    assert decay[-1] < 800.0


def test_capacity_recovers_after_reports_resume():
    """Fresh reports end the stale backoff and probing resumes (K44)."""
    estimator = CapacityEstimator(
        initial_kbps=2000.0,
        min_kbps=100.0,
        max_kbps=2500.0,
        increase_kbps_per_s=100.0,
        decrease_factor=0.8,
        staleness_s=2.0,
        slow_start=False,
    )
    for second in range(4):
        estimator.update(_report(total_rx_kbps=900.0), _link(), float(second))
    for second in range(4, 10):
        estimator.update(_report(total_rx_kbps=900.0), _link(), float(second), report_age_s=10.0)
    decayed = estimator.capacity_kbps
    assert decayed < 1000.0

    recovered = [
        estimator.update(_report(total_rx_kbps=300.0), _link(), float(second), report_age_s=0.05)
        for second in range(10, 32)
    ]

    assert recovered[0] == pytest.approx(decayed + 100.0)
    assert all(later >= earlier for earlier, later in zip(recovered, recovered[1:], strict=False))
    assert recovered[-1] == pytest.approx(2500.0)


def test_capacity_respects_delivered_floor_and_bounds():
    estimator = CapacityEstimator(
        initial_kbps=1200.0, min_kbps=100.0, max_kbps=2000.0, slow_start=False
    )
    assert estimator.update(_report(total_rx_kbps=50.0), _link(), 0.0) == 1200.0
    # Delivered throughput is a demonstrated lower bound even when demand
    # exceeds what the estimate currently allows.
    assert estimator.update(_report(total_rx_kbps=1500.0), _link(), 1.0) == pytest.approx(1500.0)
    assert (
        CapacityEstimator(initial_kbps=5000.0, min_kbps=100.0, max_kbps=2000.0).capacity_kbps
        == 2000.0
    )
    assert (
        CapacityEstimator(initial_kbps=50.0, min_kbps=100.0, max_kbps=2000.0).capacity_kbps == 100.0
    )


def test_capacity_survives_nan():
    estimator = CapacityEstimator(initial_kbps=2000.0, slow_start=False)
    nan = float("nan")
    assert estimator.update(_report(total_rx_kbps=nan), _link(rx_kbps=nan), 0.0) == 2000.0
    assert estimator.update(
        _report(total_rx_kbps=800.0, frame_loss_pct=nan), _link(rtt_p50_ms=nan), 1.0
    ) == pytest.approx(2000.0)
    assert estimator.update(
        _report(total_rx_kbps=800.0), _link(rtt_p50_ms=nan), 2.0
    ) == pytest.approx(2100.0)


def test_tuned_capacity_config_is_bounded_by_the_video_ceiling():
    cfg = load_capacity_config("tuned")
    assert cfg.min_kbps < cfg.initial_kbps <= cfg.max_kbps
    # The start is conservative (K51), not the old 2000 kbit/s default.
    assert cfg.initial_kbps == pytest.approx(500.0)
    assert cfg.max_kbps == pytest.approx(2500.0)
    assert cfg.slow_start_factor == pytest.approx(2.0)
    assert cfg.decrease_factor == pytest.approx(0.8)
    assert cfg.staleness_s == pytest.approx(2.0)
    assert cfg.loss_baseline_tau_s == pytest.approx(15.0)
    assert cfg.loss_margin_pct == pytest.approx(8.0)
    assert cfg.loss_relative_margin == pytest.approx(0.5)
    assert cfg.rtt_step_ratio == pytest.approx(6.0)
    assert cfg.rtt_step_hold_s == pytest.approx(2.0)


def test_capacity_slow_start_reaches_the_ceiling_quickly():
    """#142: from the conservative start a clean link is at the ceiling in ~3 s."""
    estimator = CapacityEstimator(
        initial_kbps=500.0,
        min_kbps=100.0,
        max_kbps=2500.0,
        slow_start_factor=2.0,
    )
    values = [
        estimator.update(_report(total_rx_kbps=400.0), _link(), float(second))
        for second in range(4)
    ]
    assert values == [500.0, 1000.0, 2000.0, 2500.0]


def test_delay_step_rebases_instead_of_backing_off():
    """Applying netem raises the path delay; that is not a queue (K51)."""
    estimator = CapacityEstimator(
        initial_kbps=100.0,
        min_kbps=10.0,
        max_kbps=2500.0,
        increase_kbps_per_s=100.0,
        rtt_step_ratio=6.0,
        rtt_step_hold_s=2.0,
    )
    for second in range(5):
        estimator.update(
            _report(total_rx_kbps=80.0, frame_loss_pct=10.0),
            _link(rtt_p50_ms=1.0),
            float(second),
        )
    before = estimator.capacity_kbps
    values = [
        estimator.update(
            _report(total_rx_kbps=80.0, frame_loss_pct=10.0),
            _link(rtt_p50_ms=200.0),
            float(second),
        )
        for second in range(5, 15)
    ]
    # The delay step re-bases the estimate to the conservative start and the
    # slow start probes up again; it never cuts below the initial value.
    assert min(values) == pytest.approx(200.0)
    assert values[-1] > before
