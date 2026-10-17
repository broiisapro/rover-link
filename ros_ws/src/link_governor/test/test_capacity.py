"""Capacity estimate behaviour (FR-1.12 support)."""

from types import SimpleNamespace

import pytest
from link_governor.capacity import CapacityEstimator, loss_corrected_kbps


def _report(total_rx_kbps: float = 0.0, frame_loss_pct: float = 0.0) -> SimpleNamespace:
    return SimpleNamespace(
        video_rx_kbps=total_rx_kbps,
        total_rx_kbps=total_rx_kbps,
        frame_loss_pct=frame_loss_pct,
    )


def _link(rx_kbps: float = 0.0) -> SimpleNamespace:
    return SimpleNamespace(rx_kbps=rx_kbps)


def test_loss_correction():
    assert loss_corrected_kbps(800.0, 0.0) == 800.0
    assert loss_corrected_kbps(640.0, 20.0) == pytest.approx(800.0)
    assert loss_corrected_kbps(640.0, 50.0) == pytest.approx(640.0 / 0.75)
    assert loss_corrected_kbps(float("nan"), 10.0) == 0.0


def test_capacity_is_windowed_maximum():
    estimator = CapacityEstimator(window_s=5.0, min_kbps=100.0, max_kbps=20000.0)
    assert estimator.update(_report(total_rx_kbps=1200.0), _link(), 0.0) == 1200.0
    assert estimator.update(_report(total_rx_kbps=700.0), _link(), 1.0) == 1200.0
    # Once the 1200 kbit/s sample ages out, the cap is reflected.
    assert estimator.update(_report(total_rx_kbps=700.0), _link(), 6.0) == 700.0


def test_capacity_uses_best_of_report_and_monitor():
    estimator = CapacityEstimator()
    assert estimator.update(_report(total_rx_kbps=300.0), _link(rx_kbps=500.0), 0.0) == 500.0


def test_reports_without_throughput_hold_the_estimate():
    estimator = CapacityEstimator()
    # Non-video traffic alone is not evidence that video bandwidth is absent.
    assert estimator.update(_report(total_rx_kbps=0.0), _link(rx_kbps=1000.0), 0.0) == 2000.0
    assert estimator.update(_report(total_rx_kbps=1500.0), _link(), 1.0) == 1500.0


def test_capacity_clamps_and_survives_nan():
    estimator = CapacityEstimator(min_kbps=100.0, max_kbps=2000.0)
    assert estimator.update(_report(total_rx_kbps=50.0), _link(), 0.0) == 100.0
    assert estimator.update(_report(total_rx_kbps=5000.0), _link(), 1.0) == 2000.0

    estimator = CapacityEstimator()
    nan = float("nan")
    assert estimator.update(_report(total_rx_kbps=nan), _link(rx_kbps=nan), 0.0) == 2000.0
    assert estimator.update(_report(total_rx_kbps=800.0, frame_loss_pct=nan), _link(), 1.0) == 800.0
