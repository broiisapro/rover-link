"""Packet loss estimate, loss baseline and confirmed loss signals."""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest
from link_governor.congestion import LossBaseline, LossMonitor, packet_loss_pct

NAN = float("nan")


def _frame_loss(packet_loss: float, packets: int) -> float:
    return 100.0 * (1.0 - (1.0 - packet_loss / 100.0) ** packets)


def _monitor() -> LossMonitor:
    return LossMonitor(loss_threshold_pct=5.0, rtt_inflation_ratio=1.5, rtt_window_s=10.0)


def _tick(
    monitor: LossMonitor,
    second: float,
    frame_loss: float,
    rx_kbps: float = 60.0,
    rtt_ms: float = 50.0,
    age_s: float = 0.0,
):
    # 60 kbit/s delivered is one packet per frame at any loss used here, so
    # frame loss and packet loss are the same number.
    return monitor.update(
        SimpleNamespace(frame_loss_pct=frame_loss, video_rx_kbps=rx_kbps),
        SimpleNamespace(rtt_p50_ms=rtt_ms),
        second,
        report_age_s=age_s,
    )


@pytest.mark.parametrize("packet_loss", [5.0, 20.0])
@pytest.mark.parametrize(("sent_kbps", "packets"), [(150.0, 1), (900.0, 6), (2000.0, 12)])
def test_packet_loss_does_not_depend_on_the_frame_size(packet_loss, sent_kbps, packets):
    frame_loss = _frame_loss(packet_loss, packets)
    delivered = sent_kbps * (1.0 - frame_loss / 100.0)
    assert packet_loss_pct(frame_loss, delivered) == pytest.approx(packet_loss)


def test_packet_loss_edges():
    assert math.isnan(packet_loss_pct(NAN, 100.0))
    assert packet_loss_pct(0.0, 100.0) == 0.0
    assert packet_loss_pct(100.0, 0.0) == 100.0
    # Without a delivered rate the frame size is unknown.
    assert packet_loss_pct(40.0, 0.0) == 40.0
    assert packet_loss_pct(40.0, NAN) == 40.0


def test_baseline_learns_slowly_and_judges_against_what_it_learned():
    baseline = LossBaseline(minimum_pct=5.0, tau_s=15.0)
    baseline.observe(0.0, 0.0)
    assert baseline.is_above(20.0)
    baseline.observe(20.0, 1.0)
    assert baseline.loss_pct == pytest.approx(20.0 * (1.0 - math.exp(-1.0 / 15.0)))
    for second in range(2, 90):
        baseline.observe(20.0, float(second))
    assert baseline.loss_pct == pytest.approx(20.0, abs=0.1)
    assert not baseline.is_above(20.0)
    assert not baseline.is_above(29.0)
    assert baseline.is_above(31.0)


def test_steady_loss_never_signals():
    monitor = _monitor()
    for second in range(60):
        assert not _tick(monitor, float(second), 20.0).loss_rising


def test_a_rise_needs_two_consecutive_reports():
    monitor = _monitor()
    for second in range(5):
        _tick(monitor, float(second), 5.0)
    assert not _tick(monitor, 5.0, 40.0).loss_rising
    assert not _tick(monitor, 6.0, 5.0).loss_rising
    assert not _tick(monitor, 7.0, 40.0).loss_rising
    assert _tick(monitor, 8.0, 40.0).loss_rising


def test_one_report_read_on_two_ticks_counts_once():
    monitor = _monitor()
    _tick(monitor, 0.0, 0.0)
    assert not _tick(monitor, 1.0, 100.0, rx_kbps=0.0, age_s=0.4).loss_rising
    repeated = _tick(monitor, 2.0, 100.0, rx_kbps=0.0, age_s=1.4)
    assert not repeated.loss_rising
    assert not repeated.frames_undeliverable


@pytest.mark.parametrize("rtt_ms", [120.0, NAN])
def test_baseline_is_frozen_while_a_queue_is_possible(rtt_ms):
    """Loss under an inflated or unknown RTT may be the rover's own queue."""
    monitor = _monitor()
    for second in range(3):
        _tick(monitor, float(second), 5.0)
    for second in range(3, 9):
        signals = _tick(monitor, float(second), 40.0, rtt_ms=rtt_ms)
    assert signals.loss_rising
    assert monitor.baseline.loss_pct == pytest.approx(5.0)


def test_silent_receiver_signals_without_teaching_the_baseline():
    monitor = _monitor()
    _tick(monitor, 0.0, 100.0, rx_kbps=0.0)
    signals = _tick(monitor, 1.0, 100.0, rx_kbps=0.0)
    assert signals.loss_rising
    assert signals.frames_undeliverable
    assert monitor.baseline.loss_pct is None


def test_undeliverable_frames_are_flagged_above_half():
    monitor = _monitor()
    for second in range(5):
        assert not _tick(monitor, float(second), 50.0).frames_undeliverable
    assert not _tick(monitor, 5.0, 51.0).frames_undeliverable
    signals = _tick(monitor, 6.0, 51.0)
    assert signals.frames_undeliverable
    # The loss itself is the link's own and has not risen.
    assert not signals.loss_rising


def test_unusable_loss_changes_nothing():
    monitor = _monitor()
    _tick(monitor, 0.0, 10.0)
    signals = _tick(monitor, 1.0, NAN)
    assert not signals.loss_rising
    assert monitor.baseline.loss_pct == pytest.approx(10.0)
