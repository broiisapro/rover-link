"""Packet-equivalent loss and the slow loss baseline (decision K51)."""

import math

import pytest
from link_governor.congestion import LossBaseline, RttStepDetector, packet_loss_pct


def _frame_loss(packet_loss_pct: float, fragments: int) -> float:
    """Frame loss for independent packet loss over a frame of n fragments."""
    return 100.0 * (1.0 - (1.0 - packet_loss_pct / 100.0) ** fragments)


def test_frame_loss_converts_back_to_packet_loss():
    # Twelve fragments per frame at 5 % packet loss lose about 46 % of frames;
    # the conversion recovers the packet rate the link actually has.
    frame_loss = _frame_loss(5.0, 12)
    assert frame_loss == pytest.approx(45.97, abs=0.05)
    delivered_kbps = 2000.0 * (1.0 - frame_loss / 100.0)
    assert packet_loss_pct(frame_loss, delivered_kbps) == pytest.approx(5.0, abs=0.1)


def test_conversion_is_invariant_to_frame_size():
    """The same random loss reads the same whatever the encoder's rate."""
    for fragments, target_kbps in ((1, 150.0), (6, 900.0), (12, 2000.0)):
        frame_loss = _frame_loss(5.0, fragments)
        delivered_kbps = target_kbps * (1.0 - frame_loss / 100.0)
        assert packet_loss_pct(frame_loss, delivered_kbps) == pytest.approx(5.0, abs=0.1)


def test_conversion_edges():
    assert packet_loss_pct(float("nan"), 100.0) != packet_loss_pct(float("nan"), 100.0)
    assert packet_loss_pct(0.0, 100.0) == 0.0
    assert packet_loss_pct(100.0, 0.0) == 100.0
    # No throughput evidence: there is no frame size to normalise with, so the
    # raw frame loss is returned.
    assert packet_loss_pct(40.0, 0.0) == pytest.approx(40.0)


def test_baseline_absorbs_constant_loss():
    baseline = LossBaseline(tau_s=10.0, margin_pct=8.0, relative_margin=0.5)
    for second in range(60):
        baseline.observe(20.0, float(second), congested=False)

    assert baseline.loss_pct == pytest.approx(20.0, abs=0.5)
    assert not baseline.is_above(20.0)
    assert baseline.threshold_pct() == pytest.approx(30.0)
    # A clear rise still signals.
    assert baseline.is_above(40.0)


def test_baseline_seeds_and_freezes_under_congestion():
    baseline = LossBaseline(tau_s=10.0)
    baseline.observe(5.0, 0.0, congested=False)
    # Queue loss does not raise the baseline used to judge later samples.
    baseline.observe(50.0, 1.0, congested=True)
    assert baseline.loss_pct == pytest.approx(5.0)

    # Once the queue is gone, sustained loss slowly becomes the new baseline.
    for second in range(2, 12):
        baseline.observe(50.0, float(second), congested=False)
    assert 5.0 < baseline.loss_pct < 50.0
    assert baseline.loss_pct == pytest.approx(50.0 - 45.0 * math.exp(-10.0 / 10.0), abs=0.5)


def test_baseline_ignores_nan():
    baseline = LossBaseline()
    baseline.observe(float("nan"), 0.0, congested=False)
    assert baseline.loss_pct is None
    assert not baseline.is_above(float("nan"))


def test_rtt_step_detector_fires_once_after_the_hold():
    detector = RttStepDetector(ratio=6.0, hold_s=2.0)
    assert not detector.update(200.0, 1.0, 0.0)
    assert not detector.update(200.0, 1.0, 1.0)
    assert detector.update(200.0, 1.0, 2.0)
    # Only the transition is reported; the new level is not a step again.
    assert not detector.update(200.0, 1.0, 3.0)


def test_rtt_step_detector_ignores_a_transient_and_a_gradual_rise():
    detector = RttStepDetector(ratio=6.0, hold_s=2.0)
    assert not detector.update(200.0, 1.0, 0.0)
    assert not detector.update(1.5, 1.0, 1.0)  # back to normal before the hold
    assert not detector.update(200.0, 1.0, 2.0)
    assert not detector.update(200.0, 1.0, 3.0)
    assert detector.update(200.0, 1.0, 4.0)

    # A queue that grows 15 % per second reaches only 4.05x its 10 s minimum.
    gradual = RttStepDetector(ratio=6.0, hold_s=2.0)
    for second in range(60):
        rtt = 50.0 * 1.15**second
        rtt_min = 50.0 * 1.15 ** max(0, second - 10)
        assert not gradual.update(rtt, rtt_min, float(second))
