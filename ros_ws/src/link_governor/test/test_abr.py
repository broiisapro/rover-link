"""Adaptive bitrate controller behaviour (FR-1.12)."""

import os
from pathlib import Path

from link_governor.abr import HOLD_AFTER_DECREASE_S, AbrController
from rover_link_msgs.msg import LinkQuality, ReceiverReport


def _report(loss_pct: float = 0.0, video_rx_kbps: float = 0.0) -> ReceiverReport:
    msg = ReceiverReport()
    msg.t_sent_ns = 0
    msg.window_s = 0.5
    msg.video_rx_kbps = float(video_rx_kbps)
    msg.total_rx_kbps = float(video_rx_kbps)
    msg.frame_loss_pct = float(loss_pct)
    msg.max_gap_ms = 0.0
    return msg


def _link(rtt_p50_ms: float = 5.0, rx_kbps: float = 0.0) -> LinkQuality:
    msg = LinkQuality()
    msg.side = "rover"
    msg.rtt_p50_ms = float(rtt_p50_ms)
    msg.rx_kbps = float(rx_kbps)
    msg.rssi_source = "simulated"
    return msg


def test_decrease_on_loss():
    controller = AbrController()
    assert controller.step(_report(loss_pct=10.0), _link(), 2500.0, 0.0) == 1700
    assert controller.step(_report(loss_pct=10.0), _link(), 2500.0, 10.0) == 1445

    # Sustained loss walks the bitrate down to the floor and stops there.
    now = 10.0
    for _ in range(40):
        now += HOLD_AFTER_DECREASE_S
        controller.step(_report(loss_pct=20.0), _link(), 2500.0, now)
    assert controller.current_kbps == 150

    # An RTT p50 more than 50 % above its 10 s minimum also cuts.
    controller = AbrController()
    assert controller.step(_report(), _link(rtt_p50_ms=50.0), 2500.0, 0.0) is None
    assert controller.step(_report(), _link(rtt_p50_ms=100.0), 2500.0, 1.0) == 1700


def test_additive_increase():
    controller = AbrController()
    assert controller.step(_report(video_rx_kbps=2000.0), _link(), 2500.0, 0.0) == 2200
    assert controller.step(_report(video_rx_kbps=2050.0), _link(), 2500.0, 1.0) == 2400
    # The receiver stopped keeping up: no increase.
    assert controller.step(_report(video_rx_kbps=1000.0), _link(), 2500.0, 2.0) is None

    controller = AbrController()
    for second in range(40):
        controller.step(_report(video_rx_kbps=3000.0), _link(), 400.0, float(second))
    assert controller.current_kbps == 400


def test_rate_limit_one_change_per_second():
    controller = AbrController()
    assert controller.step(_report(video_rx_kbps=2000.0), _link(), 2500.0, 0.0) == 2200
    assert controller.step(_report(video_rx_kbps=2000.0), _link(), 2500.0, 0.5) is None
    assert controller.step(_report(video_rx_kbps=2000.0), _link(), 2500.0, 0.99) is None
    assert controller.step(_report(video_rx_kbps=2000.0), _link(), 2500.0, 1.0) == 2400
    assert controller.step(_report(video_rx_kbps=2000.0), _link(), 2500.0, 1.5) is None
    assert controller.step(_report(video_rx_kbps=2400.0), _link(), 2500.0, 2.0) == 2500


def test_hold_after_decrease():
    controller = AbrController()
    assert controller.step(_report(loss_pct=10.0), _link(), 2500.0, 0.0) == 1700
    assert controller.step(_report(video_rx_kbps=2000.0), _link(), 2500.0, 1.0) is None
    assert controller.step(_report(video_rx_kbps=2000.0), _link(), 2500.0, 2.0) is None
    assert (
        controller.step(_report(video_rx_kbps=2000.0), _link(), 2500.0, HOLD_AFTER_DECREASE_S)
        == 1900
    )


def test_floor_holds_when_the_budget_is_below_it():
    controller = AbrController()
    assert controller.step(_report(loss_pct=10.0), _link(), 0.0, 0.0) == 150
    assert controller.current_kbps == 150
    # Already at the floor: no further change is emitted.
    assert controller.step(_report(loss_pct=10.0), _link(), 100.0, 10.0) is None


def test_governor_has_no_ground_truth():
    for key in os.environ:
        assert not key.startswith("RL_COND_"), f"ground truth env {key}"
        assert "NETEM" not in key.upper(), f"ground truth env {key}"

    package_dir = Path(__file__).resolve().parents[1] / "link_governor"
    assert package_dir.is_dir(), package_dir
    forbidden = ("RL_COND", "NETEM", "condition.json")
    for path in sorted(package_dir.rglob("*.py")):
        text = path.read_text(encoding="utf-8")
        for token in forbidden:
            assert token not in text, f"{path} mentions {token}"
