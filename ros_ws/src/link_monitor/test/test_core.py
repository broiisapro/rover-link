"""Monitor core bookkeeping: probes, echoes, quality samples, peer topics."""

import pytest
from link_monitor.core import PEER, MonitorCore, topics_received_from_peer
from link_monitor.rssi_model import RssiModel
from link_monitor.window import LinkWindow


def _core(side: str = "rover") -> MonitorCore:
    return MonitorCore(
        side,
        window=LinkWindow(window_s=5.0, echo_timeout_s=0.0),
        rssi=RssiModel(sigma_db=0.0, seed=1),
    )


def test_peer_mapping():
    assert PEER == {"rover": "base", "base": "rover"}
    assert _core("rover").peer == "base"
    assert _core("base").peer == "rover"
    with pytest.raises(ValueError):
        MonitorCore("orbiter")


def test_next_probe_registers_each_sequence():
    core = _core()
    assert core.next_probe(1_000) == (1, 1_000)
    assert core.next_probe(2_000) == (2, 2_000)
    # With a zero echo timeout and no echoes, both probes are lost.
    assert core.window.probe_loss_pct(3_000) == pytest.approx(100.0)


def test_on_echo_computes_rtt_and_ignores_duplicates():
    core = _core()
    seq, t_sent = core.next_probe(0)
    assert core.on_echo(seq, t_sent, 200_000_000) is True
    assert core.on_echo(seq, t_sent, 250_000_000) is False

    stats = core.window.stats(200_000_000)
    assert stats.rtt_p50_ms == pytest.approx(200.0)
    assert stats.probe_loss_pct == pytest.approx(0.0)


def test_quality_sample_reports_window_and_rssi():
    core = _core()
    seq, t_sent = core.next_probe(0)
    core.on_echo(seq, t_sent, 100_000_000)
    core.add_rx_bytes(1250, 100_000_000)
    core.on_rover_state(3.0, 4.0)

    sample = core.quality(200_000_000)
    assert sample.side == "rover"
    assert sample.window_s == 5.0
    assert sample.rtt_p50_ms == pytest.approx(100.0)
    assert sample.rtt_p95_ms == pytest.approx(100.0)
    assert sample.probe_loss_pct == pytest.approx(0.0)
    assert sample.rx_kbps == pytest.approx(2.0)
    assert sample.rssi_source == "simulated"
    # Distance 5 m -> -40 - 27 * log10(5) = -58.87 dBm.
    assert sample.rssi_dbm == pytest.approx(-58.87, abs=0.01)
    assert sample.record() == {
        "side": "rover",
        "t_ns": 200_000_000,
        "rtt_p50_ms": 100.0,
        "rtt_p95_ms": 100.0,
        "probe_loss_pct": 0.0,
        "rx_kbps": 2.0,
        "rssi_dbm": sample.rssi_dbm,
        "rssi_source": "simulated",
    }


def test_topics_received_from_peer():
    from_base = {spec.name for spec in topics_received_from_peer("rover")}
    assert {
        "/rl/estop/cmd",
        "/rl/estop/heartbeat",
        "/rl/teleop/cmd",
        "/rl/video/receiver_report",
        "/rl/link/probe/base",
        "/rl/link/echo/rover",
    } <= from_base
    assert "/rl/video/frames" not in from_base

    from_rover = {spec.name for spec in topics_received_from_peer("base")}
    assert {
        "/rl/rover/state",
        "/rl/science/sample",
        "/rl/video/frames",
        "/rl/link/probe/rover",
        "/rl/link/echo/base",
        "/rl/link/quality/rover",
    } <= from_rover
    assert "/rl/teleop/cmd" not in from_rover

    with pytest.raises(ValueError):
        topics_received_from_peer("orbiter")
