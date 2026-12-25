"""Sliding-window link statistics."""

import math

import numpy as np
import pytest
from link_monitor.rssi_model import RssiModel
from link_monitor.window import LinkWindow


def test_rtt_percentiles_known_values():
    window = LinkWindow(window_s=5.0, echo_timeout_s=0.0)
    for seq, rtt_ms in enumerate([10.0, 20.0, 30.0, 40.0, 50.0], start=1):
        assert window.add_echo(seq, seq * 100_000_000, rtt_ms) is True

    stats = window.stats(600_000_000)
    assert stats.window_s == 5.0
    assert stats.rtt_p50_ms == pytest.approx(30.0)
    # numpy linear interpolation: index 3.8 of [10, 20, 30, 40, 50] -> 48.
    assert stats.rtt_p95_ms == pytest.approx(48.0)


def test_rtt_window_evicts_old_samples():
    window = LinkWindow(window_s=5.0, echo_timeout_s=0.0)
    window.add_echo(1, 0, 1000.0)
    window.add_echo(2, 5_500_000_000, 100.0)

    stats = window.stats(5_600_000_000)
    assert stats.rtt_p50_ms == pytest.approx(100.0)
    assert stats.rtt_p95_ms == pytest.approx(100.0)


def test_loss_with_seq_gaps_and_duplicates():
    window = LinkWindow(window_s=5.0, echo_timeout_s=0.0)
    for seq in range(1, 11):
        window.add_probe_sent(seq, seq * 100_000_000)
    for seq in (1, 2, 5, 6, 7, 8, 10):
        window.add_echo(seq, seq * 100_000_000 + 1_000_000, 1.0)

    # A duplicated echo of seq 5 and an echo of a never-sent seq 99 change
    # nothing: duplicates are ignored and unknown sequences are not received.
    assert window.add_echo(5, 500_000_000, 1.0) is False
    window.add_echo(99, 950_000_000, 1.0)

    # 3, 4 and 9 never echoed -> 30 % loss.
    assert window.probe_loss_pct(1_000_000_000) == pytest.approx(30.0)
    assert window.stats(1_000_000_000).probe_loss_pct == pytest.approx(30.0)


def test_probes_in_flight_are_not_lost():
    window = LinkWindow(window_s=5.0, echo_timeout_s=1.0)
    window.add_probe_sent(1, 0)
    window.add_probe_sent(2, 900_000_000)
    window.add_echo(1, 5_000_000, 5.0)

    # Probe 2 is only 100 ms old at t = 1 s, so it may still be in flight.
    assert window.probe_loss_pct(1_000_000_000) == pytest.approx(0.0)
    # By t = 2.1 s its echo is overdue: one of two eligible probes is lost.
    assert window.probe_loss_pct(2_100_000_000) == pytest.approx(50.0)


def test_rx_kbps_from_window_bytes():
    window = LinkWindow(window_s=5.0)
    window.add_rx_bytes(999, 0)
    window.add_rx_bytes(1250, 1_000_000_000)
    window.add_rx_bytes(1250, 2_000_000_000)

    # 2500 bytes over the 5 s window = 4 kbit/s; the byte at t = 0 is outside.
    assert window.stats(6_000_000_000).rx_kbps == pytest.approx(4.0)


def test_empty_window_stats():
    stats = LinkWindow().stats(1_000_000_000)
    assert math.isnan(stats.rtt_p50_ms)
    assert math.isnan(stats.rtt_p95_ms)
    assert math.isnan(stats.probe_loss_pct)
    assert stats.rx_kbps == 0.0


def test_a_dead_link_never_reads_as_free_of_loss():
    window = LinkWindow(window_s=5.0, echo_timeout_s=2.0)
    readings = []
    for tenth in range(80):
        window.add_probe_sent(tenth, tenth * 100_000_000)
        readings.append(window.probe_loss_pct(tenth * 100_000_000))
    # Unknown until the first echo is overdue, then total loss.
    assert all(math.isnan(value) for value in readings[:20])
    assert readings[20:] == [100.0] * 60


def test_rssi_monotonic_in_distance_mean():
    model = RssiModel(seed=7)
    means = [
        float(np.mean([model.rssi_dbm(distance) for _ in range(400)]))
        for distance in (1.0, 10.0, 100.0)
    ]
    assert means[0] > means[1] > means[2]
    # P0 = -40 dBm at d0 = 1 m and n = 2.7 -> -67 dBm at 10 m, -94 at 100 m.
    assert means[1] == pytest.approx(-67.0, abs=0.5)
    assert means[2] == pytest.approx(-94.0, abs=0.5)


@pytest.mark.parametrize("set_back_s", [2, 3600])
def test_a_clock_set_back_leaves_no_old_samples(set_back_s):
    window = LinkWindow(window_s=5.0, echo_timeout_s=0.5)

    def second(seq: int, t_s: int, rtt_ms: float) -> None:
        window.add_probe_sent(seq, t_s * 10**9)
        window.add_echo(seq, t_s * 10**9 + 1_000_000, rtt_ms)
        window.add_rx_bytes(125_000, t_s * 10**9)

    for seq in range(1, 11):
        second(seq, 10_000 + seq, 900.0)
        window.stats((10_000 + seq) * 10**9 + 600_000_000)  # the node asks all the time
    start_s = 10_010 - set_back_s
    for seq in range(11, 31):
        second(seq, start_s + seq - 10, 10.0)
        stats = window.stats((start_s + seq - 10) * 10**9 + 600_000_000)
        assert stats.rx_kbps <= 1000.0  # five seconds of 1000 kbit/s, never more
    assert (stats.rtt_p50_ms, stats.rtt_p95_ms, stats.probe_loss_pct) == (10.0, 10.0, 0.0)


def test_an_answer_that_overtook_a_clock_change_has_no_round_trip_time():
    window = LinkWindow(window_s=5.0, echo_timeout_s=0.0)
    window.add_probe_sent(1, 1_000_000_000)
    assert window.add_echo(1, 1_000_000_000, -3_600_000.0) is True
    stats = window.stats(1_100_000_000)
    assert math.isnan(stats.rtt_p50_ms)
    assert stats.probe_loss_pct == 0.0  # it did arrive
