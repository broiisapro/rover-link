"""Receiver accounting tests on synthetic frame streams.

Covers the receive statistics behind ``ReceiverReport`` and the completion
path (displayability + stall) for streams with gaps, lost frames and keyframe
recovery.
"""

from __future__ import annotations

import pytest
from rover_video.receiver import ReceiverCore, ReceiverStats

T_NS = 66_666_666


def _note_run(stats: ReceiverStats, count: int, start_ns: int, nbytes: int = 1000) -> None:
    for index in range(count):
        stats.note_frame(index + 1, start_ns + index * T_NS, nbytes)


def test_report_before_any_frame_is_zero() -> None:
    stats = ReceiverStats()
    report = stats.report(5_000_000_000)
    assert report.window_s == 0.0
    assert report.video_rx_kbps == 0.0
    assert report.total_rx_kbps == 0.0
    assert report.frame_loss_pct == 0.0
    assert report.max_gap_ms == 0.0


def test_report_healthy_sequence() -> None:
    stats = ReceiverStats(window_s=2.0)
    _note_run(stats, 31, 0, nbytes=1000)
    report = stats.report(2_000_000_000)
    assert report.window_s == pytest.approx(2.0)
    assert report.video_rx_kbps == pytest.approx(31 * 1000 * 8 / 2 / 1000, rel=1e-6)
    assert report.total_rx_kbps == report.video_rx_kbps
    assert report.frame_loss_pct == 0.0
    assert report.max_gap_ms == pytest.approx(T_NS / 1e6, rel=1e-3)


def test_report_loss_from_sequence_gaps() -> None:
    stats = ReceiverStats(window_s=2.0)
    # 30 expected frames, 25 received: five lost inside the window.
    received = [seq for seq in range(1, 31) if seq not in (5, 6, 7, 8, 9)]
    for index, seq in enumerate(received):
        stats.note_frame(seq, index * T_NS, 1000)
    report = stats.report(2_000_000_000)
    assert report.frame_loss_pct == pytest.approx(100 * 5 / 30, rel=1e-6)


def test_report_no_frames_in_window_is_total_loss_once_started() -> None:
    stats = ReceiverStats(window_s=2.0)
    _note_run(stats, 5, 0)
    report = stats.report(10_000_000_000)
    assert report.frame_loss_pct == 100.0


def test_report_counts_duplicate_bytes_without_counting_duplicate_frames() -> None:
    stats = ReceiverStats(window_s=2.0)
    stats.note_frame(1, 0, 1000)
    stats.note_frame(2, T_NS, 1000)
    stats.note_frame(2, T_NS + 1000, 1000)  # duplicate copy
    stats.note_frame(3, 2 * T_NS, 1000)
    report = stats.report(500_000_000)
    # The duplicated frame is one frame for loss and gap purposes ...
    assert report.frame_loss_pct == 0.0
    assert report.max_gap_ms == pytest.approx(T_NS / 1e6, rel=1e-3)
    # ... but all four received copies count as load for the governor.
    assert report.video_rx_kbps == pytest.approx(4 * 1000 * 8 / 0.5 / 1000, rel=1e-6)
    assert report.total_rx_kbps == report.video_rx_kbps


def test_report_max_gap_is_the_largest_receipt_interval() -> None:
    stats = ReceiverStats(window_s=2.0)
    stats.note_frame(1, 0, 1000)
    # Next frame arrives 1 s later, still inside the window.
    stats.note_frame(2, 1_000_000_000, 1000)
    report = stats.report(1_500_000_000)
    assert report.max_gap_ms == pytest.approx(1000.0, rel=1e-6)


def test_the_first_report_does_not_claim_a_huge_rate() -> None:
    stats = ReceiverStats()
    stats.note_frame(1, 0, 16_000)
    report = stats.report(5_000_000)
    assert report.window_s == 0.5
    assert report.video_rx_kbps == pytest.approx(256.0)


def test_shard_bytes_leave_the_window_like_frames_do() -> None:
    stats = ReceiverStats(window_s=2.0)
    stats.note_bytes(0, 1_000_000)
    stats.note_bytes(1_500_000_000, 1000)
    # Nothing arrives after that, so only the report can leave the old ones out.
    assert stats.report(3_000_000_000).video_rx_kbps == pytest.approx(4.0)


def test_core_marks_frames_after_gap_non_displayable_until_keyframe() -> None:
    core = ReceiverCore()
    records = [
        core.on_completed(1, 0, True, True, 1_000_000),
        core.on_completed(2, T_NS, False, True, T_NS + 1_000_000),
        core.on_completed(3, 2 * T_NS, False, True, 2 * T_NS + 1_000_000),
        # frame 4 never arrives
        core.on_completed(5, 4 * T_NS, False, True, 4 * T_NS + 1_000_000),
        core.on_completed(6, 5 * T_NS, False, False, None),
        core.on_completed(7, 6 * T_NS, True, True, 6 * T_NS + 1_000_000),
        core.on_completed(8, 7 * T_NS, False, True, 7 * T_NS + 1_000_000),
    ]
    assert [record.displayable for record in records] == [
        True,
        True,
        True,
        False,
        False,
        True,
        True,
    ]
    assert records[4].decode_ok is False
    assert records[4].t_decoded_ns is None
    assert records[0].to_json() == {
        "frame_seq": 1,
        "t_recv_ns": 0,
        "t_decoded_ns": 1_000_000,
        "decode_ok": True,
        "displayable": True,
        "keyframe": True,
        "stream": "full",
    }


def test_core_stall_state_reflects_a_one_second_hole() -> None:
    core = ReceiverCore()
    now = 2_000_000_000
    for index in range(16):
        core.on_completed(index + 1, index * T_NS, index == 0, True, index * T_NS)
    # Next displayable frame arrives one second after the last.
    core.on_completed(17, now, False, True, now)
    stats = core.stats(now)
    assert stats.stall_active is False
    expected_stall_ns = (now - 15 * T_NS) - T_NS
    assert stats.stall_pct_10s == pytest.approx(100 * expected_stall_ns / now, rel=1e-6)


def test_duplicate_filter_keeps_the_first_copy() -> None:
    from rover_video.receiver import DuplicateFilter

    dedupe = DuplicateFilter()

    assert dedupe.is_new(1, 0) is True
    assert dedupe.is_new(2, 0) is True
    assert dedupe.is_new(2, 0) is False
    assert dedupe.is_new(3, 0) is True
    assert dedupe.is_new(1, 0) is False
    assert dedupe.duplicates == 2
    assert dedupe.highest == 3


def test_duplicate_filter_starts_every_stream_as_new() -> None:
    from rover_video.receiver import DuplicateFilter

    dedupe = DuplicateFilter()

    assert dedupe.highest is None
    assert dedupe.is_new(0, 0) is True
    assert dedupe.is_new(0, 0) is False


def test_nothing_is_lost_before_the_first_frame_can_be_whole() -> None:
    """As shards a frame takes up to 45 ms, and a report may fall into that."""
    stats = ReceiverStats()
    stats.note_bytes(0, 1200)
    assert stats.report(20_000_000).frame_loss_pct == 0.0
    # Still none after three frame intervals: now something is wrong.
    assert stats.report(200_000_000).frame_loss_pct == 100.0


def test_a_restart_keeps_the_bytes_of_its_first_frame() -> None:
    stats = ReceiverStats()
    for index in range(5):
        stats.note_bytes(index * T_NS, 1_000_000)
        stats.note_frame(50 + index, index * T_NS, 0)
    start_ns = 10 * T_NS
    for index in range(4):
        stats.note_bytes(start_ns + index, 1125)
    stats.restart(start_ns)
    stats.note_frame(1, start_ns + 4, 0)
    report = stats.report(start_ns + 100_000_000)
    assert report.video_rx_kbps == pytest.approx(4500 * 8 / 1000 / report.window_s)
    assert report.frame_loss_pct == 0.0


def test_a_pause_is_no_gap_between_frames() -> None:
    stats = ReceiverStats()
    for index in range(10):
        stats.note_frame(1 + index, index * T_NS, 1000)
    for index in range(1, 10):
        stats.report(10 * T_NS + index * 500_000_000, paused=True)
    resumed_ns = 10 * T_NS + 5_000_000_000
    for index in range(10):
        stats.note_frame(12 + index, resumed_ns + index * T_NS, 1000)
    assert stats.report(resumed_ns + 9 * T_NS).max_gap_ms == pytest.approx(T_NS / 1e6)
