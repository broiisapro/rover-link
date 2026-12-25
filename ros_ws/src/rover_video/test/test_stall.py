"""Stall accounting tests on synthetic displayable-frame sequences.

All expectations are hand-computed with T = 1/15 s, a stall gap threshold of
3T = 200 ms and a stall contribution of gap - T per stall.
"""

from __future__ import annotations

import pytest
from rover_video.stall import FPS, StallTracker

T_NS = 66_666_666  # 1/15 s rounded down
T = 1e9 / FPS


def test_stats_before_any_frame_are_zero() -> None:
    tracker = StallTracker()
    stats = tracker.stats(5_000_000_000)
    assert stats.fps_displayable == 0.0
    assert stats.stall_active is False
    assert stats.stall_pct_10s == 0.0


def test_healthy_sequence_has_no_stall_and_nominal_fps() -> None:
    tracker = StallTracker()
    for index in range(151):
        tracker.add_frame(index * T_NS, displayable=True)
    now = 151 * T_NS
    stats = tracker.stats(now)
    assert stats.stall_pct_10s == pytest.approx(0.0, abs=1e-9)
    assert stats.stall_active is False
    assert stats.fps_displayable == pytest.approx(15.0, rel=1e-3)


def test_stall_pct_known_sequence() -> None:
    """10 s window, one 1 s gap: stall time is (1 s - T) -> 9.333 %."""
    tracker = StallTracker()
    frames = [index * T_NS for index in range(61)]  # 0 .. 4.0 s
    gap_start = 5_000_000_000
    frames += [gap_start + index * T_NS for index in range(76)]  # 5.0 .. 10.0 s
    for t_ns in frames:
        tracker.add_frame(t_ns, displayable=True)

    stats = tracker.stats(10_000_000_000)
    expected_stall_ns = (gap_start - 60 * T_NS) - T_NS
    assert stats.stall_pct_10s == pytest.approx(100.0 * expected_stall_ns / 1e10, rel=1e-6)
    assert stats.stall_active is False
    assert stats.fps_displayable == pytest.approx(len(frames) / 10.0, rel=1e-3)


def test_stall_active_crosses_the_threshold_at_three_intervals() -> None:
    tracker = StallTracker()
    tracker.add_frame(0, displayable=True)
    three_intervals = 200_000_000  # exactly 3 x 1/15 s
    assert tracker.stats(three_intervals).stall_active is False
    assert tracker.stats(three_intervals + 1).stall_active is True


def test_ongoing_stall_counts_up_to_the_report_time() -> None:
    tracker = StallTracker()
    tracker.add_frame(0, displayable=True)
    stats = tracker.stats(1_000_000_000)
    assert stats.stall_active is True
    assert stats.stall_pct_10s == pytest.approx(100.0 * (1e9 - T) / 1e9, rel=1e-6)
    assert stats.fps_displayable == pytest.approx(1.0)


def test_non_displayable_frames_never_end_a_stall() -> None:
    tracker = StallTracker()
    tracker.add_frame(0, displayable=True)
    for index in range(1, 15):
        tracker.add_frame(index * T_NS, displayable=False)
    stats = tracker.stats(1_000_000_000)
    assert stats.stall_active is True
    assert stats.fps_displayable == pytest.approx(1.0)
    assert stats.stall_pct_10s == pytest.approx(100.0 * (1e9 - T) / 1e9, rel=1e-6)
    assert tracker.displayable_count == 1


def test_stall_older_than_the_window_drops_out() -> None:
    tracker = StallTracker()
    frames = [index * T_NS for index in range(31)]  # 0 .. 2.0 s
    frames += [4_000_000_000 + index * T_NS for index in range(241)]  # 4.0 .. 20.0 s
    for t_ns in frames:
        tracker.add_frame(t_ns, displayable=True)

    stats = tracker.stats(20_000_000_000)
    assert stats.stall_pct_10s == pytest.approx(0.0, abs=1e-9)
    assert stats.stall_active is False
    assert stats.fps_displayable == pytest.approx(15.0, rel=1e-3)


def test_window_start_is_clamped_to_the_first_frame() -> None:
    """A two-second-old stream reports over two seconds, not ten."""
    tracker = StallTracker()
    for index in range(31):
        tracker.add_frame(index * T_NS, displayable=True)
    stats = tracker.stats(2_000_000_000)
    assert stats.fps_displayable == pytest.approx(31 / 2.0, rel=1e-3)
    assert stats.stall_pct_10s == pytest.approx(0.0, abs=1e-9)


def _percent(shown_ns: list[int], now_ns: int, first_ns: int = 0) -> float:
    """The 10 s percentage after frames every T, of which only some are displayable."""
    tracker = StallTracker()
    shown = set(shown_ns)
    for t_ns in sorted({first_ns, *shown, *range(first_ns, now_ns, T_NS)}):
        tracker.add_frame(t_ns, displayable=t_ns in shown)
    return tracker.stats(now_ns).stall_pct_10s


def test_a_stream_that_never_shows_a_frame_is_all_stall() -> None:
    assert _percent([], 10_000_000_000) == pytest.approx(100 * (1 - T / 1e10), abs=1e-6)


def test_time_before_the_first_displayable_frame_is_stall() -> None:
    good = [5_000_000_000 + index * T_NS for index in range(75)]
    assert _percent(good, 10_000_000_000) == pytest.approx(100 * (5e9 - T) / 1e10, abs=1e-6)


@pytest.mark.parametrize("silence_s", [10, 15, 60])
def test_silence_longer_than_the_window_never_passes_100_percent(silence_s: int) -> None:
    tracker = StallTracker()
    tracker.add_frame(0, displayable=True)
    stats = tracker.stats(silence_s * 1_000_000_000)
    assert stats.stall_active is True
    assert 99.0 < stats.stall_pct_10s <= 100.0


def test_only_the_part_of_a_gap_inside_the_window_counts() -> None:
    """A 58 s outage that ended two seconds ago fills eight of the last ten seconds."""
    tracker = StallTracker()
    tracker.add_frame(0, displayable=True)
    for index in range(31):
        tracker.add_frame(58_000_000_000 + index * T_NS, displayable=True)
    stats = tracker.stats(60_000_000_000)
    assert stats.stall_active is False
    assert stats.stall_pct_10s == pytest.approx(100 * (8e9 - T) / 1e10, abs=1e-6)


def test_the_first_report_does_not_claim_more_frames_than_were_sent() -> None:
    """One frame 5 ms ago is not a rate of 200 frames a second."""
    tracker = StallTracker()
    now_ns = 0
    for index in range(45):
        tracker.add_frame(index * T_NS, displayable=True)
        for later_ns in (1, 5_000_000, T_NS - 1):
            now_ns = index * T_NS + later_ns
            assert tracker.stats(now_ns).fps_displayable <= 1.1 * FPS
    assert tracker.stats(now_ns).fps_displayable == pytest.approx(FPS, rel=0.05)
