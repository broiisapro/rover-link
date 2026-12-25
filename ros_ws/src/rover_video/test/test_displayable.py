"""Displayable-frame logic tests, including the classic-bug guard."""

from __future__ import annotations

from rover_video.displayable import DisplayableTracker


def test_frames_after_gap_marked_non_displayable_until_keyframe() -> None:
    """The classic bug: a lost frame must suppress output until a keyframe.

    Frames that decode after a frame_seq gap are concealed output; they must
    never be counted as displayable.
    """
    tracker = DisplayableTracker()
    assert tracker.update(1, keyframe=True, decode_ok=True) is True
    assert tracker.update(2, keyframe=False, decode_ok=True) is True
    assert tracker.update(3, keyframe=False, decode_ok=True) is True

    # frame_seq 4 is lost.
    assert tracker.update(5, keyframe=False, decode_ok=True) is False
    assert tracker.gap_since_keyframe is True
    assert tracker.update(6, keyframe=False, decode_ok=True) is False
    assert tracker.update(7, keyframe=False, decode_ok=True) is False

    # The next keyframe ends the suppression and is itself displayable.
    assert tracker.update(8, keyframe=True, decode_ok=True) is True
    assert tracker.gap_since_keyframe is False
    assert tracker.update(9, keyframe=False, decode_ok=True) is True


def test_nothing_is_displayable_before_the_first_keyframe() -> None:
    tracker = DisplayableTracker()
    assert tracker.update(40, keyframe=False, decode_ok=True) is False
    assert tracker.update(41, keyframe=False, decode_ok=True) is False
    assert tracker.update(42, keyframe=True, decode_ok=True) is True


def test_decode_failure_is_not_displayable() -> None:
    tracker = DisplayableTracker()
    assert tracker.update(1, keyframe=True, decode_ok=True) is True
    assert tracker.update(2, keyframe=False, decode_ok=False) is False
    # Frame 3 is predicted from the frame that failed.
    assert tracker.update(3, keyframe=False, decode_ok=True) is False


def test_keyframe_that_fails_to_decode_does_not_become_displayable() -> None:
    tracker = DisplayableTracker()
    assert tracker.update(1, keyframe=True, decode_ok=True) is True
    assert tracker.update(3, keyframe=False, decode_ok=True) is False
    assert tracker.update(4, keyframe=True, decode_ok=False) is False
    assert tracker.update(5, keyframe=False, decode_ok=True) is False
    assert tracker.update(6, keyframe=True, decode_ok=True) is True


def test_duplicates_are_never_displayable_and_keep_the_gap_state() -> None:
    tracker = DisplayableTracker()
    assert tracker.update(1, keyframe=True, decode_ok=True) is True
    assert tracker.update(2, keyframe=False, decode_ok=True) is True
    # frame_seq 3 lost, 4 arrives suppressed.
    assert tracker.update(4, keyframe=False, decode_ok=True) is False
    # Duplicate of 4 does not change anything, even though it is a keyframe.
    assert tracker.update(4, keyframe=True, decode_ok=True) is False
    assert tracker.gap_since_keyframe is True
    assert tracker.update(5, keyframe=False, decode_ok=True) is False
    assert tracker.update(6, keyframe=True, decode_ok=True) is True


def test_out_of_order_frame_is_ignored() -> None:
    tracker = DisplayableTracker()
    assert tracker.update(1, keyframe=True, decode_ok=True) is True
    assert tracker.update(3, keyframe=False, decode_ok=True) is False
    assert tracker.update(2, keyframe=False, decode_ok=True) is False
    assert tracker.last_seq == 3
    # The out-of-order frame did not create a second gap event; the keyframe
    # still ends suppression.
    assert tracker.update(4, keyframe=True, decode_ok=True) is True


def _feed(tracker: DisplayableTracker, seqs, starts=(), failed=(), cnt: int = 3) -> list[int]:
    """Feed frames of a stream without keyframes; return the displayable ones."""
    return [
        seq
        for seq in seqs
        if tracker.update(
            seq,
            keyframe=False,
            decode_ok=seq not in failed,
            recovery_frame_cnt=cnt if seq in starts else None,
        )
    ]


def _refreshing_tracker() -> DisplayableTracker:
    tracker = DisplayableTracker()
    assert tracker.update(1, keyframe=True, decode_ok=True) is True
    return tracker


def test_a_whole_refresh_cycle_after_a_gap_ends_the_wait() -> None:
    tracker = _refreshing_tracker()
    # 3 is lost. The cycle starts at 6 and its count of 3 makes 9 the first
    # complete picture.
    assert _feed(tracker, [2, *range(4, 12)], starts=(6, 10)) == [2, 9, 10, 11]


def test_a_cycle_running_when_the_gap_happens_does_not_count() -> None:
    tracker = _refreshing_tracker()
    # Cycles at 2, 6 and 10; frame 4 is lost inside the first one.
    assert _feed(tracker, [2, 3, *range(5, 12)], starts=(2, 6, 10)) == [2, 3, 9, 10, 11]


def test_a_running_cycle_does_not_count_when_the_next_one_is_far_off() -> None:
    """An interval longer than the sweep leaves frames between two cycles."""
    tracker = _refreshing_tracker()
    assert _feed(tracker, [2, 3, *range(5, 15)], starts=(2, 10)) == [2, 3, 13, 14]


def test_a_second_gap_restarts_the_wait() -> None:
    tracker = _refreshing_tracker()
    # 3 and then 8, inside the cycle that started at 6.
    frames = [2, 4, 5, 6, 7, *range(9, 16)]
    assert _feed(tracker, frames, starts=(6, 10, 14)) == [2, 13, 14, 15]


def test_losing_the_start_or_the_last_frame_of_a_cycle_costs_the_next_one() -> None:
    for lost in (6, 9):
        tracker = _refreshing_tracker()
        frames = [seq for seq in range(2, 16) if seq not in (3, lost)]
        assert _feed(tracker, frames, starts=(6, 10, 14)) == [2, 13, 14, 15], lost


def test_a_cycle_that_starts_on_the_frame_after_the_gap_counts() -> None:
    tracker = _refreshing_tracker()
    assert _feed(tracker, [2, *range(6, 11)], starts=(6,)) == [2, 9, 10]


def test_a_frame_that_does_not_decode_restarts_the_wait() -> None:
    for failed in (6, 7, 9):
        tracker = _refreshing_tracker()
        frames = [2, *range(4, 16)]
        shown = _feed(tracker, frames, starts=(6, 10, 14), failed=(failed,))
        assert shown == [2, 13, 14, 15], failed


def test_a_failed_frame_without_a_gap_hides_what_was_built_on_it() -> None:
    """No keyframe follows to repair the picture, so a whole cycle has to."""
    tracker = _refreshing_tracker()
    shown = _feed(tracker, range(2, 16), starts=(2, 6, 10, 14), failed=(8,))
    assert shown == [2, 3, 4, 5, 6, 7, 13, 14, 15]


def test_a_failed_frame_before_the_first_cycle_waits_for_that_cycle() -> None:
    tracker = _refreshing_tracker()
    shown = _feed(tracker, range(2, 12), starts=(5,), failed=(3,))
    assert shown == [2, 8, 9, 10, 11]


def test_a_failed_frame_hides_the_rest_until_the_next_good_keyframe() -> None:
    tracker = DisplayableTracker()
    assert tracker.update(1, keyframe=True, decode_ok=True) is True
    assert _feed(tracker, range(2, 8), failed=(4,)) == [2, 3]
    assert tracker.update(8, keyframe=True, decode_ok=False) is False
    assert _feed(tracker, [9, 10]) == []
    assert tracker.update(11, keyframe=True, decode_ok=True) is True
    assert _feed(tracker, [12, 13]) == [12, 13]


def test_an_idr_ends_the_wait_in_the_middle_of_a_cycle() -> None:
    tracker = _refreshing_tracker()
    assert _feed(tracker, [3, 4, 5], starts=(4,)) == []
    assert tracker.update(6, keyframe=True, decode_ok=True) is True
    assert _feed(tracker, [7, 8]) == [7, 8]
    # What was left of the old cycle must not end the next wait.
    assert _feed(tracker, [10, 11, 12, 13]) == []


def test_a_stream_joined_without_an_idr_waits_for_a_whole_cycle() -> None:
    tracker = DisplayableTracker()
    assert _feed(tracker, range(40, 50), starts=(42, 46)) == [45, 46, 47, 48, 49]


def test_a_copy_of_a_cycle_start_changes_nothing() -> None:
    tracker = _refreshing_tracker()
    assert _feed(tracker, [3, 4, 5, 4, 6, 7, 8], starts=(4,)) == [7, 8]


def test_a_keyframe_repairs_a_failure_from_before_the_first_cycle() -> None:
    """The cycle that starts later must not bring the old failure back."""
    tracker = DisplayableTracker()
    assert tracker.update(1, keyframe=True, decode_ok=True) is True
    assert tracker.update(2, keyframe=False, decode_ok=False) is False
    assert tracker.update(3, keyframe=True, decode_ok=True) is True
    assert tracker.update(4, keyframe=False, decode_ok=True, recovery_frame_cnt=3) is True


def test_frames_after_a_break_wait_for_a_keyframe_without_a_gap_in_the_numbers() -> None:
    tracker = DisplayableTracker()
    assert tracker.update(1, keyframe=True, decode_ok=True) is True
    assert tracker.update(2, keyframe=False, decode_ok=True, after_break=True) is False
    assert tracker.update(3, keyframe=False, decode_ok=True) is False
    assert tracker.update(4, keyframe=True, decode_ok=True) is True
    assert tracker.update(5, keyframe=True, decode_ok=True, after_break=True) is True


def test_a_break_ends_a_running_refresh_cycle() -> None:
    tracker = _refreshing_tracker()
    assert _feed(tracker, [3, 4, 5], starts=(4,)) == []
    assert tracker.update(6, keyframe=False, decode_ok=True, after_break=True) is False
    assert _feed(tracker, range(7, 12)) == []
