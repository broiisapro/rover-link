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
    assert tracker.update(3, keyframe=False, decode_ok=True) is True


def test_keyframe_that_fails_to_decode_does_not_become_displayable() -> None:
    tracker = DisplayableTracker()
    assert tracker.update(1, keyframe=True, decode_ok=True) is True
    assert tracker.update(3, keyframe=False, decode_ok=True) is False
    assert tracker.update(4, keyframe=True, decode_ok=False) is False
    assert tracker.update(5, keyframe=False, decode_ok=True) is True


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
