"""Keyframe request and force-rate-limit tests."""

from __future__ import annotations

import pytest
from rover_video.keyframe import (
    BREAK_REASON,
    ENCODER_MIN_INTERVAL_S,
    GAP_REASON,
    REQUEST_INTERVAL_S,
    RETRY_REASON,
    STARTUP_REASON,
    ForceKeyframeLimiter,
    KeyframeRequester,
)

MS = 1_000_000


def test_first_frame_requests_a_startup_keyframe() -> None:
    requester = KeyframeRequester()
    request = requester.on_frame(7, False, 100 * MS)
    assert request is not None
    assert request.reason == STARTUP_REASON
    assert request.last_good_frame_seq == 0
    assert requester.waiting
    # A keyframe that anchors the stream stops the repeats.
    assert requester.on_frame(8, True, 166 * MS) is None
    assert not requester.waiting
    assert requester.poll(1_000 * MS) is None


def test_startup_request_on_a_keyframe_does_not_keep_waiting() -> None:
    requester = KeyframeRequester()
    assert requester.on_frame(1, True, 0) is not None
    assert not requester.waiting
    assert requester.poll(1_000 * MS) is None


def test_gap_requests_a_keyframe_immediately() -> None:
    requester = KeyframeRequester()
    requester.on_frame(1, True, 0)
    assert requester.on_frame(2, False, 66 * MS) is None
    request = requester.on_frame(5, False, 200 * MS)
    assert request is not None
    assert request.reason == GAP_REASON
    assert request.last_good_frame_seq == 2
    assert request.t_sent_ns == 200 * MS
    assert requester.waiting


def test_no_request_without_a_gap() -> None:
    requester = KeyframeRequester()
    assert requester.on_frame(1, True, 0) is not None, "startup request"
    for seq in range(2, 10):
        assert requester.on_frame(seq, False, seq * 66 * MS) is None
    assert not requester.waiting
    assert requester.poll(10_000 * MS) is None


def test_repeats_every_150ms_until_a_keyframe_arrives() -> None:
    requester = KeyframeRequester()
    requester.on_frame(1, True, 0)
    gap = requester.on_frame(4, False, 100 * MS)
    assert gap is not None and gap.reason == GAP_REASON

    assert requester.poll(240 * MS) is None, "repeated too early"
    retry = requester.poll(250 * MS)
    assert retry is not None and retry.reason == RETRY_REASON
    assert retry.last_good_frame_seq == 1
    assert requester.poll(390 * MS) is None
    assert requester.poll(400 * MS) is not None

    assert requester.on_frame(5, True, 450 * MS) is None
    assert not requester.waiting
    assert requester.poll(700 * MS) is None, "a received keyframe must stop the repeats"


def test_duplicates_and_out_of_order_frames_do_not_trigger_or_clear() -> None:
    requester = KeyframeRequester()
    requester.on_frame(10, True, 0)
    assert requester.on_frame(12, False, 100 * MS) is not None, "gap request"
    assert requester.on_frame(12, False, 150 * MS) is None
    assert requester.on_frame(11, False, 160 * MS) is None
    assert requester.waiting, "an old duplicate must not clear the waiting state"
    retry = requester.poll(260 * MS)
    assert retry is not None and retry.reason == RETRY_REASON
    # A second gap while still waiting asks again immediately.
    request = requester.on_frame(15, False, 300 * MS)
    assert request is not None and request.reason == GAP_REASON


def test_keyframe_in_the_gap_clears_without_a_gap_request() -> None:
    requester = KeyframeRequester()
    requester.on_frame(1, False, 0)  # startup request; waiting
    assert requester.on_frame(4, True, 200 * MS) is None
    assert not requester.waiting


def test_request_interval_must_be_positive() -> None:
    with pytest.raises(ValueError):
        KeyframeRequester(interval_s=0)


def test_force_limit_allows_one_keyframe_per_200ms() -> None:
    limiter = ForceKeyframeLimiter()
    assert limiter.allow(1000 * MS)
    assert not limiter.allow(1150 * MS)
    assert not limiter.allow(1199 * MS)
    assert limiter.allow(1200 * MS)
    assert limiter.forced_count == 2
    assert limiter.rejected_count == 2


def test_rejected_requests_do_not_push_the_window_forward() -> None:
    """A stream of requests faster than the limit must not starve the encoder."""
    limiter = ForceKeyframeLimiter()
    assert limiter.allow(0)
    for t_ms in range(0, 200, 50):
        assert not limiter.allow(t_ms * MS)
    assert limiter.allow(200 * MS), "the 200 ms window must be measured from the last accept"


def test_constants_match_the_issue() -> None:
    assert REQUEST_INTERVAL_S == pytest.approx(0.15)
    assert ENCODER_MIN_INTERVAL_S == pytest.approx(0.2)


def test_a_repeated_request_is_accepted_again_after_the_limit() -> None:
    """A start lost on the way back is asked for again and reaches the encoder."""
    requester = KeyframeRequester()
    limiter = ForceKeyframeLimiter()
    requester.on_frame(1, True, 0)
    sent = [requester.on_frame(3, False, 0)]
    sent += [requester.poll(t_ms * MS) for t_ms in range(50, 1000, 50)]
    accepted = [limiter.allow(request.t_sent_ns) for request in sent if request is not None]
    assert accepted == [True, False, True, False, True, False, True]


def test_a_break_asks_once_and_repeats_until_a_keyframe() -> None:
    requester = KeyframeRequester()
    requester.on_frame(1, True, 0)
    request = requester.on_break(10)
    assert request is not None and request.reason == BREAK_REASON
    assert requester.on_break(20) is None
    assert requester.poll(10 + 150_000_000) is not None
    requester.on_frame(2, True, 200_000_000)
    assert requester.poll(900_000_000) is None
