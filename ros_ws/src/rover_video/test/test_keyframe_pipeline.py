"""End-to-end keyframe recovery through the production encoder (decision K48).

Access units are dropped to create a frame-sequence gap. With a request the
encoder forces a keyframe and displayable frames resume within three frame
intervals; without one the receiver waits for the encoder's regular keyframe
interval. This is the integration check for receiver-driven keyframe
requests without a container: it runs the real encoder pipeline and the real
displayability tracker.
"""

from __future__ import annotations

import time

from rover_video.displayable import DisplayableTracker
from rover_video.keyframe import GAP_REASON, KeyframeRequester
from rover_video.pipeline import KEY_INT_MAX, EncoderPipeline

FPS = 15
FRAME_INTERVAL_NS = 1_000_000_000 // FPS
# Drop frames 2-4: the gap is far from the regular keyframe at frame 16, so
# the requested and unrequested runs are easy to tell apart.
DROP_FIRST = 2
DROP_COUNT = 3
WATCH_FRAMES = KEY_INT_MAX + 6
MEDIA_TIMEOUT_S = 30.0
MAX_RECOVERY_NS = 3 * FRAME_INTERVAL_NS


def _recovery(request_keyframe: bool) -> dict[str, int]:
    pipeline = EncoderPipeline("h264", 800)
    tracker = DisplayableTracker()
    requester = KeyframeRequester()
    seq = 0
    gap_seq: int | None = None
    gap_pts: int | None = None
    resume_pts: int | None = None
    pipeline.start()
    try:
        deadline = time.monotonic() + MEDIA_TIMEOUT_S
        while time.monotonic() < deadline and seq < DROP_FIRST + WATCH_FRAMES:
            unit = pipeline.get_au(timeout=0.5)
            if unit is None:
                if pipeline.last_error:
                    raise AssertionError(f"pipeline error: {pipeline.last_error}")
                continue
            seq += 1
            if DROP_FIRST <= seq < DROP_FIRST + DROP_COUNT:
                continue  # lost in transit
            request = requester.on_frame(seq, unit.keyframe, unit.pts_ns)
            if request is not None and request.reason == GAP_REASON:
                assert request.last_good_frame_seq == DROP_FIRST - 1
                gap_seq = seq
                gap_pts = unit.pts_ns
                if request_keyframe:
                    assert pipeline.force_keyframe() is True
            displayable = tracker.update(seq, unit.keyframe, decode_ok=True)
            if gap_seq is not None and resume_pts is None and displayable:
                resume_pts = unit.pts_ns
    finally:
        pipeline.stop()

    assert gap_seq is not None, "the dropped access units did not produce a gap"
    assert gap_pts is not None and resume_pts is not None, "no displayable frame after the gap"
    return {
        "gap_seq": gap_seq,
        "gap_pts": gap_pts,
        "resume_pts": resume_pts,
        "recovery_ns": resume_pts - gap_pts,
    }


def test_requested_keyframe_recovers_within_three_frame_intervals() -> None:
    result = _recovery(request_keyframe=True)
    assert result["recovery_ns"] <= MAX_RECOVERY_NS, result


def test_no_request_waits_for_the_regular_keyframe() -> None:
    """The requested run above is only meaningful if recovery is otherwise slow."""
    result = _recovery(request_keyframe=False)
    assert result["recovery_ns"] > MAX_RECOVERY_NS, result
