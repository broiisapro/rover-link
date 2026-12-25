"""Receiver-driven keyframe requests.

A lost access unit makes every following frame non-displayable until the next
keyframe, and the encoder only emits a keyframe every
``key-int-max`` frames. The base-side receiver therefore watches the
``frame_seq`` stream: as soon as it sees a gap it asks the rover for a
keyframe, repeats the request every 150 ms until a keyframe actually arrives,
and the rover forces at most one keyframe per 200 ms.

The first received frame also produces one ``startup`` request: nothing is
displayable before a keyframe and the receiver cannot know when the encoder's
next regular keyframe is due, so asking immediately shortens the time to the
first displayable frame. It also makes the request topic observable from a
healthy stack, which the readiness contract wants from every topic a side
subscribes to.

With intra refresh the encoder answers a request with a refresh cycle instead
of a keyframe. The receiver then asks until a cycle has started and stays quiet
while no further frame is lost. x264 lets a running cycle finish before it
starts a requested one, so repeated requests cannot keep a cycle from
completing, whichever of them the rate limit lets through.

Both halves are pure state machines so the request cadence and the encoder
rate limit are unit-testable without a ROS graph or a GStreamer pipeline.
Times are wall-clock nanoseconds (``time.time_ns()``); both containers share
the VM kernel clock, so the request's ``t_sent_ns`` is comparable on the rover.
"""

from __future__ import annotations

from dataclasses import dataclass

from rover_video.clock import elapsed

# Receiver repeat period while waiting for a keyframe, and the smallest
# spacing the encoder accepts between forced keyframes.
REQUEST_INTERVAL_S = 0.15
ENCODER_MIN_INTERVAL_S = 0.2

STARTUP_REASON = "startup"
GAP_REASON = "gap"
RETRY_REASON = "retry"
BREAK_REASON = "break"


@dataclass(frozen=True)
class KeyframeRequest:
    """One request to send to the rover (fields of ``KeyframeRequest``)."""

    t_sent_ns: int
    last_good_frame_seq: int
    reason: str


class KeyframeRequester:
    """Request a keyframe when the received frame sequence skips.

    ``on_frame`` is fed every received frame and returns a request on the
    first frame and whenever a frame reveals a gap; ``poll`` is called from a
    timer and repeats the request every ``interval_s`` while no keyframe has
    arrived. ``last_good`` is the highest frame number received before the
    current gap, so the rover can log which frame the receiver was still
    happy with.
    """

    def __init__(self, interval_s: float = REQUEST_INTERVAL_S) -> None:
        if interval_s <= 0:
            raise ValueError("interval_s must be positive")
        self._interval_ns = int(interval_s * 1e9)
        self._last_seq: int | None = None
        self._last_good_seq = 0
        self._waiting = False
        self._last_request_ns: int | None = None
        self.request_count = 0

    @property
    def waiting(self) -> bool:
        """True while frames are suppressed and a keyframe has been asked for."""
        return self._waiting

    @property
    def last_seq(self) -> int | None:
        return self._last_seq

    def on_frame(self, frame_seq: int, keyframe: bool, t_ns: int) -> KeyframeRequest | None:
        """Feed one received frame; return a request if one is due.

        ``keyframe`` is also true for the start of a refresh cycle.
        """
        seq = int(frame_seq)
        if self._last_seq is None:
            # First frame of the stream: ask for a keyframe to anchor it.
            self._last_seq = seq
            self._waiting = not keyframe
            self._last_good_seq = seq if keyframe else 0
            return self._request(int(t_ns), STARTUP_REASON)

        if seq <= self._last_seq:
            # Duplicates and out-of-order frames cannot reveal a gap and must
            # not clear the waiting state.
            return None
        gap = seq > self._last_seq + 1
        self._last_seq = seq
        if keyframe:
            self._waiting = False
            self._last_good_seq = seq
            self._last_request_ns = None
            return None
        if gap:
            self._waiting = True
            return self._request(int(t_ns), GAP_REASON)
        if not self._waiting:
            self._last_good_seq = seq
        return None

    def on_break(self, t_ns: int) -> KeyframeRequest | None:
        """Ask for a keyframe although no number is missing, unless one was asked for.

        For a frame that did not decode, and after a decoder or encoder that
        started again.
        """
        if self._waiting:
            return None
        self._waiting = True
        return self._request(int(t_ns), BREAK_REASON)

    def poll(self, t_ns: int) -> KeyframeRequest | None:
        """Repeat the pending request on the interval, or return None."""
        if not self._waiting:
            return None
        if self._last_request_ns is not None and not elapsed(
            t_ns, self._last_request_ns, self._interval_ns
        ):
            return None
        return self._request(int(t_ns), RETRY_REASON)

    def _request(self, t_ns: int, reason: str) -> KeyframeRequest:
        self._last_request_ns = t_ns
        self.request_count += 1
        return KeyframeRequest(
            t_sent_ns=t_ns,
            last_good_frame_seq=self._last_good_seq,
            reason=reason,
        )


class ForceKeyframeLimiter:
    """Allow at most one forced keyframe per ``min_interval_s``.

    A rejected request must not move the last-accepted timestamp: the receiver
    repeats every 150 ms, and if rejected requests counted, the encoder could
    be starved by its own rate limit.
    """

    def __init__(self, min_interval_s: float = ENCODER_MIN_INTERVAL_S) -> None:
        if min_interval_s < 0:
            raise ValueError("min_interval_s must not be negative")
        self._min_interval_ns = int(min_interval_s * 1e9)
        self._last_ns: int | None = None
        self.forced_count = 0
        self.rejected_count = 0

    def allow(self, t_ns: int) -> bool:
        """Record and allow a forced keyframe at ``t_ns``, or reject it."""
        now = int(t_ns)
        if self._last_ns is not None and not elapsed(now, self._last_ns, self._min_interval_ns):
            self.rejected_count += 1
            return False
        self._last_ns = now
        self.forced_count += 1
        return True
