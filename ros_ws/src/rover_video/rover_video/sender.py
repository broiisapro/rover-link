"""Which of the rover's two video streams goes out, and when.

Two encoders run all the time: the full stream, and small pictures for when
the video radio is down. The mode picks the one that is sent; the other one's
frames are thrown away, so a switch never waits for an encoder to start.

Each stream numbers the frames it sends. Frames that were never sent take no
number, because the receiver reads a missing number as a loss. The full stream
comes back with a keyframe: frames before one could not be displayed anyway.
With intra refresh there is none to come, so it comes back at the start of a
refresh cycle and leaves out one number. The first frames of the cycle still
refer to pictures that were never sent, and the gap makes the base wait until
the cycle is complete. The base also reports the number left out as one lost
frame.

No ROS or GStreamer here; the encoder node passes in the encoders and the
function that publishes a frame.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
from typing import Any

from rover_video.clock import elapsed
from rover_video.duplicate import DuplicateCopy, FrameDuplicator
from rover_video.nal import recovery_frame_cnt

FULL = "full"
THUMBNAIL = "thumbnail"
MODES = (FULL, THUMBNAIL)

# The control radio carries 250 kbit/s and commands come first, so thumbnails
# may never use more than this, whatever their encoder produces.
THUMBNAIL_MAX_KBPS = 60
RATE_WINDOW_NS = 1_000_000_000
RESTART_INTERVAL_NS = 1_000_000_000


class ByteRateLimit:
    """At most ``max_kbps`` of payload in any one-second window."""

    def __init__(self, max_kbps: int) -> None:
        self._max_bytes = max_kbps * 1000 // 8
        self._sent: deque[tuple[int, int]] = deque()

    def allow(self, nbytes: int, now_ns: int) -> bool:
        while self._sent and elapsed(now_ns, self._sent[0][0], RATE_WINDOW_NS):
            self._sent.popleft()
        if sum(size for _, size in self._sent) + nbytes > self._max_bytes:
            return False
        self._sent.append((now_ns, nbytes))
        return True


class PipelineRestarter:
    """Starts an encoder again that stopped with an error, at most once a second.

    The new one starts with a keyframe, and its frames continue the numbers of
    the old one. An encoder that can't even start raises its error, which ends
    the node: better than a rover that seems to run and sends no video.
    """

    def __init__(self, pipeline: Any, log_warning: Callable[[str], None]) -> None:
        self._pipeline = pipeline
        self._log_warning = log_warning
        self._restarted_ns: int | None = None

    def poll(self, now_ns: int) -> None:
        error = self._pipeline.last_error
        if error is None:
            return
        if self._restarted_ns is not None and not elapsed(
            now_ns, self._restarted_ns, RESTART_INTERVAL_NS
        ):
            return
        self._restarted_ns = now_ns
        self._log_warning(f"encoder stopped, starting it again: {error}")
        self._pipeline.stop()
        self._pipeline.start()


class VideoSender:
    """Drains both encoders and sends the stream the mode asks for.

    ``send(stream, unit, frame_seq, codec, bitrate_kbps)`` publishes one frame
    and returns its send time.
    """

    def __init__(
        self,
        full: Any,
        thumbnails: Any,
        duplicator: FrameDuplicator,
        send: Callable[[str, Any, int, str, int], int],
    ) -> None:
        self._full = full
        self._thumbnails = thumbnails
        self._duplicator = duplicator
        self._send = send
        self._mode = FULL
        self._waiting_for_keyframe = False
        self._full_seq = 0
        self._thumbnail_seq = 0
        self._thumbnail_limit = ByteRateLimit(THUMBNAIL_MAX_KBPS)

    def set_mode(self, mode: str) -> bool:
        """Switch streams; return False when ``mode`` is already the current one."""
        if mode not in MODES:
            raise ValueError(f"unknown video mode {mode!r} (expected one of {MODES})")
        if mode == self._mode:
            return False
        self._mode = mode
        if mode == THUMBNAIL:
            self._duplicator.clear()
        else:
            # Not through the request limiter: this happens once per switch.
            self._waiting_for_keyframe = True
            self._full.force_keyframe()
        return True

    def drain(self, now_ns: int) -> None:
        """Send what is due and throw away the stream that is not wanted."""
        full_units = self._full.drain()
        thumbnail_units = self._thumbnails.drain()
        if self._mode == THUMBNAIL:
            for unit in thumbnail_units:
                self._send_thumbnail(unit, now_ns)
            return
        self._send_copies(self._duplicator.due(now_ns))
        for unit in full_units:
            self._send_full(unit)

    def _send_copies(self, copies: list[DuplicateCopy]) -> None:
        for copy in copies:
            self._send(FULL, copy.unit, copy.frame_seq, copy.codec, copy.bitrate_kbps)

    def _send_full(self, unit: Any) -> None:
        codec, bitrate_kbps = self._full.codec, self._full.bitrate_kbps
        if self._waiting_for_keyframe:
            if not unit.keyframe:
                if recovery_frame_cnt(codec, unit.data) is None:
                    return
                self._full_seq += 1
            self._waiting_for_keyframe = False
        self._send_copies(self._duplicator.overtaken())
        self._full_seq += 1
        t_sent_ns = self._send(FULL, unit, self._full_seq, codec, bitrate_kbps)
        if self._duplicator.should_duplicate(bitrate_kbps):
            self._duplicator.schedule(
                DuplicateCopy(unit, self._full_seq, codec, bitrate_kbps), t_sent_ns
            )

    def _send_thumbnail(self, unit: Any, now_ns: int) -> None:
        if not self._thumbnail_limit.allow(len(unit.data), now_ns):
            return
        self._thumbnail_seq += 1
        self._send(
            THUMBNAIL,
            unit,
            self._thumbnail_seq,
            self._thumbnails.codec,
            self._thumbnails.bitrate_kbps,
        )
