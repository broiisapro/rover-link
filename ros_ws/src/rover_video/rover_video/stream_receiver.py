"""The receive path of one video stream, without ROS or GStreamer.

:class:`StreamReceiver` owns everything whose state belongs to a single
stream: duplicate filtering, the decoder and the frames waiting for it, the
displayability and stall accounting, the report statistics and the keyframe
requests. The node feeds it messages and timer ticks and publishes what it
returns, so the whole path can be tested with recorded frames and a stand-in
decoder.

``decode_ok`` is decided per access unit: a decoded buffer was produced for it
and the decoder's bus reported no warning or error since the previous decoded
frame. An access unit that never produces a buffer is reported as failed as
soon as a later frame decodes, or after a one-second pending timeout.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

from rover_video.keyframe import KeyframeRequest, KeyframeRequester
from rover_video.nal import is_keyframe, recovery_frame_cnt
from rover_video.receiver import (
    DuplicateFilter,
    ReceiverCore,
    ReceiverReportValues,
    ReceiverStats,
)
from rover_video.stall import StallStats

PENDING_TIMEOUT_NS = 1_000_000_000


@dataclass(frozen=True)
class _Pending:
    frame_seq: int
    keyframe: bool
    t_recv_ns: int
    recovery_frame_cnt: int | None


class StreamReceiver:
    """Turns received frames into ``video_rx`` records and statistics.

    ``make_decoder(codec)`` returns a started decoder, or None when it cannot
    be started. ``write_record`` takes one ``video_rx.jsonl`` record and
    ``send_request`` one keyframe request; without it the stream asks for none,
    which suits thumbnails, where every picture is a keyframe. ``stream`` is the
    name written into every record.
    """

    def __init__(
        self,
        *,
        make_decoder: Callable[[str], Any | None],
        write_record: Callable[[dict], None],
        send_request: Callable[[KeyframeRequest], None] | None,
        log_info: Callable[[str], None],
        log_warning: Callable[[str], None],
        stream: str = "full",
    ) -> None:
        self._make_decoder = make_decoder
        self._write_record = write_record
        self._send_request = send_request
        self._log_info = log_info
        self._log_warning = log_warning

        self._core = ReceiverCore(stream=stream)
        self._stats = ReceiverStats()
        self._requester = KeyframeRequester()
        self._dedupe = DuplicateFilter()
        self._duplicate_logged = False
        self._decoder: Any | None = None
        self._decoder_message_count = 0
        self._pending: dict[int, _Pending] = {}
        self._next_index = 0
        # The newest cleanly decoded picture, for the dashboard.
        self.latest_picture: Any | None = None

    def on_frame(self, msg: Any, t_recv_ns: int) -> None:
        """Account for one received ``VideoFrame`` and queue it for decoding."""
        frame_seq = int(msg.frame_seq)
        codec = str(msg.codec) or "h264"
        data = bytes(msg.data)
        keyframe = is_keyframe(codec, data)
        recovery = recovery_frame_cnt(codec, data)
        if self._dedupe.is_restart(frame_seq):
            self._restart(frame_seq)
        self._stats.note_frame(frame_seq, t_recv_ns, len(data))
        # The start of a refresh cycle answers a request just like a keyframe.
        answer = keyframe or recovery is not None
        self._request(self._requester.on_frame(frame_seq, answer, t_recv_ns))

        # The second copy of a frame is dropped before decoding (the keyframe
        # requester already ignores it and keeps its gap state).
        if not self._dedupe.is_new(frame_seq):
            if not self._duplicate_logged:
                self._duplicate_logged = True
                self._log_info(f"duplicate video frame_seq={frame_seq}; ignoring the copy")
            return

        pending = _Pending(frame_seq, keyframe, int(t_recv_ns), recovery)
        if not self._ensure_decoder(codec):
            self._complete(pending, decode_ok=False, t_decoded_ns=None)
            return
        index = self._next_index
        self._next_index += 1
        self._pending[index] = pending
        try:
            self._decoder.push(data, index, keyframe)
        except RuntimeError as exc:
            self._log_warning(f"decoder push failed: {exc}")

    def drain(self, now_ns: int) -> None:
        """Complete decoded frames and give up on the ones that timed out."""
        if self._decoder is not None:
            for picture in self._decoder.drain():
                self._complete_until(picture)
        self._fail_pending(lambda _, p: p.t_recv_ns + PENDING_TIMEOUT_NS < now_ns)

    def poll_keyframe_request(self, now_ns: int) -> None:
        self._request(self._requester.poll(now_ns))

    def stall_stats(self, now_ns: int) -> StallStats:
        return self._core.stats(now_ns)

    def report(self, now_ns: int) -> ReceiverReportValues:
        return self._stats.report(now_ns)

    def stop(self) -> None:
        if self._decoder is not None:
            self._decoder.stop()
            self._decoder = None

    def _restart(self, frame_seq: int) -> None:
        """Forget the old frame numbers, or every new frame looks like a copy."""
        self._log_info(
            f"frame numbers went back from {self._dedupe.highest} to {frame_seq}: encoder restarted"
        )
        self._fail_pending(lambda _index, _pending: True)
        self._core.restart()
        self._stats = ReceiverStats()
        self._requester = KeyframeRequester()
        self._dedupe = DuplicateFilter()

    def _request(self, request: KeyframeRequest | None) -> None:
        if request is not None and self._send_request is not None:
            self._send_request(request)

    def _ensure_decoder(self, codec: str) -> bool:
        if self._decoder is not None and self._decoder.codec == codec:
            return True
        if self._decoder is not None:
            self._log_info(f"codec changed to {codec}; rebuilding the decoder")
            self.stop()
            self._fail_pending(lambda _index, _pending: True)
        # A new decoder counts its bus messages from zero.
        self._decoder_message_count = 0
        self._decoder = self._make_decoder(codec)
        return self._decoder is not None

    def _complete_until(self, picture: Any) -> None:
        self._fail_pending(lambda index, _: index < picture.pts_index)
        pending = self._pending.pop(picture.pts_index, None)
        if pending is None:
            # Already reported as failed by the pending timeout.
            return
        clean = picture.message_count == self._decoder_message_count
        self._decoder_message_count = picture.message_count
        self._complete(pending, decode_ok=clean, t_decoded_ns=picture.t_decoded_ns)
        if clean:
            self.latest_picture = picture

    def _fail_pending(self, matches: Callable[[int, _Pending], bool]) -> None:
        for index in sorted(i for i, p in self._pending.items() if matches(i, p)):
            self._complete(self._pending.pop(index), decode_ok=False, t_decoded_ns=None)

    def _complete(self, pending: _Pending, decode_ok: bool, t_decoded_ns: int | None) -> None:
        record = self._core.on_completed(
            pending.frame_seq,
            pending.t_recv_ns,
            pending.keyframe,
            decode_ok,
            t_decoded_ns,
            pending.recovery_frame_cnt,
        )
        self._write_record(record.to_json())


def newest_picture(*receivers: StreamReceiver) -> Any | None:
    """The most recently decoded picture of any stream, or None."""
    pictures = [r.latest_picture for r in receivers if r.latest_picture is not None]
    return max(pictures, key=lambda picture: picture.t_decoded_ns, default=None)
