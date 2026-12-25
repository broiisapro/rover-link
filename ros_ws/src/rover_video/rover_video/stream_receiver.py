"""The receive path of one video stream, without ROS or GStreamer.

:class:`StreamReceiver` owns everything whose state belongs to a single
stream: duplicate filtering, the decoder and the frames waiting for it, the
displayability and stall accounting, the report statistics and the keyframe
requests. The node feeds it messages and timer ticks and publishes what it
returns, so the whole path can be tested with recorded frames and a stand-in
decoder.

``decode_ok`` is decided per access unit: a decoded buffer was produced for it
and the decoder's bus reported no warning or error since the previous decoded
frame. A frame can also arrive as shards (:meth:`StreamReceiver.on_shard`); only
whole frames go to the decoder. An access unit that never produces a buffer is reported as failed as
soon as a later frame decodes, or after a one-second pending timeout.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

from rover_video.clock import elapsed, was_set_back
from rover_video.keyframe import KeyframeRequest, KeyframeRequester
from rover_video.nal import CODECS, is_keyframe, recovery_frame_cnt
from rover_video.receiver import (
    DuplicateFilter,
    ReceiverCore,
    ReceiverReportValues,
    ReceiverStats,
)
from rover_video.shards import ShardAssembler, ShardedFrame, ShardLoss, is_possible
from rover_video.stall import StallStats

PENDING_TIMEOUT_NS = 1_000_000_000
# The decoder may hold a picture back until the next one comes. Thumbnails are
# half a second apart, and more when some are lost or held back for their rate.
THUMBNAIL_TIMEOUT_NS = 10_000_000_000
# Thumbnails that arrived this recently mean the full stream is paused.
PAUSE_WINDOW_NS = 2_000_000_000
# How long to wait before a decoder that broke or did not start is replaced.
DECODER_RETRY_NS = 1_000_000_000


@dataclass(frozen=True)
class _Pending:
    frame_seq: int
    keyframe: bool
    t_recv_ns: int
    recovery_frame_cnt: int | None
    shards: ShardedFrame | None
    after_break: bool


class StreamReceiver:
    """Turns received frames into ``video_rx`` records and statistics.

    ``make_decoder(codec)`` returns a started decoder, or None when it cannot
    be started. ``write_record`` takes one ``video_rx.jsonl`` record and
    ``send_request`` one keyframe request; without it the stream asks for none,
    which suits thumbnails, where every picture is a keyframe. ``stream`` is the
    name written into every record. A frame that the decoder does not return
    within ``pending_timeout_ns`` has failed. A decoder whose ``push`` raises, or
    that says it ``failed``, is replaced, and the next frames wait for a keyframe.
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
        pending_timeout_ns: int = PENDING_TIMEOUT_NS,
    ) -> None:
        self._make_decoder = make_decoder
        self._write_record = write_record
        self._send_request = send_request
        self._log_info = log_info
        self._log_warning = log_warning
        self._pending_timeout_ns = pending_timeout_ns

        self._core = ReceiverCore(stream=stream)
        self._stats = ReceiverStats()
        self._requester = KeyframeRequester()
        self._dedupe = DuplicateFilter()
        self._duplicate_logged = False
        self._decoder: Any | None = None
        self._decoder_message_count = 0
        self._decoder_lost_ns: int | None = None
        self.unknown_codec_count = 0
        # The newest frame that a decoder can start from.
        self._last_answer_seq = 0
        self._pending: dict[int, _Pending] = {}
        self._next_index = 0
        self._assembler = ShardAssembler()
        self._shard_loss = ShardLoss()
        self._unwritten: deque[tuple[dict, ShardedFrame | None]] = deque()
        # The newest cleanly decoded picture, for the dashboard.
        self.latest_picture: Any | None = None
        self.last_recv_ns: int | None = None

    def on_frame(self, msg: Any, t_recv_ns: int) -> None:
        """Account for one received ``VideoFrame`` and queue it for decoding."""
        data = bytes(msg.data)
        codec = str(msg.codec) or "h264"
        if not self._is_known(codec):
            self._stats.note_bytes(int(t_recv_ns), len(data))
            return
        self._shard_loss.clear()
        self._receive(
            int(msg.frame_seq), codec, data, t_recv_ns, len(data), t_sent_ns=int(msg.t_sent_ns)
        )

    def on_shard(self, msg: Any, t_recv_ns: int) -> None:
        """Account for one received ``VideoShard`` and take the frames it completes."""
        self._stats.note_bytes(int(t_recv_ns), len(msg.data))
        if not is_possible(msg) or not self._is_known(str(msg.codec)):
            return
        self._shard_loss.note(msg, int(t_recv_ns))
        for frame in self._assembler.on_shard(msg, int(t_recv_ns)):
            self._receive_rebuilt(frame, t_recv_ns)

    def _is_known(self, codec: str) -> bool:
        """Whether this codec can be read; anyone can publish on the topic."""
        if codec in CODECS:
            return True
        self.unknown_codec_count += 1
        if self.unknown_codec_count == 1:
            self._log_warning(f"dropping video with unknown codec {codec!r}")
        return False

    def _receive_rebuilt(self, frame: ShardedFrame, t_recv_ns: int) -> None:
        # Its bytes were counted shard by shard.
        self._receive(
            frame.frame_seq,
            frame.codec,
            frame.data,
            t_recv_ns,
            0,
            t_sent_ns=frame.t_sent_ns,
            shards=frame,
        )

    def _receive(
        self,
        frame_seq: int,
        codec: str,
        data: bytes,
        t_recv_ns: int,
        nbytes: int,
        *,
        t_sent_ns: int,
        shards: ShardedFrame | None = None,
    ) -> None:
        self.last_recv_ns = int(t_recv_ns)
        keyframe = is_keyframe(codec, data)
        recovery = recovery_frame_cnt(codec, data)
        if self._dedupe.is_restart(frame_seq, t_sent_ns):
            self._restart(frame_seq, t_recv_ns if shards is None else shards.first_ns)
        after_break = self._dedupe.is_after_break(frame_seq, t_sent_ns)
        self._stats.note_frame(frame_seq, t_recv_ns, nbytes)
        # The start of a refresh cycle answers a request just like a keyframe.
        answer = keyframe or recovery is not None
        self._request(self._requester.on_frame(frame_seq, answer, t_recv_ns))

        # The second copy of a frame is dropped before decoding (the keyframe
        # requester already ignores it and keeps its gap state).
        if not self._dedupe.is_new(frame_seq, t_sent_ns):
            if not self._duplicate_logged:
                self._duplicate_logged = True
                self._log_info(f"duplicate video frame_seq={frame_seq}; ignoring the copy")
            return

        if answer:
            self._last_answer_seq = frame_seq
        # A new decoder has none of the pictures that this frame may build on.
        after_break |= self._decoder is None or self._decoder.codec != codec
        pending = _Pending(frame_seq, keyframe, int(t_recv_ns), recovery, shards, after_break)
        if not self._ensure_decoder(codec, int(t_recv_ns)):
            self._complete(pending, decode_ok=False, t_decoded_ns=None)
            return
        if after_break and not answer:
            self._request(self._requester.on_break(int(t_recv_ns)))
        index = self._next_index
        self._next_index += 1
        self._pending[index] = pending
        try:
            self._decoder.push(data, index, keyframe)
        except RuntimeError as exc:
            self._replace_decoder(int(t_recv_ns), str(exc))

    def drain(self, now_ns: int) -> None:
        """Complete decoded frames and give up on the ones that timed out."""
        for frame in self._assembler.poll(now_ns):
            self._receive_rebuilt(frame, now_ns)
        if self._decoder is not None:
            for picture in self._decoder.drain():
                self._complete_until(picture)
            if self._decoder.failed:
                self._replace_decoder(now_ns, "error on its bus")
        self._fail_pending(lambda _, p: p.t_recv_ns + self._pending_timeout_ns < now_ns)
        self._write_settled(now_ns)

    def poll_keyframe_request(self, now_ns: int, paused: bool = False) -> None:
        """Repeat an open request, unless the stream is paused: it resumes with a keyframe."""
        if not paused:
            self._request(self._requester.poll(now_ns))

    def stall_stats(self, now_ns: int) -> StallStats:
        return self._core.stats(now_ns)

    def report(self, now_ns: int, paused: bool = False) -> ReceiverReportValues:
        return self._stats.report(now_ns, paused)

    def packet_loss_pct(self, now_ns: int, paused: bool = False) -> float:
        """Loss before error correction repairs any; NaN when it is not known."""
        return self._shard_loss.percent(now_ns, paused)

    def stop(self) -> None:
        self._stop_decoder()
        self._write_settled(None)

    def _stop_decoder(self) -> None:
        if self._decoder is not None:
            self._decoder.stop()
            self._decoder = None

    def _replace_decoder(self, now_ns: int, reason: str) -> None:
        """Give up a broken decoder; :meth:`_ensure_decoder` makes the next one."""
        self._log_warning(f"decoder failed, starting a new one: {reason}")
        self._stop_decoder()
        self._decoder_lost_ns = now_ns
        self._fail_pending(lambda _index, _pending: True)

    def _restart(self, frame_seq: int, since_ns: int) -> None:
        """Forget the old frame numbers, or every new frame looks like a copy."""
        self._log_info(
            f"frame numbers went back from {self._dedupe.highest} to {frame_seq}: encoder restarted"
        )
        self._fail_pending(lambda _index, _pending: True)
        self._core.restart()
        self._stats.restart(since_ns)
        self._requester = KeyframeRequester()
        self._dedupe = DuplicateFilter()
        self._last_answer_seq = 0

    def _request(self, request: KeyframeRequest | None) -> None:
        if request is not None and self._send_request is not None:
            self._send_request(request)

    def _ensure_decoder(self, codec: str, now_ns: int) -> bool:
        if self._decoder is not None and self._decoder.codec == codec:
            return True
        if self._decoder is not None:
            self._log_info(f"codec changed to {codec}; rebuilding the decoder")
            self._stop_decoder()
            self._fail_pending(lambda _index, _pending: True)
        elif self._decoder_lost_ns is not None and not elapsed(
            now_ns, self._decoder_lost_ns, DECODER_RETRY_NS
        ):
            return False
        # A new decoder counts its bus messages from zero.
        self._decoder_message_count = 0
        self._decoder = self._make_decoder(codec)
        self._decoder_lost_ns = now_ns if self._decoder is None else None
        return self._decoder is not None

    def _complete_until(self, picture: Any) -> None:
        failed = [p.frame_seq for i, p in self._pending.items() if i < picture.pts_index]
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
        else:
            failed.append(pending.frame_seq)
        # What follows a failed frame is hidden, unless a keyframe came since.
        if failed and max(failed) >= self._last_answer_seq:
            self._request(self._requester.on_break(self.last_recv_ns))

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
            pending.after_break,
        )
        self._unwritten.append((record.to_json(), pending.shards))
        if pending.shards is None and len(self._unwritten) == 1:
            self._write_settled(None)

    def _write_settled(self, now_ns: int | None) -> None:
        """Write the records whose shard count is final, or all without a time.

        A frame is decoded as soon as it can be rebuilt. The count of its
        shards is only known a little later, so its record waits.
        """
        while self._unwritten:
            record, shards = self._unwritten[0]
            if shards is not None:
                if now_ns is not None and not shards.settled(now_ns):
                    return
                record |= {"fec_k": shards.k, "fec_m": shards.m, "shards_rx": shards.shards_rx}
            self._write_record(record)
            self._unwritten.popleft()


def is_paused(full: StreamReceiver, thumbnails: StreamReceiver, now_ns: int) -> bool:
    """Whether the rover sends thumbnails instead of the full stream just now."""
    newest, full_ns = thumbnails.last_recv_ns, full.last_recv_ns
    if newest is None or now_ns - newest > PAUSE_WINDOW_NS or was_set_back(now_ns, newest):
        return False
    return full_ns is None or newest > full_ns or was_set_back(now_ns, full_ns)


def newest_picture(*receivers: StreamReceiver) -> Any | None:
    """The most recently decoded picture of any stream, or None."""
    pictures = [r.latest_picture for r in receivers if r.latest_picture is not None]
    return max(pictures, key=lambda picture: picture.t_decoded_ns, default=None)
