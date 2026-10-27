"""Base-side video receiver node.

Subscribes to ``/rl/video/frames``, decodes each access unit with an
in-process GStreamer pipeline (``appsrc ! h264parser | h265parse ! avdec_* !
videoconvert ! videoscale ! appsink``), appends one ``video_rx.jsonl`` record
per received frame, publishes ``VideoStats`` on ``/rl/video/stats`` and
``ReceiverReport`` on ``/rl/video/receiver_report`` every 500 ms, and hands
160x120 RGB thumbnails to the dashboard on ``/rl/video/thumb`` at up to 5 Hz.

It also watches the frame sequence: on the first received frame and whenever
the sequence skips it publishes ``KeyframeRequest`` on
``/rl/video/keyframe_request`` and repeats every 150 ms until a keyframe
arrives, so displayable frames resume without waiting for the encoder's
regular keyframe interval (decision K48). Each request is also logged as
``keyframe_request_sent reason=<reason> last_good_frame_seq=<n>``: the base
side has no JSONL stream for it (the stream schemas are frozen), so the node
log is where the base-side half of the exchange can be counted.

A second copy of a frame (encoder duplication, decision K53) is counted in
the receiver report's byte rate but dropped before decoding and logged once,
so it never becomes a ``video_rx`` record or a displayable frame.

Decoding and the displayability/stall logic live in :mod:`rover_video.decoder`
and :mod:`rover_video.receiver`; this node wires them to ROS.

``decode_ok`` is decided per access unit: a decoded buffer was produced for it
and the decoder's bus reported no warning or error since the previous decoded
frame. An access unit that never produces a buffer is reported as failed as
soon as a later frame decodes, or after a one-second pending timeout.
"""

from __future__ import annotations

import os
from dataclasses import dataclass

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from rover_link_common.classes import TopicClass
from rover_link_common.events import EventWriter, now_ns, stream_path
from rover_link_common.lifecycle import try_shutdown
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import KeyframeRequest, ReceiverReport, VideoFrame, VideoStats
from sensor_msgs.msg import Image

from rover_video.decoder import DecodedFrame, DecoderError, VideoDecoder
from rover_video.keyframe import KeyframeRequester
from rover_video.receiver import DuplicateFilter, ReceiverCore, ReceiverStats

FRAMES_TOPIC = "/rl/video/frames"
STATS_TOPIC = "/rl/video/stats"
REPORT_TOPIC = "/rl/video/receiver_report"
THUMB_TOPIC = "/rl/video/thumb"
KEYFRAME_REQUEST_TOPIC = "/rl/video/keyframe_request"

DRAIN_PERIOD_S = 1.0 / 60.0
STATS_PERIOD_S = 0.5
THUMB_PERIOD_S = 0.2
# The repeat cadence is 150 ms; polling at 50 ms keeps the retry request
# close to that without a timer per pending request.
KEYFRAME_POLL_PERIOD_S = 0.05
PENDING_TIMEOUT_NS = 1_000_000_000


@dataclass
class _Pending:
    frame_seq: int
    keyframe: bool
    t_recv_ns: int


class VideoReceiverNode(Node):
    def __init__(self) -> None:
        super().__init__("video_receiver_node")

        profile = os.environ.get("RL_PROFILE", "")
        if not profile:
            self.get_logger().error("RL_PROFILE is not set")
            raise SystemExit(2)

        try:
            self._writer = EventWriter(stream_path("video_rx"))
        except RuntimeError as exc:
            self.get_logger().error(str(exc))
            raise SystemExit(2) from None

        self._frames_subscription = self.create_subscription(
            VideoFrame,
            FRAMES_TOPIC,
            self._on_frame,
            profile_for(TopicClass.VIDEO, profile, FRAMES_TOPIC),
        )
        self._stats_publisher = self.create_publisher(
            VideoStats, STATS_TOPIC, profile_for(TopicClass.LINK, profile, STATS_TOPIC)
        )
        self._report_publisher = self.create_publisher(
            ReceiverReport,
            REPORT_TOPIC,
            profile_for(TopicClass.LINK, profile, REPORT_TOPIC),
        )
        self._thumb_publisher = self.create_publisher(
            Image, THUMB_TOPIC, profile_for(TopicClass.LINK, profile, THUMB_TOPIC)
        )
        self._keyframe_request_publisher = self.create_publisher(
            KeyframeRequest,
            KEYFRAME_REQUEST_TOPIC,
            profile_for(TopicClass.LINK, profile, KEYFRAME_REQUEST_TOPIC),
        )

        self._core = ReceiverCore()
        self._stats = ReceiverStats()
        self._keyframe_requester = KeyframeRequester()
        self._dedupe = DuplicateFilter()
        self._duplicate_logged = False
        self._decoder: VideoDecoder | None = None
        self._pending: dict[int, _Pending] = {}
        self._next_index = 0
        self._last_decoder_message_count = 0
        self._latest_thumb: DecodedFrame | None = None
        self._published_thumb_index: int | None = None

        self._drain_timer = self.create_timer(DRAIN_PERIOD_S, self._drain)
        self._stats_timer = self.create_timer(STATS_PERIOD_S, self._publish_stats)
        self._thumb_timer = self.create_timer(THUMB_PERIOD_S, self._publish_thumb)
        self._keyframe_timer = self.create_timer(
            KEYFRAME_POLL_PERIOD_S, self._poll_keyframe_request
        )
        self.get_logger().info("video receiver started")

    # -- receive path -------------------------------------------------------

    def _on_frame(self, msg: VideoFrame) -> None:
        t_recv_ns = now_ns()
        frame_seq = int(msg.frame_seq)
        keyframe = bool(msg.keyframe)
        self._stats.note_frame(frame_seq, t_recv_ns, len(msg.data))
        request = self._keyframe_requester.on_frame(frame_seq, keyframe, t_recv_ns)
        if request is not None:
            self._publish_keyframe_request(
                int(request.t_sent_ns), int(request.last_good_frame_seq), request.reason
            )

        # Decision K53: the second copy of a frame is dropped before decoding
        # (the keyframe requester already ignores it and keeps its gap state).
        if not self._dedupe.is_new(frame_seq):
            if not self._duplicate_logged:
                self._duplicate_logged = True
                self.get_logger().info(f"duplicate video frame_seq={frame_seq}; ignoring the copy")
            return

        codec = str(msg.codec) or "h264"
        if not self._ensure_decoder(codec):
            self._complete(
                _Pending(frame_seq, keyframe, t_recv_ns), decode_ok=False, t_decoded_ns=None
            )
            return

        index = self._next_index
        self._next_index += 1
        self._pending[index] = _Pending(frame_seq, keyframe, t_recv_ns)
        try:
            self._decoder.push(msg.data, index, keyframe)
        except DecoderError as exc:
            self.get_logger().warning(f"decoder push failed: {exc}")

    def _ensure_decoder(self, codec: str) -> bool:
        if self._decoder is not None and self._decoder.codec == codec:
            return True
        if self._decoder is not None:
            self.get_logger().info(f"codec changed to {codec}; rebuilding the decoder")
            self._decoder.stop()
            self._decoder = None
            self._flush_pending()
        try:
            self._decoder = VideoDecoder(codec, on_warning=self._on_decoder_warning)
            self._decoder.start()
        except DecoderError as exc:
            self.get_logger().error(f"could not start the {codec} decoder: {exc}")
            self._decoder = None
            return False
        self.get_logger().info(f"decoder started: codec={codec}")
        return True

    def _drain(self) -> None:
        if self._decoder is not None:
            for frame in self._decoder.drain():
                self._complete_until(frame.pts_index, frame)
        self._expire_pending(now_ns())

    def _complete_until(self, index: int, frame: DecodedFrame) -> None:
        for key in sorted(key for key in self._pending if key < index):
            self._complete(self._pending.pop(key), decode_ok=False, t_decoded_ns=None)
        pending = self._pending.pop(index, None)
        if pending is None:
            # Already reported as failed by the pending timeout.
            return
        clean = frame.message_count == self._last_decoder_message_count
        self._last_decoder_message_count = frame.message_count
        self._complete(
            pending,
            decode_ok=clean,
            t_decoded_ns=frame.t_decoded_ns,
        )
        if clean:
            self._latest_thumb = frame

    def _expire_pending(self, now: int) -> None:
        expired = sorted(
            key
            for key, pending in self._pending.items()
            if pending.t_recv_ns + PENDING_TIMEOUT_NS < now
        )
        for key in expired:
            self._complete(self._pending.pop(key), decode_ok=False, t_decoded_ns=None)

    def _flush_pending(self) -> None:
        for key in sorted(self._pending):
            self._complete(self._pending.pop(key), decode_ok=False, t_decoded_ns=None)

    def _complete(self, pending: _Pending, decode_ok: bool, t_decoded_ns: int | None) -> None:
        record = self._core.on_completed(
            pending.frame_seq,
            pending.t_recv_ns,
            pending.keyframe,
            decode_ok,
            t_decoded_ns,
        )
        self._writer.write(record.to_json())

    # -- keyframe requests --------------------------------------------------

    def _poll_keyframe_request(self) -> None:
        request = self._keyframe_requester.poll(now_ns())
        if request is None:
            return
        self._publish_keyframe_request(
            int(request.t_sent_ns), int(request.last_good_frame_seq), request.reason
        )

    def _publish_keyframe_request(
        self, t_sent_ns: int, last_good_frame_seq: int, reason: str
    ) -> None:
        msg = KeyframeRequest()
        msg.t_sent_ns = int(t_sent_ns)
        msg.last_good_frame_seq = int(last_good_frame_seq)
        msg.reason = str(reason)
        self._keyframe_request_publisher.publish(msg)
        self.get_logger().info(
            f"keyframe_request_sent reason={reason} last_good_frame_seq={last_good_frame_seq}"
        )

    # -- publishers ---------------------------------------------------------

    def _publish_stats(self) -> None:
        now = now_ns()
        stall = self._core.stats(now)
        stats = VideoStats()
        stats.t_ns = now
        stats.fps_displayable = float(stall.fps_displayable)
        stats.stall_active = bool(stall.stall_active)
        stats.stall_pct_10s = float(stall.stall_pct_10s)
        self._stats_publisher.publish(stats)

        values = self._stats.report(now)
        report = ReceiverReport()
        report.t_sent_ns = now
        report.window_s = float(values.window_s)
        report.video_rx_kbps = float(values.video_rx_kbps)
        report.total_rx_kbps = float(values.total_rx_kbps)
        report.frame_loss_pct = float(values.frame_loss_pct)
        report.max_gap_ms = float(values.max_gap_ms)
        self._report_publisher.publish(report)

    def _publish_thumb(self) -> None:
        frame = self._latest_thumb
        if frame is None or frame.pts_index == self._published_thumb_index:
            return
        self._published_thumb_index = frame.pts_index
        msg = Image()
        msg.header.stamp = Time(nanoseconds=frame.t_decoded_ns).to_msg()
        msg.header.frame_id = "camera"
        msg.height = frame.height
        msg.width = frame.width
        msg.encoding = "rgb8"
        msg.is_bigendian = False
        msg.step = frame.width * 3
        msg.data = frame.data
        self._thumb_publisher.publish(msg)

    def _on_decoder_warning(self, message: str) -> None:
        self.get_logger().warning(message)

    def shutdown(self) -> None:
        if self._decoder is not None:
            self._decoder.stop()
            self._decoder = None
        self._writer.close()


def main() -> None:
    rclpy.init()
    node = VideoReceiverNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        try_shutdown()


if __name__ == "__main__":
    main()
