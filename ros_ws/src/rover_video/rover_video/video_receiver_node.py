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
regular keyframe interval. Each request is also logged as
``keyframe_request_sent reason=<reason> last_good_frame_seq=<n>``: the base
side has no JSONL stream for it (the stream schemas are frozen), so the node
log is where the base-side half of the exchange can be counted.

A second copy of a frame (encoder duplication) is counted in
the receiver report's byte rate but dropped before decoding and logged once,
so it never becomes a ``video_rx`` record or a displayable frame.

While the video radio is down the rover sends small pictures on
``/rl/video/thumb_stream`` instead. They have their own decoder, frame numbers
and displayable state, and their ``video_rx`` records say
``"stream": "thumbnail"``. ``VideoStats`` and the video fields of the report
stay about the full stream; only ``total_rx_kbps`` counts both. While they
arrive, the paused full stream is not reported as lost and no keyframe is asked
for. The dashboard gets the newest picture of either.

The receive path itself (duplicates, decoding, displayability, stalls and the
keyframe-request state) lives in :mod:`rover_video.stream_receiver`; this node
wires it to ROS.
"""

from __future__ import annotations

import os
from collections.abc import Callable

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from rover_link_common.classes import TopicClass
from rover_link_common.events import EventWriter, now_ns, stream_path
from rover_link_common.lifecycle import try_shutdown
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import (
    KeyframeRequest,
    ReceiverReport,
    VideoFrame,
    VideoShard,
    VideoStats,
)
from sensor_msgs.msg import Image

from rover_video.decoder import DecodedFrame, DecoderError, VideoDecoder
from rover_video.keyframe import KeyframeRequest as Request
from rover_video.sender import FULL, THUMBNAIL
from rover_video.shard_qos import SHARD_TOPIC, shard_qos
from rover_video.stream_receiver import (
    PENDING_TIMEOUT_NS,
    THUMBNAIL_TIMEOUT_NS,
    StreamReceiver,
    is_paused,
    newest_picture,
)

FRAMES_TOPIC = "/rl/video/frames"
THUMB_STREAM_TOPIC = "/rl/video/thumb_stream"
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
        self._shards_subscription = self.create_subscription(
            VideoShard, SHARD_TOPIC, self._on_shard, shard_qos(profile)
        )
        self._thumbnails_subscription = self.create_subscription(
            VideoFrame,
            THUMB_STREAM_TOPIC,
            self._on_thumbnail,
            profile_for(TopicClass.VIDEO_THUMB, profile, THUMB_STREAM_TOPIC),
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

        self._full = self._make_stream(FULL, self._publish_keyframe_request)
        self._thumbnails = self._make_stream(THUMBNAIL, None)
        self._published_picture: DecodedFrame | None = None

        # A timer on the wall clock stands still for as long as that is set back.
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self._drain_timer = self.create_timer(DRAIN_PERIOD_S, self._drain, clock=steady)
        self._stats_timer = self.create_timer(STATS_PERIOD_S, self._publish_stats, clock=steady)
        self._thumb_timer = self.create_timer(THUMB_PERIOD_S, self._publish_thumb, clock=steady)
        self._keyframe_timer = self.create_timer(
            KEYFRAME_POLL_PERIOD_S, self._poll_keyframe_request, clock=steady
        )
        self.get_logger().info("video receiver started")

    # -- receive path -------------------------------------------------------

    def _make_stream(
        self, name: str, send_request: Callable[[Request], None] | None
    ) -> StreamReceiver:
        return StreamReceiver(
            make_decoder=self._start_decoder,
            write_record=self._writer.write,
            send_request=send_request,
            log_info=self.get_logger().info,
            log_warning=self.get_logger().warning,
            stream=name,
            pending_timeout_ns=THUMBNAIL_TIMEOUT_NS if name == THUMBNAIL else PENDING_TIMEOUT_NS,
        )

    def _on_frame(self, msg: VideoFrame) -> None:
        self._full.on_frame(msg, now_ns())

    def _on_shard(self, msg: VideoShard) -> None:
        self._full.on_shard(msg, now_ns())

    def _on_thumbnail(self, msg: VideoFrame) -> None:
        self._thumbnails.on_frame(msg, now_ns())

    def _drain(self) -> None:
        now = now_ns()
        self._full.drain(now)
        self._thumbnails.drain(now)

    def _poll_keyframe_request(self) -> None:
        now = now_ns()
        self._full.poll_keyframe_request(now, is_paused(self._full, self._thumbnails, now))

    def _start_decoder(self, codec: str) -> VideoDecoder | None:
        try:
            decoder = VideoDecoder(codec, on_warning=self.get_logger().warning)
            decoder.start()
        except DecoderError as exc:
            self.get_logger().error(f"could not start the {codec} decoder: {exc}")
            return None
        self.get_logger().info(f"decoder started: codec={codec}")
        return decoder

    # -- publishers ---------------------------------------------------------

    def _publish_keyframe_request(self, request: Request) -> None:
        msg = KeyframeRequest()
        msg.t_sent_ns = int(request.t_sent_ns)
        msg.last_good_frame_seq = int(request.last_good_frame_seq)
        msg.reason = request.reason
        self._keyframe_request_publisher.publish(msg)
        self.get_logger().info(
            f"keyframe_request_sent reason={request.reason} "
            f"last_good_frame_seq={request.last_good_frame_seq}"
        )

    def _publish_stats(self) -> None:
        now = now_ns()
        stall = self._full.stall_stats(now)
        stats = VideoStats()
        stats.t_ns = now
        stats.fps_displayable = float(stall.fps_displayable)
        stats.stall_active = bool(stall.stall_active)
        stats.stall_pct_10s = float(stall.stall_pct_10s)
        self._stats_publisher.publish(stats)

        paused = is_paused(self._full, self._thumbnails, now)
        values = self._full.report(now, paused)
        total_rx_kbps = values.total_rx_kbps + self._thumbnails.report(now).total_rx_kbps
        report = ReceiverReport()
        report.t_sent_ns = now
        report.window_s = float(values.window_s)
        report.video_rx_kbps = float(values.video_rx_kbps)
        report.total_rx_kbps = float(total_rx_kbps)
        report.frame_loss_pct = float(values.frame_loss_pct)
        report.max_gap_ms = float(values.max_gap_ms)
        report.packet_loss_pct = self._full.packet_loss_pct(now, paused)
        self._report_publisher.publish(report)

    def _publish_thumb(self) -> None:
        frame = newest_picture(self._full, self._thumbnails)
        if frame is None or frame is self._published_picture:
            return
        self._published_picture = frame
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

    def shutdown(self) -> None:
        self._full.stop()
        self._thumbnails.stop()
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
