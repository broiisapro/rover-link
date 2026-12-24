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

The receive path itself (duplicates, decoding, displayability, stalls and the
keyframe-request state) lives in :mod:`rover_video.stream_receiver`; this node
wires it to ROS.
"""

from __future__ import annotations

import os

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

from rover_video.decoder import DecoderError, VideoDecoder
from rover_video.keyframe import KeyframeRequest as Request
from rover_video.stream_receiver import StreamReceiver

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

        self._stream = StreamReceiver(
            make_decoder=self._start_decoder,
            write_record=self._writer.write,
            send_request=self._publish_keyframe_request,
            log_info=self.get_logger().info,
            log_warning=self.get_logger().warning,
        )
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
        self._stream.on_frame(msg, now_ns())

    def _drain(self) -> None:
        self._stream.drain(now_ns())

    def _poll_keyframe_request(self) -> None:
        self._stream.poll_keyframe_request(now_ns())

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
        stall = self._stream.stall_stats(now)
        stats = VideoStats()
        stats.t_ns = now
        stats.fps_displayable = float(stall.fps_displayable)
        stats.stall_active = bool(stall.stall_active)
        stats.stall_pct_10s = float(stall.stall_pct_10s)
        self._stats_publisher.publish(stats)

        values = self._stream.report(now)
        report = ReceiverReport()
        report.t_sent_ns = now
        report.window_s = float(values.window_s)
        report.video_rx_kbps = float(values.video_rx_kbps)
        report.total_rx_kbps = float(values.total_rx_kbps)
        report.frame_loss_pct = float(values.frame_loss_pct)
        report.max_gap_ms = float(values.max_gap_ms)
        self._report_publisher.publish(report)

    def _publish_thumb(self) -> None:
        frame = self._stream.latest_picture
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

    def shutdown(self) -> None:
        self._stream.stop()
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
