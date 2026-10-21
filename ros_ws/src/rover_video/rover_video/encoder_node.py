"""Rover-side video encoder node.

Wraps :class:`rover_video.pipeline.EncoderPipeline` in an rclpy node: a timer
drains the access-unit queue and publishes one ``VideoFrame`` per access unit
on ``/rl/video/frames``, every access unit is appended to ``video_tx.jsonl``,
and ``BitrateCommand`` messages on ``/rl/video/bitrate_cmd`` are applied to
the live encoder and logged to ``bitrate.jsonl`` with the command's reason.
``KeyframeRequest`` messages on ``/rl/video/keyframe_request`` force a
keyframe (at most one per 200 ms) and are logged to the same stream with
reason ``keyframe_request``.

Message construction and command handling are plain functions/classes so they
can be unit-tested without a ROS graph.
"""

from __future__ import annotations

import os

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rover_link_common.classes import TopicClass
from rover_link_common.events import EventWriter, now_ns, stream_path
from rover_link_common.lifecycle import try_shutdown
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import BitrateCommand, KeyframeRequest, VideoFrame

from rover_video.keyframe import ForceKeyframeLimiter
from rover_video.pipeline import KEY_INT_MAX, AccessUnit, EncoderPipeline

FRAMES_TOPIC = "/rl/video/frames"
BITRATE_TOPIC = "/rl/video/bitrate_cmd"
KEYFRAME_REQUEST_TOPIC = "/rl/video/keyframe_request"

# Keyframe interval per profile. The baseline keeps the stock 15 frames (1 s
# at 15 fps, every access unit in between needs the keyframe as reference);
# the tuned profile shortens it so a lost frame is concealed for less time
# even when a keyframe request is itself lost on the lossy link.
PROFILE_KEY_INT_MAX = {"baseline": 15, "tuned": 10}

# 60 Hz drain keeps publish latency low without busy-waiting; the encoder
# produces at 15 fps, so each tick normally finds 0 or 1 access units.
DRAIN_PERIOD_S = 1.0 / 60.0

# The SMPTE source at 16 px/frame fills every target in [150, 2500] kbit/s
# within 3 % (measured), so a bitrate command is visible in the stack's byte
# rate and the ABR has real range to work with.


def key_int_max_for(profile: str, requested: int) -> int:
    """The keyframe interval for a profile.

    ``requested`` is the ``key_int_max`` parameter: a positive value wins, 0
    (the default) means the profile's own interval, and an unknown profile
    falls back to the stock interval.
    """
    if int(requested) > 0:
        return int(requested)
    return PROFILE_KEY_INT_MAX.get(profile, KEY_INT_MAX)


def build_video_frame(
    unit: AccessUnit,
    frame_seq: int,
    codec: str,
    bitrate_kbps: int,
    t_sent_ns: int | None = None,
) -> VideoFrame:
    """Build the ``VideoFrame`` message for one access unit."""
    msg = VideoFrame()
    msg.frame_seq = int(frame_seq)
    msg.t_capture_ns = int(unit.capture_ns)
    msg.t_sent_ns = int(t_sent_ns) if t_sent_ns is not None else now_ns()
    msg.keyframe = bool(unit.keyframe)
    msg.codec = codec
    msg.bitrate_kbps = int(bitrate_kbps)
    msg.data = unit.data
    return msg


def video_tx_record(
    unit: AccessUnit,
    frame_seq: int,
    codec: str,
    bitrate_kbps: int,
    t_sent_ns: int,
) -> dict:
    """The ``video_tx.jsonl`` record for one access unit."""
    return {
        "frame_seq": int(frame_seq),
        "t_capture_ns": int(unit.capture_ns),
        "t_sent_ns": int(t_sent_ns),
        "bytes": len(unit.data),
        "keyframe": bool(unit.keyframe),
        "bitrate_kbps": int(bitrate_kbps),
        "codec": codec,
    }


class BitrateCommandHandler:
    """Applies bitrate commands to a live pipeline and logs each change.

    A command that matches the current target is ignored (no property write,
    no log line), so ``bitrate.jsonl`` contains exactly the applied changes.
    """

    def __init__(
        self,
        pipeline: EncoderPipeline,
        writer: EventWriter,
    ) -> None:
        self._pipeline = pipeline
        self._writer = writer

    def handle(self, bitrate_kbps: int, reason: str) -> dict | None:
        if bitrate_kbps < 1:
            raise ValueError(f"bitrate_kbps must be positive, got {bitrate_kbps}")
        if bitrate_kbps == self._pipeline.bitrate_kbps:
            return None
        self._pipeline.set_bitrate(bitrate_kbps)
        record = {
            "t_ns": now_ns(),
            "bitrate_kbps": int(bitrate_kbps),
            "reason": reason or "unspecified",
        }
        self._writer.write(record)
        return record


class ForcedKeyframeHandler:
    """Forces keyframes on receiver requests, at most one per 200 ms.

    A forced keyframe is logged to ``bitrate.jsonl`` with reason
    ``keyframe_request`` and the unchanged target bitrate, so the event is in
    the same stream as the bitrate changes it is interleaved with (the K16
    stream list does not grow). Rejected requests are only counted.
    """

    def __init__(
        self,
        pipeline: EncoderPipeline,
        writer: EventWriter,
    ) -> None:
        self._pipeline = pipeline
        self._writer = writer
        self._limiter = ForceKeyframeLimiter()

    def handle(self, t_ns: int) -> dict | None:
        if not self._limiter.allow(t_ns):
            return None
        if not self._pipeline.force_keyframe():
            return None
        record = {
            "t_ns": int(t_ns),
            "bitrate_kbps": int(self._pipeline.bitrate_kbps),
            "reason": "keyframe_request",
        }
        self._writer.write(record)
        return record


class EncoderNode(Node):
    def __init__(self) -> None:
        super().__init__("encoder_node")
        self.declare_parameter("codec", "h264")
        self.declare_parameter("bitrate_kbps", 2000)
        self.declare_parameter("force_keyframes", True)
        self.declare_parameter("key_int_max", 0)
        codec = str(self.get_parameter("codec").value)
        bitrate_kbps = int(self.get_parameter("bitrate_kbps").value)

        profile = os.environ.get("RL_PROFILE", "")
        if not profile:
            self.get_logger().error("RL_PROFILE is not set")
            raise SystemExit(2)

        try:
            self._video_writer = EventWriter(stream_path("video_tx"))
            self._bitrate_writer = EventWriter(stream_path("bitrate"))
        except RuntimeError as exc:
            self.get_logger().error(str(exc))
            raise SystemExit(2) from None

        self._publisher = self.create_publisher(
            VideoFrame, FRAMES_TOPIC, profile_for(TopicClass.VIDEO, profile, FRAMES_TOPIC)
        )
        self._command_subscription = self.create_subscription(
            BitrateCommand,
            BITRATE_TOPIC,
            self._on_bitrate_command,
            profile_for(TopicClass.LINK, profile, BITRATE_TOPIC),
        )
        self._keyframe_subscription = self.create_subscription(
            KeyframeRequest,
            KEYFRAME_REQUEST_TOPIC,
            self._on_keyframe_request,
            profile_for(TopicClass.LINK, profile, KEYFRAME_REQUEST_TOPIC),
        )

        self._frame_seq = 0
        self._last_invalid_command: int | None = None
        key_int_max = key_int_max_for(profile, int(self.get_parameter("key_int_max").value))
        self._pipeline = EncoderPipeline(
            codec, bitrate_kbps, key_int_max=key_int_max, on_warning=self._on_pipeline_warning
        )
        self._pipeline.start()
        self._commands = BitrateCommandHandler(self._pipeline, self._bitrate_writer)
        self._keyframes = ForcedKeyframeHandler(self._pipeline, self._bitrate_writer)
        self._bitrate_writer.write(
            {"t_ns": now_ns(), "bitrate_kbps": bitrate_kbps, "reason": "startup"}
        )
        self.get_logger().info(
            f"encoder started: codec={codec} bitrate_kbps={bitrate_kbps} key_int_max={key_int_max}"
        )
        self._timer = self.create_timer(DRAIN_PERIOD_S, self._drain)

    def _drain(self) -> None:
        codec = self._pipeline.codec
        for unit in self._pipeline.drain():
            self._frame_seq += 1
            t_sent_ns = now_ns()
            bitrate_kbps = self._pipeline.bitrate_kbps
            self._publisher.publish(
                build_video_frame(unit, self._frame_seq, codec, bitrate_kbps, t_sent_ns)
            )
            self._video_writer.write(
                video_tx_record(unit, self._frame_seq, codec, bitrate_kbps, t_sent_ns)
            )

    def _on_bitrate_command(self, msg: BitrateCommand) -> None:
        try:
            record = self._commands.handle(int(msg.bitrate_kbps), str(msg.reason))
        except ValueError as exc:
            # The stub governor publishes a default (zero) command at 1 Hz
            # until the real one lands, so warn once per distinct bad value.
            if int(msg.bitrate_kbps) != self._last_invalid_command:
                self._last_invalid_command = int(msg.bitrate_kbps)
                self.get_logger().warning(f"ignoring bitrate command: {exc}")
            return
        self._last_invalid_command = None
        if record is not None:
            self.get_logger().info(
                f"bitrate changed to {record['bitrate_kbps']} kbit/s (reason: {record['reason']})"
            )

    def _on_keyframe_request(self, msg: KeyframeRequest) -> None:
        if not bool(self.get_parameter("force_keyframes").value):
            return
        record = self._keyframes.handle(now_ns())
        if record is None:
            return
        self.get_logger().info(
            f"forced keyframe on request (last_good_frame_seq={int(msg.last_good_frame_seq)}, "
            f"reason: {msg.reason or 'unspecified'})"
        )

    def _on_pipeline_warning(self, message: str) -> None:
        self.get_logger().warning(message)

    def shutdown(self) -> None:
        self._pipeline.stop()
        self._video_writer.close()
        self._bitrate_writer.close()


def main() -> None:
    rclpy.init()
    node = EncoderNode()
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
