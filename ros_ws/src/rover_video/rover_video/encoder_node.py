"""Rover-side video encoder node.

Wraps :class:`rover_video.pipeline.EncoderPipeline` in an rclpy node: a timer
drains the access-unit queue and publishes one ``VideoFrame`` per access unit
on ``/rl/video/frames``, every access unit is appended to ``video_tx.jsonl``,
and ``BitrateCommand`` messages on ``/rl/video/bitrate_cmd`` are applied to
the live encoder and logged to ``bitrate.jsonl`` with the command's reason.
``KeyframeRequest`` messages on ``/rl/video/keyframe_request`` force a
keyframe (at most one per 200 ms) and are logged to the same stream with
reason ``keyframe_request``.

A second, small stream (160x120 at 2 frames a second) is always being encoded.
A ``VideoMode`` message on ``/rl/video/mode`` chooses which of the two is sent:
``thumbnail`` sends the small one on ``/rl/video/thumb_stream`` and pauses the
full one, ``full`` goes back, starting with a keyframe. Each ``video_tx``
record names its ``stream``.

On the tuned profile the node can also publish each access unit twice: when
the current target is at or below ``duplicate_max_kbps`` the same
``frame_seq`` is sent again half a frame interval later, so one random loss
burst rarely takes both copies. The receiver keeps the first copy and drops
the duplicate. The parameter defaults to 0 (off) and the baseline profile
never duplicates.

On either profile ``low_rate_key_int`` and ``low_rate_kbps`` shorten the
keyframe interval while the target is low, so a lost frame freezes the picture
for less time. Both default to 0 (off). These keyframes are part of the
regular stream: they are not rate-limited or logged like requested ones.
``low_res_kbps`` (0, off) does the same for the picture size: at or below it
the picture is scaled to ``low_res_width`` x ``low_res_height``.

``intra_refresh`` (H.264 only, off by default) replaces the keyframes after the
first with a gradual refresh of the picture. A request then asks for a refresh
cycle, and the low-bitrate interval is ignored.

With ``fec_enabled`` (off by default) every full-stream frame is sent as data
and parity shards on ``/rl/video/shard`` instead of on ``/rl/video/frames``, so
the base can rebuild a frame that lost a few. The bitrate target then covers
the parity too. How much parity there is follows the loss the link monitor
measures: ``/rl/link/quality/rover``, or with two radios the video radio's
``/rl/link/radio_health``. Thumbnails are never split.

Message construction and command handling are plain functions/classes so they
can be unit-tested without a ROS graph.
"""

from __future__ import annotations

import os

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rover_link_common.classes import TopicClass
from rover_link_common.events import EventWriter, now_ns, stream_path
from rover_link_common.lifecycle import try_shutdown
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import (
    BitrateCommand,
    KeyframeRequest,
    LinkQuality,
    RadioHealth,
    VideoFrame,
    VideoMode,
    VideoShard,
)

from rover_video.duplicate import TUNED_PROFILES, FrameDuplicator, duplicate_limit_for
from rover_video.keyframe import ForceKeyframeLimiter
from rover_video.low_rate import LowRateInterval, SmallPicture
from rover_video.pipeline import KEY_INT_MAX, AccessUnit, EncoderPipeline
from rover_video.sender import FULL, THUMBNAIL, PipelineRestarter, VideoSender
from rover_video.shard_qos import SHARD_TOPIC, shard_qos
from rover_video.shards import AdaptiveParity, ProtectedEncoder, ShardPacer

FRAMES_TOPIC = "/rl/video/frames"
BITRATE_TOPIC = "/rl/video/bitrate_cmd"
KEYFRAME_REQUEST_TOPIC = "/rl/video/keyframe_request"
THUMB_STREAM_TOPIC = "/rl/video/thumb_stream"
MODE_TOPIC = "/rl/video/mode"
LINK_QUALITY_TOPIC = "/rl/link/quality/rover"
RADIO_HEALTH_TOPIC = "/rl/link/radio_health"
# With two radios the link quality describes the control radio.
DUAL_PROFILE = "tuned-dual"
VIDEO_RADIO = "radio24"

# Keyframe interval per profile. The baseline keeps the stock 15 frames (1 s
# at 15 fps, every access unit in between needs the keyframe as reference);
# the tuned profile shortens it so a lost frame is concealed for less time
# even when a keyframe request is itself lost on the lossy link.
PROFILE_KEY_INT_MAX = {"baseline": 15} | dict.fromkeys(TUNED_PROFILES, 10)

# 60 Hz drain keeps publish latency low without busy-waiting; the encoder
# produces at 15 fps, so each tick normally finds 0 or 1 access units.
DRAIN_PERIOD_S = 1.0 / 60.0
# Runs only while shards wait to be sent.
PACER_PERIOD_S = 0.001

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


def intra_refresh_for(codec: str, requested: bool) -> bool:
    """Whether to refresh gradually: only x264 can."""
    return bool(requested) and codec == "h264"


def low_rate_summary(
    low_rate: LowRateInterval, key_int_max: int, intra_refresh: bool = False
) -> str:
    """What the low-bitrate keyframe settings amount to, for the startup log."""
    if not low_rate.enabled:
        return "off"
    if intra_refresh:
        return "ignored, intra_refresh is on"
    if low_rate.key_int >= key_int_max:
        return (
            f"no effect, low_rate_key_int {low_rate.key_int} is not below key_int_max {key_int_max}"
        )
    return (
        f"at least every {low_rate.key_int} frames while the target is <= "
        f"{low_rate.max_kbps} kbit/s"
    )


def small_picture_summary(small_picture: SmallPicture) -> str:
    """What the low-bitrate picture size settings amount to, for the startup log."""
    if not small_picture.enabled:
        return "off"
    return (
        f"{small_picture.width}x{small_picture.height} while the target is <= "
        f"{small_picture.max_kbps} kbit/s"
    )


def loss_source(profile: str) -> tuple[type, str]:
    """The message type and topic with the loss of the link that carries video."""
    if profile == DUAL_PROFILE:
        return RadioHealth, RADIO_HEALTH_TOPIC
    return LinkQuality, LINK_QUALITY_TOPIC


def video_loss_pct(msg: LinkQuality | RadioHealth) -> float | None:
    """The measured loss, or None when the message is about the other radio."""
    if isinstance(msg, LinkQuality):
        return float(msg.probe_loss_pct)
    return float(msg.loss_pct) if msg.radio == VIDEO_RADIO else None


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


def build_video_shards(
    unit: AccessUnit,
    frame_seq: int,
    codec: str,
    bitrate_kbps: int,
    shards: list[dict],
    t_sent_ns: int,
) -> list[VideoShard]:
    """Build the ``VideoShard`` messages for one access unit."""
    return [
        VideoShard(
            t_sent_ns=int(t_sent_ns),
            frame_seq=int(frame_seq),
            keyframe=bool(unit.keyframe),
            codec=codec,
            bitrate_kbps=int(bitrate_kbps),
            **fields,
        )
        for fields in shards
    ]


def video_tx_record(
    unit: AccessUnit,
    frame_seq: int,
    codec: str,
    bitrate_kbps: int,
    t_sent_ns: int,
    stream: str = FULL,
    shards: list[dict] | None = None,
) -> dict:
    """The ``video_tx.jsonl`` record for one access unit.

    ``shards`` are what the frame was sent as, if it was split. ``bytes`` is the
    size of the frame itself either way.
    """
    fec = {"fec_k": shards[0]["k"], "fec_m": shards[0]["m"]} if shards else {}
    return {
        "frame_seq": int(frame_seq),
        "t_capture_ns": int(unit.capture_ns),
        "t_sent_ns": int(t_sent_ns),
        "bytes": len(unit.data),
        "keyframe": bool(unit.keyframe),
        "bitrate_kbps": int(bitrate_kbps),
        "codec": codec,
        "stream": stream,
        **fec,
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
    the same stream as the bitrate changes it is interleaved with and
    needs no log file of its own. Rejected requests are only counted.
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
        self.declare_parameter("duplicate_max_kbps", 0)
        self.declare_parameter("low_rate_key_int", 0)
        self.declare_parameter("low_rate_kbps", 0)
        self.declare_parameter("intra_refresh", False)
        self.declare_parameter("fec_enabled", False)
        self.declare_parameter("low_res_kbps", 0)
        self.declare_parameter("low_res_width", 320)
        self.declare_parameter("low_res_height", 240)
        codec = str(self.get_parameter("codec").value)
        bitrate_kbps = int(self.get_parameter("bitrate_kbps").value)
        duplicate_max_kbps = int(self.get_parameter("duplicate_max_kbps").value)

        profile = os.environ.get("RL_PROFILE", "")
        if not profile:
            self.get_logger().error("RL_PROFILE is not set")
            raise SystemExit(2)

        # Duplication is a tuned-profile measure. The baseline
        # stays the stock single-copy stream even when the parameter file
        # carries a limit for the tuned profile.
        try:
            duplicator = FrameDuplicator(duplicate_limit_for(profile, duplicate_max_kbps))
        except ValueError as exc:
            self.get_logger().error(str(exc))
            raise SystemExit(2) from None

        try:
            low_rate = LowRateInterval(
                int(self.get_parameter("low_rate_key_int").value),
                int(self.get_parameter("low_rate_kbps").value),
            )
            small_picture = SmallPicture(
                int(self.get_parameter("low_res_kbps").value),
                int(self.get_parameter("low_res_width").value),
                int(self.get_parameter("low_res_height").value),
            )
        except ValueError as exc:
            self.get_logger().error(str(exc))
            raise SystemExit(2) from None

        try:
            self._video_writer = EventWriter(stream_path("video_tx"))
            self._bitrate_writer = EventWriter(stream_path("bitrate"))
        except RuntimeError as exc:
            self.get_logger().error(str(exc))
            raise SystemExit(2) from None

        self._frame_publishers = {
            FULL: self.create_publisher(
                VideoFrame, FRAMES_TOPIC, profile_for(TopicClass.VIDEO, profile, FRAMES_TOPIC)
            ),
            THUMBNAIL: self.create_publisher(
                VideoFrame,
                THUMB_STREAM_TOPIC,
                profile_for(TopicClass.VIDEO_THUMB, profile, THUMB_STREAM_TOPIC),
            ),
        }
        self._shard_publisher = self.create_publisher(VideoShard, SHARD_TOPIC, shard_qos(profile))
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
        self._mode_subscription = self.create_subscription(
            VideoMode,
            MODE_TOPIC,
            self._on_mode,
            profile_for(TopicClass.LINK, profile, MODE_TOPIC),
        )

        self._last_invalid_command: int | None = None
        key_int_max = key_int_max_for(profile, int(self.get_parameter("key_int_max").value))
        intra_refresh_requested = bool(self.get_parameter("intra_refresh").value)
        intra_refresh = intra_refresh_for(codec, intra_refresh_requested)
        if intra_refresh_requested and not intra_refresh:
            self.get_logger().warning(f"intra_refresh needs h264; {codec} runs without it")
        try:
            self._pipeline = EncoderPipeline(
                codec,
                bitrate_kbps,
                key_int_max=key_int_max,
                low_rate=low_rate,
                small_picture=small_picture,
                intra_refresh=intra_refresh,
                on_warning=self._on_pipeline_warning,
            )
        except ValueError as exc:
            self.get_logger().error(str(exc))
            raise SystemExit(2) from None
        self._pipeline.start()
        self._thumbnail_pipeline = EncoderPipeline.for_thumbnails(self._on_pipeline_warning)
        self._thumbnail_pipeline.start()
        # A timer on the wall clock stands still for as long as that is set back.
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self._protected: ProtectedEncoder | None = None
        if bool(self.get_parameter("fec_enabled").value):
            self._protected = ProtectedEncoder(self._pipeline)
            self._parity = AdaptiveParity(self._protected)
            self._pacer = ShardPacer(self._shard_publisher.publish)
            self._pacer_timer = self.create_timer(PACER_PERIOD_S, self._send_shards, clock=steady)
            self._pacer_timer.cancel()
            message_type, topic = loss_source(profile)
            self._loss_subscription = self.create_subscription(
                message_type, topic, self._on_loss, profile_for(TopicClass.LINK, profile, topic)
            )
        encoder = self._protected or self._pipeline
        self._sender = VideoSender(encoder, self._thumbnail_pipeline, duplicator, self._send_frame)
        self._commands = BitrateCommandHandler(encoder, self._bitrate_writer)
        self._keyframes = ForcedKeyframeHandler(encoder, self._bitrate_writer)
        self._bitrate_writer.write(
            {"t_ns": now_ns(), "bitrate_kbps": bitrate_kbps, "reason": "startup"}
        )
        self.get_logger().info(
            f"encoder started: codec={codec} bitrate_kbps={bitrate_kbps} key_int_max={key_int_max}"
        )
        self.get_logger().info(
            "low-bitrate keyframe interval: "
            f"{low_rate_summary(low_rate, key_int_max, intra_refresh)}"
        )
        if intra_refresh:
            self.get_logger().info(f"intra refresh: one cycle every {key_int_max} frames")
        self.get_logger().info(f"low-bitrate picture size: {small_picture_summary(small_picture)}")
        if duplicator.enabled:
            self.get_logger().info(
                f"video duplication: every frame while the target is <= "
                f"{duplicator.max_kbps} kbit/s"
            )
        else:
            self.get_logger().info("video duplication: off")
        if self._protected is not None:
            self.get_logger().info(
                f"error correction: {self._protected.ratio:.0%} parity until the loss is measured"
            )
        else:
            self.get_logger().info("error correction: off")
        self._restarters = [
            PipelineRestarter(pipeline, self.get_logger().warning)
            for pipeline in (self._pipeline, self._thumbnail_pipeline)
        ]
        self._timer = self.create_timer(DRAIN_PERIOD_S, self._drain, clock=steady)

    def _send_frame(
        self, stream: str, unit: AccessUnit, frame_seq: int, codec: str, bitrate_kbps: int
    ) -> int:
        t_sent_ns = now_ns()
        shards = None
        if stream == FULL and self._protected is not None:
            shards = self._protected.split(frame_seq, unit.data)
            self._pacer.add(
                build_video_shards(unit, frame_seq, codec, bitrate_kbps, shards, t_sent_ns),
                t_sent_ns,
            )
            if not self._pacer.idle:
                self._pacer_timer.reset()
        else:
            self._frame_publishers[stream].publish(
                build_video_frame(unit, frame_seq, codec, bitrate_kbps, t_sent_ns)
            )
        self._video_writer.write(
            video_tx_record(unit, frame_seq, codec, bitrate_kbps, t_sent_ns, stream, shards)
        )
        return t_sent_ns

    def _send_shards(self) -> None:
        self._pacer.send_due(now_ns())
        if self._pacer.idle:
            self._pacer_timer.cancel()

    def _drain(self) -> None:
        now = now_ns()
        for restarter in self._restarters:
            restarter.poll(now)
        self._sender.drain(now)

    def _on_loss(self, msg: LinkQuality | RadioHealth) -> None:
        loss_pct = video_loss_pct(msg)
        if loss_pct is not None:
            self._parity.on_loss(loss_pct, now_ns())

    def _on_mode(self, msg: VideoMode) -> None:
        try:
            changed = self._sender.set_mode(str(msg.mode))
        except ValueError as exc:
            self.get_logger().warning(f"ignoring video mode message: {exc}")
            return
        if changed:
            self.get_logger().info(
                f"video mode changed to {msg.mode} (reason: {msg.reason or 'unspecified'})"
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
        self._thumbnail_pipeline.stop()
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
