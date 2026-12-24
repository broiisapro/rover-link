"""Rover-side video encoder node.

Wraps :class:`rover_video.pipeline.EncoderPipeline` in an rclpy node: a timer
drains the access-unit queue and publishes one ``VideoFrame`` per access unit
on ``/rl/video/frames``, every access unit is appended to ``video_tx.jsonl``,
and ``BitrateCommand`` messages on ``/rl/video/bitrate_cmd`` are applied to
the live encoder and logged to ``bitrate.jsonl`` with the command's reason.
``KeyframeRequest`` messages on ``/rl/video/keyframe_request`` force a
keyframe (at most one per 200 ms) and are logged to the same stream with
reason ``keyframe_request``.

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

Message construction and command handling are plain functions/classes so they
can be unit-tested without a ROS graph.
"""

from __future__ import annotations

import os
from collections import deque
from dataclasses import dataclass

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rover_link_common.classes import TopicClass
from rover_link_common.events import EventWriter, now_ns, stream_path
from rover_link_common.lifecycle import try_shutdown
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import BitrateCommand, KeyframeRequest, VideoFrame

from rover_video.keyframe import ForceKeyframeLimiter
from rover_video.low_rate import LowRateInterval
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

# A duplicate is sent half a nominal frame interval after the original. At
# 15 fps that is 33 ms, far enough apart that independent packet loss (and
# even a short burst) rarely takes both copies, and close enough that the
# receiver's displayable stream sees no visible extra delay.
DUPLICATE_SPACING_S = 1.0 / 30.0
MAX_PENDING_DUPLICATES = 30

# The SMPTE source at 16 px/frame fills every target in [150, 2500] kbit/s
# within 3 % (measured), so a bitrate command is visible in the stack's byte
# rate and the ABR has real range to work with.


def duplicate_limit_for(profile: str, requested: int) -> int:
    """The effective duplication threshold: tuned only, 0 disables.

    The baseline profile never duplicates, even when the shared parameter file
    carries a limit for the tuned profile.
    """
    if int(requested) < 0:
        raise ValueError("duplicate_max_kbps must not be negative")
    if profile != "tuned":
        return 0
    return int(requested)


def key_int_max_for(profile: str, requested: int) -> int:
    """The keyframe interval for a profile.

    ``requested`` is the ``key_int_max`` parameter: a positive value wins, 0
    (the default) means the profile's own interval, and an unknown profile
    falls back to the stock interval.
    """
    if int(requested) > 0:
        return int(requested)
    return PROFILE_KEY_INT_MAX.get(profile, KEY_INT_MAX)


def low_rate_summary(low_rate: LowRateInterval, key_int_max: int) -> str:
    """What the low-bitrate keyframe settings amount to, for the startup log."""
    if not low_rate.enabled:
        return "off"
    if low_rate.key_int >= key_int_max:
        return (
            f"no effect, low_rate_key_int {low_rate.key_int} is not below key_int_max {key_int_max}"
        )
    return (
        f"at least every {low_rate.key_int} frames while the target is <= "
        f"{low_rate.max_kbps} kbit/s"
    )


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


@dataclass(frozen=True)
class DuplicateCopy:
    """One scheduled re-publication of an access unit."""

    unit: AccessUnit
    frame_seq: int
    codec: str
    bitrate_kbps: int


class FrameDuplicator:
    """Schedules a second copy of each frame while the target is low.

    ``max_kbps`` 0 disables duplication. ``due`` returns the copies whose
    spacing has elapsed, oldest first, so the node can publish them from the
    same timer that drains the encoder (no extra thread and no callbacks from
    a foreign thread). ``max_pending`` bounds the memory held for copies if
    the timer stalls: the oldest scheduled copy is dropped, which is the one
    least likely to help by the time it could be sent.
    """

    def __init__(
        self,
        max_kbps: int,
        *,
        spacing_s: float = DUPLICATE_SPACING_S,
        max_pending: int = MAX_PENDING_DUPLICATES,
    ) -> None:
        if max_kbps < 0:
            raise ValueError("max_kbps must not be negative")
        if spacing_s <= 0:
            raise ValueError("spacing_s must be positive")
        if max_pending < 1:
            raise ValueError("max_pending must be positive")
        self._max_kbps = int(max_kbps)
        self._spacing_ns = int(spacing_s * 1e9)
        self._max_pending = int(max_pending)
        self._pending: deque[tuple[int, DuplicateCopy]] = deque()
        self.scheduled = 0
        self.dropped = 0

    @property
    def enabled(self) -> bool:
        return self._max_kbps > 0

    @property
    def max_kbps(self) -> int:
        return self._max_kbps

    def should_duplicate(self, bitrate_kbps: int) -> bool:
        """True while the current target is small enough to fit twice."""
        return self.enabled and int(bitrate_kbps) <= self._max_kbps

    def schedule(self, copy: DuplicateCopy, now_ns: int) -> None:
        if not self.enabled:
            return
        if len(self._pending) >= self._max_pending:
            self._pending.popleft()
            self.dropped += 1
        self._pending.append((int(now_ns) + self._spacing_ns, copy))
        self.scheduled += 1

    def due(self, now_ns: int) -> list[DuplicateCopy]:
        copies: list[DuplicateCopy] = []
        while self._pending and self._pending[0][0] <= int(now_ns):
            copies.append(self._pending.popleft()[1])
        return copies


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
            self._duplicator = FrameDuplicator(duplicate_limit_for(profile, duplicate_max_kbps))
        except ValueError as exc:
            self.get_logger().error(str(exc))
            raise SystemExit(2) from None

        try:
            low_rate = LowRateInterval(
                int(self.get_parameter("low_rate_key_int").value),
                int(self.get_parameter("low_rate_kbps").value),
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
            codec,
            bitrate_kbps,
            key_int_max=key_int_max,
            low_rate=low_rate,
            on_warning=self._on_pipeline_warning,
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
        self.get_logger().info(
            f"low-bitrate keyframe interval: {low_rate_summary(low_rate, key_int_max)}"
        )
        if self._duplicator.enabled:
            self.get_logger().info(
                f"video duplication: every frame while the target is <= "
                f"{self._duplicator.max_kbps} kbit/s"
            )
        else:
            self.get_logger().info("video duplication: off")
        self._timer = self.create_timer(DRAIN_PERIOD_S, self._drain)

    def _publish_frame(
        self, unit: AccessUnit, frame_seq: int, codec: str, bitrate_kbps: int
    ) -> int:
        t_sent_ns = now_ns()
        self._publisher.publish(build_video_frame(unit, frame_seq, codec, bitrate_kbps, t_sent_ns))
        self._video_writer.write(video_tx_record(unit, frame_seq, codec, bitrate_kbps, t_sent_ns))
        return t_sent_ns

    def _drain(self) -> None:
        for copy in self._duplicator.due(now_ns()):
            self._publish_frame(copy.unit, copy.frame_seq, copy.codec, copy.bitrate_kbps)
        codec = self._pipeline.codec
        for unit in self._pipeline.drain():
            self._frame_seq += 1
            bitrate_kbps = self._pipeline.bitrate_kbps
            t_sent_ns = self._publish_frame(unit, self._frame_seq, codec, bitrate_kbps)
            if self._duplicator.should_duplicate(bitrate_kbps):
                self._duplicator.schedule(
                    DuplicateCopy(unit, self._frame_seq, codec, bitrate_kbps), t_sent_ns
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
