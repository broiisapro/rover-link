"""QoS of the shard topic, the same on both ends."""

from __future__ import annotations

from rclpy.qos import QoSProfile
from rover_link_common.classes import TopicClass
from rover_link_common.qos import profile_for

from rover_video.shards import QUEUE_DEPTH

SHARD_TOPIC = "/rl/video/shard"


def shard_qos(profile: str) -> QoSProfile:
    """The video class with room for all shards of a frame.

    The class keeps the newest one or two messages, which is right for whole
    frames. The shards of one frame arrive together, so a queue that short
    would throw most of them away at the receiver.
    """
    qos = profile_for(TopicClass.VIDEO, profile, SHARD_TOPIC)
    qos.depth = max(qos.depth, QUEUE_DEPTH)
    return qos
