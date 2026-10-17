"""Base-side scripted teleop driver (FR-1.6).

Publishes ``TeleopCommand`` at 20 Hz on ``/rl/teleop/cmd`` from the seeded
loop of ``configs/teleop_profile.yaml`` and appends every sent command to
``teleop_tx.jsonl``. One wall-clock-based timer does both, so the publish
stream and the log cannot drift apart.
"""

from __future__ import annotations

import os

import rclpy
from rclpy.executors import ExternalShutdownException
from rover_link_common import events
from rover_link_common.classes import TopicClass
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import TeleopCommand

from rover_teleop.profile import command_at, expand, load_profile, loop_duration

RATE_HZ = 20.0
TOPIC = "/rl/teleop/cmd"


def main() -> None:
    rclpy.init()
    node = rclpy.create_node("driver_node")
    writer = None
    try:
        profile = os.environ.get("RL_PROFILE")
        if not profile:
            node.get_logger().error("RL_PROFILE is not set")
            raise SystemExit(2)

        seed = int(os.environ.get("RL_SEED", "42"))
        segments = expand(load_profile(), seed)
        writer = events.EventWriter(events.stream_path("teleop_tx"))
        publisher = node.create_publisher(
            TeleopCommand, TOPIC, profile_for(TopicClass.TELEOP, profile, TOPIC)
        )

        start_ns = events.now_ns()
        counters = {"seq": 0}

        def publish() -> None:
            stamp_ns = events.now_ns()
            command = command_at(segments, (stamp_ns - start_ns) / 1e9)
            seq = counters["seq"]
            counters["seq"] = seq + 1
            publisher.publish(
                TeleopCommand(
                    seq=seq,
                    t_sent_ns=stamp_ns,
                    linear_x=command.linear_x,
                    angular_z=command.angular_z,
                )
            )
            writer.write({"seq": seq, "t_sent_ns": stamp_ns})

        node.create_timer(1.0 / RATE_HZ, publish)
        node.get_logger().info(
            f"teleop profile: {len(segments)} segments, {loop_duration(segments):.1f} s loop"
        )
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if writer is not None:
            writer.close()
        node.destroy_node()
        try:
            rclpy.try_shutdown()
        except RuntimeError:
            if rclpy.ok():
                raise
