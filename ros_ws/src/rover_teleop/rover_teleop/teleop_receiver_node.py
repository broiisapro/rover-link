"""Rover-side teleop receiver (FR-1.6).

Appends one line per received ``TeleopCommand`` to ``teleop_rx.jsonl``, with
``stale`` true when the command was already older than 300 ms by ``t_sent_ns``
when it arrived. Staleness is recorded, not filtered: the simulator owns the
acting-on-stale decision (FR-1.5).
"""

from __future__ import annotations

import os

import rclpy
from rclpy.executors import ExternalShutdownException
from rover_link_common import events
from rover_link_common.classes import TopicClass
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import TeleopCommand

TOPIC = "/rl/teleop/cmd"
STALE_THRESHOLD_NS = 300_000_000


def main() -> None:
    rclpy.init()
    node = rclpy.create_node("teleop_receiver_node")
    writer = None
    try:
        profile = os.environ.get("RL_PROFILE")
        if not profile:
            node.get_logger().error("RL_PROFILE is not set")
            raise SystemExit(2)

        writer = events.EventWriter(events.stream_path("teleop_rx"))

        def on_command(message: TeleopCommand) -> None:
            t_recv_ns = events.now_ns()
            writer.write(
                {
                    "seq": message.seq,
                    "t_sent_ns": message.t_sent_ns,
                    "t_recv_ns": t_recv_ns,
                    "stale": (t_recv_ns - message.t_sent_ns) > STALE_THRESHOLD_NS,
                }
            )

        node.create_subscription(
            TeleopCommand, TOPIC, on_command, profile_for(TopicClass.TELEOP, profile, TOPIC)
        )
        node.get_logger().info("teleop receiver ready")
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
