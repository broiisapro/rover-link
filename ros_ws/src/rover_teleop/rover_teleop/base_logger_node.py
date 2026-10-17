"""Base-side telemetry and science logger (FR-1.8, FR-1.9 verification).

Appends every received ``RoverState`` to ``telemetry_rx.jsonl`` and every
received ``ScienceSample`` to ``science_rx.jsonl``, verifying the CRC-32
over the payload for each sample.
"""

from __future__ import annotations

import os

import rclpy
from rclpy.executors import ExternalShutdownException
from rover_link_common import events
from rover_link_common.classes import TopicClass
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import RoverState, ScienceSample
from rover_sim.science import crc32

STATE_TOPIC = "/rl/rover/state"
SCIENCE_TOPIC = "/rl/science/sample"


def main() -> None:
    rclpy.init()
    node = rclpy.create_node("base_logger_node")
    writers: list[events.EventWriter] = []
    try:
        profile = os.environ.get("RL_PROFILE")
        if not profile:
            node.get_logger().error("RL_PROFILE is not set")
            raise SystemExit(2)

        telemetry_writer = events.EventWriter(events.stream_path("telemetry_rx"))
        science_writer = events.EventWriter(events.stream_path("science_rx"))
        writers = [telemetry_writer, science_writer]

        def on_state(message: RoverState) -> None:
            telemetry_writer.write(
                {
                    "seq": message.seq,
                    "t_sent_ns": message.t_sent_ns,
                    "t_recv_ns": events.now_ns(),
                }
            )

        def on_science(message: ScienceSample) -> None:
            science_writer.write(
                {
                    "seq": message.seq,
                    "t_sent_ns": message.t_sent_ns,
                    "t_recv_ns": events.now_ns(),
                    "crc_ok": crc32(bytes(message.payload)) == message.crc32,
                }
            )

        node.create_subscription(
            RoverState,
            STATE_TOPIC,
            on_state,
            profile_for(TopicClass.TELEMETRY, profile, STATE_TOPIC),
        )
        node.create_subscription(
            ScienceSample,
            SCIENCE_TOPIC,
            on_science,
            profile_for(TopicClass.SCIENCE, profile, SCIENCE_TOPIC),
        )
        node.get_logger().info("base logger ready")
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for writer in writers:
            writer.close()
        node.destroy_node()
        try:
            rclpy.try_shutdown()
        except RuntimeError:
            if rclpy.ok():
                raise
