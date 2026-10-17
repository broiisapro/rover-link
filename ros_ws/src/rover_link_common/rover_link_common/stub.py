"""Stub node bodies for the foundation stack.

Every node package's entry point calls :func:`run_stub`, which publishes a
placeholder message at 1 Hz on every topic the executable owns, so the
foundation stack exercises discovery, readiness and the radio path before the
real node workstreams land.
"""

from __future__ import annotations

import os
from typing import Any

import rclpy
from rclpy.executors import ExternalShutdownException

from rover_link_common import topics
from rover_link_common.events import now_ns
from rover_link_common.qos import profile_for

_MONITOR_PUB_NODE = "link_monitor/monitor_node"


def _fill(msg: Any, seq: int, side: str, stamp_ns: int) -> None:
    """Set counters and timestamps on a default-constructed message."""
    if hasattr(msg, "seq"):
        msg.seq = seq
    if hasattr(msg, "frame_seq"):
        msg.frame_seq = seq
    for field in ("t_sent_ns", "t_ns", "t_capture_ns"):
        if hasattr(msg, field):
            setattr(msg, field, stamp_ns)
    for field in ("side", "origin"):
        if hasattr(msg, field):
            setattr(msg, field, side)
    for field, value in (
        ("rssi_source", "simulated"),
        ("codec", "h264"),
        ("reason", "stub"),
    ):
        if hasattr(msg, field):
            setattr(msg, field, value)


def run_stub(package: str, executable: str) -> None:
    """Run the stub node for one executable of one package."""
    rclpy.init()
    node = rclpy.create_node(executable)
    try:
        side = os.environ.get("RL_SIDE", "")
        profile = os.environ.get("RL_PROFILE", "")
        if not side:
            node.get_logger().error("RL_SIDE is not set")
            raise SystemExit(2)
        if not profile:
            node.get_logger().error("RL_PROFILE is not set")
            raise SystemExit(2)

        owner = f"{package}/{executable}"
        if owner == _MONITOR_PUB_NODE:
            node.declare_parameter("side", side)
            side = str(node.get_parameter("side").value)

        entries: list[tuple[Any, Any]] = []
        for spec in topics.load():
            if spec.pub_node != owner or spec.pub != side:
                continue
            msg_type = topics.msg_class(spec)
            publisher = node.create_publisher(
                msg_type, spec.name, profile_for(spec.cls, profile, spec.name)
            )
            entries.append((publisher, msg_type))

        if not entries:
            node.get_logger().warning(f"stub: no topics for {owner} on side {side}")
        node.get_logger().info("stub")

        counters = [0] * len(entries)

        def publish_all() -> None:
            stamp_ns = now_ns()
            for index, (publisher, msg_type) in enumerate(entries):
                counters[index] += 1
                msg = msg_type()
                _fill(msg, counters[index], side, stamp_ns)
                publisher.publish(msg)

        node.create_timer(1.0, publish_all)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.try_shutdown()
        except RuntimeError:
            if rclpy.ok():
                raise
