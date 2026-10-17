"""Base-side heartbeat and explicit e-stop command (FR-1.7).

Publishes ``Heartbeat`` at 10 Hz on ``/rl/estop/heartbeat`` and, whenever the
``estop_engaged`` parameter changes value, one ``EStop`` on ``/rl/estop/cmd``.
The e-stop command is reliable and transient-local at depth 1 through
``profile_for``, so a late-joining rover still receives the last command; the
initial operator state is latched at startup so that state is defined from the
first moment the stack is up.
"""

from __future__ import annotations

import os

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rover_link_common import events
from rover_link_common.classes import TopicClass
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import EStop, Heartbeat

RATE_HZ = 10.0
HEARTBEAT_TOPIC = "/rl/estop/heartbeat"
ESTOP_TOPIC = "/rl/estop/cmd"


def main() -> None:
    rclpy.init()
    node = rclpy.create_node("heartbeat_node")
    try:
        profile = os.environ.get("RL_PROFILE")
        if not profile:
            node.get_logger().error("RL_PROFILE is not set")
            raise SystemExit(2)

        heartbeat_pub = node.create_publisher(
            Heartbeat, HEARTBEAT_TOPIC, profile_for(TopicClass.ESTOP, profile, HEARTBEAT_TOPIC)
        )
        estop_pub = node.create_publisher(
            EStop, ESTOP_TOPIC, profile_for(TopicClass.ESTOP, profile, ESTOP_TOPIC)
        )

        node.declare_parameter("estop_engaged", False)
        state = {
            "engaged": bool(node.get_parameter("estop_engaged").value),
            "seq": 0,
        }

        def publish_estop(engaged: bool, reason: str) -> None:
            estop_pub.publish(EStop(engaged=engaged, reason=reason, t_sent_ns=events.now_ns()))

        def on_set_parameters(params: list) -> SetParametersResult:
            for parameter in params:
                if parameter.name != "estop_engaged":
                    continue
                engaged = bool(parameter.value)
                if engaged != state["engaged"]:
                    state["engaged"] = engaged
                    reason = "operator_estop" if engaged else "operator_clear"
                    publish_estop(engaged, reason)
            return SetParametersResult(successful=True)

        node.add_on_set_parameters_callback(on_set_parameters)

        def beat() -> None:
            state["seq"] += 1
            heartbeat_pub.publish(Heartbeat(seq=state["seq"], t_sent_ns=events.now_ns()))

        node.create_timer(1.0 / RATE_HZ, beat)
        publish_estop(state["engaged"], "initial_state")
        node.get_logger().info("heartbeat and e-stop command ready")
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
