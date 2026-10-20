"""Base-side heartbeat and explicit e-stop command (FR-1.7).

Publishes ``Heartbeat`` at 10 Hz on ``/rl/estop/heartbeat`` and the current
``EStop`` state on ``/rl/estop/cmd`` once a second. The state is also published
immediately whenever the ``estop_engaged`` parameter changes value. The
periodic republish is what lets a late-joining rover learn the operator state
in the baseline profile, whose volatile QoS does not replay the startup
message; the rover treats a repeated identical state as a no-op.

Every publish carries the same last known ``engaged``/``reason`` pair, so a
subscriber can never observe a state that was never set.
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
REPUBLISH_HZ = 1.0
HEARTBEAT_TOPIC = "/rl/estop/heartbeat"
ESTOP_TOPIC = "/rl/estop/cmd"


class EstopLatch:
    """The operator e-stop state, with an explicit reason for each value."""

    def __init__(self, engaged: bool = False) -> None:
        self.engaged = engaged
        self.reason = "initial_state"

    def update(self, engaged: bool) -> bool:
        """Apply a new operator value; return True when it changed."""
        if engaged == self.engaged:
            return False
        self.engaged = engaged
        self.reason = "operator_estop" if engaged else "operator_clear"
        return True

    def snapshot(self) -> tuple[bool, str]:
        return self.engaged, self.reason


def estop_message(latch: EstopLatch, t_sent_ns: int) -> EStop:
    engaged, reason = latch.snapshot()
    return EStop(engaged=engaged, reason=reason, t_sent_ns=t_sent_ns)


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
        latch = EstopLatch(bool(node.get_parameter("estop_engaged").value))
        state = {"seq": 0}

        def publish_estop() -> None:
            estop_pub.publish(estop_message(latch, events.now_ns()))

        def on_set_parameters(params: list) -> SetParametersResult:
            for parameter in params:
                if parameter.name != "estop_engaged":
                    continue
                if latch.update(bool(parameter.value)):
                    publish_estop()
            return SetParametersResult(successful=True)

        node.add_on_set_parameters_callback(on_set_parameters)

        def beat() -> None:
            state["seq"] += 1
            heartbeat_pub.publish(Heartbeat(seq=state["seq"], t_sent_ns=events.now_ns()))

        node.create_timer(1.0 / RATE_HZ, beat)
        node.create_timer(1.0 / REPUBLISH_HZ, publish_estop)
        publish_estop()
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
