"""Rover simulator node (FR-1.5).

Integrates differential-drive kinematics at 50 Hz from the latest accepted
``TeleopCommand``; commands older than 300 ms are discarded with a log line.
``RoverState`` is published at the current telemetry tier (parameter
``tier_hz``, 10, 5 or 2 Hz, changeable at runtime) and every published state
is logged to ``telemetry_tx.jsonl`` with its serialized size and the tier in
force. The integration uses wall-clock ``dt``, so delayed ticks cannot make
the simulated motion drift from real time.
"""

from __future__ import annotations

import os

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.serialization import serialize_message
from rover_link_common import events
from rover_link_common.classes import TopicClass
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import RoverState, TeleopCommand

from rover_sim.commands import CommandFilter
from rover_sim.kinematics import Pose, battery_pct, step

INTEGRATION_HZ = 50.0
DEFAULT_TIER_HZ = 10.0
TIER_CHOICES = (10.0, 5.0, 2.0)
STATE_TOPIC = "/rl/rover/state"
COMMAND_TOPIC = "/rl/teleop/cmd"


def main() -> None:
    rclpy.init()
    node = rclpy.create_node("sim_node")
    writer = None
    try:
        profile = os.environ.get("RL_PROFILE")
        if not profile:
            node.get_logger().error("RL_PROFILE is not set")
            raise SystemExit(2)

        writer = events.EventWriter(events.stream_path("telemetry_tx"))
        publisher = node.create_publisher(
            RoverState, STATE_TOPIC, profile_for(TopicClass.TELEMETRY, profile, STATE_TOPIC)
        )

        node.declare_parameter("tier_hz", DEFAULT_TIER_HZ)
        state = {
            "pose": Pose(),
            "filter": CommandFilter(),
            "elapsed_s": 0.0,
            "seq": 0,
            "tier_hz": float(node.get_parameter("tier_hz").value),
            "last_step_ns": events.now_ns(),
        }
        if state["tier_hz"] not in TIER_CHOICES:
            node.get_logger().error(f"tier_hz must be one of {TIER_CHOICES}")
            raise SystemExit(2)
        timers: dict[str, object] = {"publish": None}

        def publish_state() -> None:
            pose = state["pose"]
            message = RoverState(
                seq=state["seq"],
                t_sent_ns=events.now_ns(),
                x=pose.x,
                y=pose.y,
                yaw=pose.yaw,
                v=state["filter"].linear_x,
                w=state["filter"].angular_z,
                battery_pct=battery_pct(state["elapsed_s"]),
                estop_state=RoverState.ARMED,
            )
            publisher.publish(message)
            writer.write(
                {
                    "seq": state["seq"],
                    "t_sent_ns": message.t_sent_ns,
                    "bytes": len(serialize_message(message)),
                    "tier_hz": state["tier_hz"],
                }
            )
            state["seq"] += 1

        def integrate() -> None:
            now_ns = events.now_ns()
            dt = (now_ns - state["last_step_ns"]) / 1e9
            state["last_step_ns"] = now_ns
            state["elapsed_s"] += dt
            state["pose"] = step(
                state["pose"], state["filter"].linear_x, state["filter"].angular_z, dt
            )

        def on_command(message: TeleopCommand) -> None:
            now_ns = events.now_ns()
            accepted = state["filter"].offer(
                now_ns=now_ns,
                seq=message.seq,
                t_sent_ns=message.t_sent_ns,
                linear_x=message.linear_x,
                angular_z=message.angular_z,
            )
            if not accepted:
                node.get_logger().warning(
                    f"discarded stale command seq={message.seq} "
                    f"age_ms={(now_ns - message.t_sent_ns) / 1e6:.1f}"
                )

        def on_set_parameters(params: list) -> SetParametersResult:
            for parameter in params:
                if parameter.name != "tier_hz":
                    continue
                value = float(parameter.value)
                if value not in TIER_CHOICES:
                    return SetParametersResult(
                        successful=False, reason=f"tier_hz must be one of {TIER_CHOICES}"
                    )
                if value != state["tier_hz"]:
                    state["tier_hz"] = value
                    old = timers["publish"]
                    old.cancel()
                    old.destroy()
                    timers["publish"] = node.create_timer(1.0 / value, publish_state)
            return SetParametersResult(successful=True)

        node.add_on_set_parameters_callback(on_set_parameters)
        node.create_subscription(
            TeleopCommand,
            COMMAND_TOPIC,
            on_command,
            profile_for(TopicClass.TELEOP, profile, COMMAND_TOPIC),
        )
        node.create_timer(1.0 / INTEGRATION_HZ, integrate)
        timers["publish"] = node.create_timer(1.0 / state["tier_hz"], publish_state)
        node.get_logger().info(
            f"sim: {INTEGRATION_HZ:g} Hz integration, telemetry tier {state['tier_hz']:g} Hz"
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
