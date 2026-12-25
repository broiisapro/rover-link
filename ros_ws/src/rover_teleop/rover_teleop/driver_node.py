"""Base-side scripted teleop driver.

Publishes ``TeleopCommand`` at 20 Hz on ``/rl/teleop/cmd`` from a seeded drive
of ``configs/teleop_profile.yaml`` and appends every sent command to
``teleop_tx.jsonl``. One timer does both, so the publish
stream and the log cannot drift apart.

The ``teleop_profile`` parameter names the drive; empty, the default, runs the
unnamed one. While ``hold_drive`` is true the commands are zero, and setting it
to false starts the drive from its beginning.
"""

from __future__ import annotations

import os
import time

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rover_link_common import events
from rover_link_common.classes import TopicClass
from rover_link_common.lifecycle import try_shutdown
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import TeleopCommand

from rover_teleop.profile import DriveClock, expand, load_profile, loop_duration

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
        node.declare_parameter("teleop_profile", "")
        node.declare_parameter("hold_drive", False)
        drive = str(node.get_parameter("teleop_profile").value)
        try:
            spec = load_profile(drive=drive)
        except ValueError as exc:
            node.get_logger().error(str(exc))
            raise SystemExit(2) from exc
        segments = expand(spec, seed)
        writer = events.EventWriter(events.stream_path("teleop_tx"))
        publisher = node.create_publisher(
            TeleopCommand, TOPIC, profile_for(TopicClass.TELEOP, profile, TOPIC)
        )

        clock = DriveClock(
            segments,
            loop=spec.loop,
            start_ns=time.monotonic_ns(),
            held=bool(node.get_parameter("hold_drive").value),
        )
        counters = {"seq": 0}

        def publish() -> None:
            stamp_ns = events.now_ns()
            # The drive runs on a clock that is never set, unlike the stamps.
            command = clock.command(time.monotonic_ns())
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

        def on_set_parameters(params: list) -> SetParametersResult:
            for parameter in params:
                if parameter.name == "teleop_profile" and str(parameter.value) != drive:
                    return SetParametersResult(
                        successful=False, reason="teleop_profile is read once at startup"
                    )
            for parameter in params:
                if parameter.name == "hold_drive":
                    clock.set_held(bool(parameter.value), time.monotonic_ns())
                    # Time zero of the planned path, for whoever lines it up later.
                    node.get_logger().info(
                        f"hold_drive={bool(parameter.value)} t_ns={events.now_ns()}"
                    )
            return SetParametersResult(successful=True)

        node.add_on_set_parameters_callback(on_set_parameters)
        # A timer on the wall clock stands still for as long as that was set back.
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        node.create_timer(1.0 / RATE_HZ, publish, clock=steady)
        node.get_logger().info(
            f"teleop profile: {drive or 'default'}, {len(segments)} segments, "
            f"{loop_duration(segments):.1f} s {'loop' if spec.loop else 'once'}"
        )
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if writer is not None:
            writer.close()
        node.destroy_node()
        try_shutdown()
