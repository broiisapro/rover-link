"""Give control back to the operator after the rover drove itself.

::

    ros2 run rover_teleop resume_node --ros-args -p operator_name:=alex

Sends one ``ResumeTeleop`` and waits for the rover's answer. The rover refuses
it until the link has been healthy for 2 s. A refused resume is not sent again:
the operator decides when control changes hands, so they run this once more.

Exit code 0: the operator has control. 1: they don't, and the output says why.
"""

from __future__ import annotations

import os
import time
from collections.abc import Callable

import rclpy
from rclpy.executors import ExternalShutdownException
from rover_link_common import events
from rover_link_common.classes import TopicClass
from rover_link_common.lifecycle import try_shutdown
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import LinkMode, ResumeTeleop

MODE_TOPIC = "/rl/autonomy/mode"
RESUME_TOPIC = "/rl/autonomy/resume"
TELEOP = "TELEOP"
#: The mode is repeated every second, best effort; the link may lose some.
HEAR_MODE_S = 10.0
FIND_ROVER_S = 10.0
#: Longer than the rover accepts a resume that is late (MAX_RESUME_AGE_NS).
ANSWER_S = 5.0


def main() -> None:
    rclpy.init()
    node = rclpy.create_node("resume_node")
    code = 1
    try:
        profile = os.environ.get("RL_PROFILE")
        if not profile:
            node.get_logger().error("RL_PROFILE is not set")
            raise SystemExit(2)
        node.declare_parameter("operator_name", "")
        name = str(node.get_parameter("operator_name").value)
        heard: dict[str, LinkMode | None] = {"mode": None}
        node.create_subscription(
            LinkMode,
            MODE_TOPIC,
            lambda message: heard.update(mode=message),
            profile_for(TopicClass.TELEMETRY, profile, MODE_TOPIC),
        )
        # Not latched, so a rover that isn't connected yet would never get it.
        publisher = node.create_publisher(
            ResumeTeleop, RESUME_TOPIC, profile_for(TopicClass.ESTOP, profile, RESUME_TOPIC)
        )

        def wait(condition: Callable[[], bool], seconds: float) -> bool:
            deadline = time.monotonic() + seconds
            while not condition() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            return condition()

        def in_teleop() -> bool:
            return heard["mode"] is not None and heard["mode"].mode == TELEOP

        if not wait(lambda: heard["mode"] is not None, HEAR_MODE_S):
            print("NOT RESUMED: the rover announces no mode; is the link up?")
        elif in_teleop():
            print("The operator already has control")
            code = 0
        elif not wait(lambda: publisher.get_subscription_count() > 0, FIND_ROVER_S):
            print("NOT RESUMED: the rover does not listen for a resume")
        else:
            publisher.publish(ResumeTeleop(t_ns=events.now_ns(), operator_name=name))
            if wait(in_teleop, ANSWER_S):
                print("RESUMED: the operator has control")
                code = 0
            else:
                last = heard["mode"]
                print(
                    f"NOT RESUMED: the rover stays in {last.mode} ({last.reason}). "
                    "The link must have been healthy for 2 s. After a long outage it can "
                    "take up to a minute more until a resume gets through. Run this again."
                )
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        try_shutdown()
    raise SystemExit(code)


if __name__ == "__main__":
    main()
