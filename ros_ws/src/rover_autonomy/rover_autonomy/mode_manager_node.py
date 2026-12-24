"""Runs the link-state machine on the rover (FR-3.2).

It watches the rover's failsafe and position, the base's answers to the rover's
link probes and the measured link quality. It announces who drives on
``/rl/autonomy/mode`` (on every change and once a second, because the topic is
best effort and the simulator stops the rover without it), publishes and logs
breadcrumbs, and drives back through Nav2's ``NavigateToPose``.

The main image has no Nav2. The node runs there too: the rover then holds
where it lost the link.

Started a second time in the same container, it holds until the operator
resumes. A file in the container's temporary folder says so; the run folder
can't, because it may be left over from an earlier start of the stack.
"""

from __future__ import annotations

import os
import tempfile
from pathlib import Path

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rover_link_common import events
from rover_link_common.classes import TopicClass
from rover_link_common.lifecycle import try_shutdown
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import (
    Breadcrumb,
    LinkMode,
    LinkProbe,
    LinkQuality,
    ResumeTeleop,
    RoverState,
)

from rover_autonomy.mode_manager import BLACKOUT_NS, HEALTHY_NS, RETURN, ModeManager
from rover_autonomy.navigator import Navigator

UPDATE_HZ = 10.0
ANNOUNCE_PERIOD_S = 1.0
STATE_TOPIC = "/rl/rover/state"
ECHO_TOPIC = "/rl/link/echo/rover"
QUALITY_TOPIC = "/rl/link/quality/rover"
RESUME_TOPIC = "/rl/autonomy/resume"
MODE_TOPIC = "/rl/autonomy/mode"
BREADCRUMB_TOPIC = "/rl/autonomy/breadcrumbs"
NAV_ACTION = "/navigate_to_pose"
GOAL_FRAME = "odom"
STARTED_FILE = "rover_mode_manager_started"


def _nav2(node: Node):
    """An action client and a goal builder, or two Nones without Nav2."""
    try:
        from nav2_msgs.action import NavigateToPose
    except ImportError:
        node.get_logger().warning("Nav2 is not installed: the rover will hold, not return")
        return None, None
    from rclpy.action import ActionClient

    def make_goal(x: float, y: float) -> NavigateToPose.Goal:
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = GOAL_FRAME
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.w = 1.0
        return goal

    return ActionClient(node, NavigateToPose, NAV_ACTION), make_goal


def _started_before(folder: Path | None = None) -> bool:
    """Whether a mode manager ran in this container already; remembers this one."""
    marker = (folder or Path(tempfile.gettempdir())) / STARTED_FILE
    before = marker.exists()
    marker.touch()
    return before


def _positive_ns(node: Node, name: str, default_ns: int) -> int:
    node.declare_parameter(name, default_ns // 1_000_000)
    value_ns = int(node.get_parameter(name).value) * 1_000_000
    if value_ns <= 0:
        node.get_logger().error(f"{name} must be above 0")
        raise SystemExit(2)
    return value_ns


def main() -> None:
    rclpy.init()
    node = rclpy.create_node("mode_manager_node")
    writers: list[events.EventWriter] = []
    try:
        profile = os.environ.get("RL_PROFILE")
        if not profile:
            node.get_logger().error("RL_PROFILE is not set")
            raise SystemExit(2)
        manager = ModeManager(
            blackout_ns=_positive_ns(node, "blackout_ms", BLACKOUT_NS),
            healthy_ns=_positive_ns(node, "healthy_ms", HEALTHY_NS),
            restarted=_started_before(),
        )

        mode_writer = events.EventWriter(events.stream_path("mode_events"))
        crumb_writer = events.EventWriter(events.stream_path("breadcrumbs"))
        writers = [mode_writer, crumb_writer]
        mode_publisher = node.create_publisher(
            LinkMode, MODE_TOPIC, profile_for(TopicClass.TELEMETRY, profile, MODE_TOPIC)
        )
        crumb_publisher = node.create_publisher(
            Breadcrumb,
            BREADCRUMB_TOPIC,
            profile_for(TopicClass.TELEMETRY, profile, BREADCRUMB_TOPIC),
        )
        announced = {"record": None}

        def announce(t_ns: int) -> None:
            if announced["record"] is not None:
                mode_publisher.publish(LinkMode(**{**announced["record"], "t_ns": t_ns}))

        def apply_changes() -> None:
            for change in manager.drain():
                x, y = change.target or (0.0, 0.0)
                record = {
                    "t_ns": change.t_ns,
                    "mode": change.mode,
                    "reason": change.reason,
                    "target_x": x,
                    "target_y": y,
                }
                announced["record"] = record
                announce(change.t_ns)
                mode_writer.write(record)
                node.get_logger().info(f"mode: {change.mode} ({change.reason})")
                if change.mode == RETURN:
                    navigator.go(change.t_ns, x, y)
                else:
                    navigator.cancel()

        def on_return_finished(reached: bool, why: str) -> None:
            # Applied by the next update, not here: this can run inside go().
            manager.on_return_finished(events.now_ns(), reached, why)

        navigator = Navigator(*_nav2(node), on_return_finished)

        def update() -> None:
            now_ns = events.now_ns()
            manager.update(now_ns)
            navigator.update(now_ns)
            apply_changes()

        def on_state(message: RoverState) -> None:
            crumb = manager.on_rover_state(
                events.now_ns(), message.estop_state, message.x, message.y
            )
            if crumb is not None:
                record = {
                    "t_ns": crumb.t_ns,
                    "x": crumb.x,
                    "y": crumb.y,
                    "rssi_dbm": crumb.rssi_dbm,
                    "probe_loss_pct": crumb.probe_loss_pct,
                }
                crumb_publisher.publish(Breadcrumb(**record))
                crumb_writer.write(record)
            apply_changes()

        def on_echo(message: LinkProbe) -> None:
            manager.on_echo(events.now_ns(), message.t_sent_ns)
            apply_changes()

        def on_quality(message: LinkQuality) -> None:
            manager.on_quality(events.now_ns(), message.rssi_dbm, message.probe_loss_pct)

        def on_resume(message: ResumeTeleop) -> None:
            if not manager.on_resume(events.now_ns(), message.t_ns, message.operator_name):
                node.get_logger().warning(
                    f"resume refused in {manager.mode}: it took "
                    f"{(events.now_ns() - message.t_ns) / 1e9:.1f} s to arrive, and the link "
                    f"must be healthy for {manager.healthy_s:g} s first"
                )
            apply_changes()

        for kind, topic, cls, callback in (
            (RoverState, STATE_TOPIC, TopicClass.TELEMETRY, on_state),
            (LinkProbe, ECHO_TOPIC, TopicClass.LINK, on_echo),
            (LinkQuality, QUALITY_TOPIC, TopicClass.LINK, on_quality),
            (ResumeTeleop, RESUME_TOPIC, TopicClass.ESTOP, on_resume),
        ):
            node.create_subscription(kind, topic, callback, profile_for(cls, profile, topic))
        # A timer on the wall clock stands still for as long as that was set back.
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        node.create_timer(1.0 / UPDATE_HZ, update, clock=steady)
        node.create_timer(ANNOUNCE_PERIOD_S, lambda: announce(events.now_ns()), clock=steady)
        node.get_logger().info("watching the link")
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for writer in writers:
            writer.close()
        node.destroy_node()
        try_shutdown()


if __name__ == "__main__":
    main()
