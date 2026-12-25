"""Rover simulator node.

Integrates differential-drive kinematics at 50 Hz from the latest accepted
``TeleopCommand``; commands older than 300 ms, or sent before the one already
accepted, are discarded with a log line.
A link-loss watchdog zeroes the commanded velocity when no heartbeat arrives
for 500 ms and re-arms after 1.0 s of continuous healthy heartbeats; an
operator e-stop wins, arrives by ``EStop(engaged=true)`` or by any heartbeat,
whichever is first, and is only cleared by ``EStop(engaged=false)``. The base
repeats the operator state all the time, so ``EstopGate`` drops repeats and
leftovers from before the last change before they reach the watchdog: they
produce no event and no state change.

The operator is one of two possible drivers. When the mode manager announces
``AUTONOMY_RETURN``, Nav2's ``/cmd_vel_nav`` drives instead, and in every other
mode but ``TELEOP`` nobody does; ``drive_source.py`` has the rules. Nav2 gets the
position from ``/odom`` and the ``odom -> base_link`` transform.

``RoverState`` is published at the current telemetry tier (parameter
``tier_hz``, 10, 5 or 2 Hz, changeable at runtime) and every published state
is logged to ``telemetry_tx.jsonl``; received heartbeats, without copies, go to
``heartbeat_rx.jsonl`` and every watchdog transition to
``estop_events.jsonl``. The integration uses wall-clock ``dt``, so delayed
ticks cannot make the simulated motion drift from real time; only a pause of
more than ``MAX_STEP_S`` is cut short.

The rover starts with the failsafe engaged and may drive after the first second
of heartbeats, also when only this node was restarted.
"""

from __future__ import annotations

import os
import time

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.serialization import serialize_message
from rover_link_common import events
from rover_link_common.classes import TopicClass
from rover_link_common.lifecycle import try_shutdown
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import EStop, Heartbeat, LinkMode, RoverState, TeleopCommand

from rover_sim.commands import DEFAULT_TIMEOUT_NS, CommandFilter
from rover_sim.drive_source import DriveSource
from rover_sim.estop_gate import INITIAL_REASON, EstopGate
from rover_sim.heartbeats import HeartbeatFilter
from rover_sim.kinematics import Pose, battery_pct, step, step_s
from rover_sim.odometry import OdometryPublisher
from rover_sim.watchdog import Watchdog

INTEGRATION_HZ = 50.0
DEFAULT_TIER_HZ = 10.0
TIER_CHOICES = (10.0, 5.0, 2.0)
STATE_TOPIC = "/rl/rover/state"
COMMAND_TOPIC = "/rl/teleop/cmd"
HEARTBEAT_TOPIC = "/rl/estop/heartbeat"
ESTOP_TOPIC = "/rl/estop/cmd"
MODE_TOPIC = "/rl/autonomy/mode"
NAV_TOPIC = "/cmd_vel_nav"


def main() -> None:
    rclpy.init()
    node = rclpy.create_node("sim_node")
    writers: list[events.EventWriter] = []
    try:
        profile = os.environ.get("RL_PROFILE")
        if not profile:
            node.get_logger().error("RL_PROFILE is not set")
            raise SystemExit(2)

        telemetry_writer = events.EventWriter(events.stream_path("telemetry_tx"))
        heartbeat_writer = events.EventWriter(events.stream_path("heartbeat_rx"))
        estop_writer = events.EventWriter(events.stream_path("estop_events"))
        writers = [telemetry_writer, heartbeat_writer, estop_writer]

        publisher = node.create_publisher(
            RoverState, STATE_TOPIC, profile_for(TopicClass.TELEMETRY, profile, STATE_TOPIC)
        )

        node.declare_parameter("tier_hz", DEFAULT_TIER_HZ)
        node.declare_parameter("cmd_timeout_ms", DEFAULT_TIMEOUT_NS // 1_000_000)
        cmd_timeout_ns = int(node.get_parameter("cmd_timeout_ms").value) * 1_000_000
        if cmd_timeout_ns < 0:
            node.get_logger().error("cmd_timeout_ms must be 0 (no limit) or more")
            raise SystemExit(2)
        watchdog = Watchdog.starting(events.now_ns())
        estop_gate = EstopGate()
        heartbeats = HeartbeatFilter()
        drive = DriveSource()
        odometry = OdometryPublisher(node)
        state = {
            "pose": Pose(),
            "filter": CommandFilter(timeout_ns=cmd_timeout_ns),
            "elapsed_s": 0.0,
            "seq": 0,
            "tier_hz": float(node.get_parameter("tier_hz").value),
            "last_step_ns": time.monotonic_ns(),
            "applied_v": 0.0,
            "applied_w": 0.0,
        }
        if state["tier_hz"] not in TIER_CHOICES:
            node.get_logger().error(f"tier_hz must be one of {TIER_CHOICES}")
            raise SystemExit(2)
        timers: dict[str, object] = {"publish": None}
        # A timer on the wall clock stands still for as long as that was set back.
        steady = Clock(clock_type=ClockType.STEADY_TIME)

        def log_estop_events() -> None:
            for name, t_ns in watchdog.drain_events():
                estop_writer.write({"event": name, "t_ns": t_ns})
                node.get_logger().info(f"estop event: {name}")

        def publish_state() -> None:
            pose = state["pose"]
            message = RoverState(
                seq=state["seq"],
                t_sent_ns=events.now_ns(),
                x=pose.x,
                y=pose.y,
                yaw=pose.yaw,
                v=state["applied_v"],
                w=state["applied_w"],
                battery_pct=battery_pct(state["elapsed_s"]),
                estop_state=watchdog.state,
            )
            publisher.publish(message)
            telemetry_writer.write(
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
            # Motion takes the time that passed, whatever happens to the wall clock.
            step_ns = time.monotonic_ns()
            dt = step_s(state["last_step_ns"], step_ns)
            state["elapsed_s"] += (step_ns - state["last_step_ns"]) / 1e9
            state["last_step_ns"] = step_ns
            watchdog.update(now_ns)
            log_estop_events()
            teleop = state["filter"].velocity(now_ns)
            state["applied_v"], state["applied_w"] = drive.velocity(now_ns, watchdog.state, teleop)
            state["pose"] = step(state["pose"], state["applied_v"], state["applied_w"], dt)
            odometry.publish(state["pose"], state["applied_v"], state["applied_w"])

        def on_mode(message: LinkMode) -> None:
            before = drive.mode
            if drive.on_mode(events.now_ns(), message.mode):
                # Nothing sent before control was given back may drive the rover.
                state["filter"] = CommandFilter(
                    timeout_ns=cmd_timeout_ns, not_before_ns=events.now_ns()
                )
            if drive.mode != before:
                node.get_logger().info(f"mode: {before} -> {drive.mode}")

        def on_nav(message: Twist) -> None:
            drive.on_nav(events.now_ns(), message.linear.x, message.angular.z)

        def on_command(message: TeleopCommand) -> None:
            if not drive.takes_teleop:
                return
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
                    f"discarded stale, overtaken or impossible command seq={message.seq} "
                    f"age_ms={(now_ns - message.t_sent_ns) / 1e6:.1f} "
                    f"v={message.linear_x:g} w={message.angular_z:g}"
                )

        def on_heartbeat(message: Heartbeat) -> None:
            t_recv_ns = events.now_ns()
            if not heartbeats.is_new(message.seq, message.t_sent_ns):
                return
            heartbeat_writer.write(
                {
                    "seq": message.seq,
                    "t_sent_ns": message.t_sent_ns,
                    "t_recv_ns": t_recv_ns,
                }
            )
            watchdog.on_heartbeat(t_recv_ns)
            if estop_gate.heartbeat(bool(message.estop_engaged), message.t_sent_ns, t_recv_ns):
                watchdog.on_estop(t_recv_ns, engaged=True)
                drive.on_stop()
            log_estop_events()

        def on_estop(message: EStop) -> None:
            engaged = bool(message.engaged)
            initial = message.reason == INITIAL_REASON
            if not estop_gate.accept(engaged, message.t_sent_ns, initial=initial):
                return
            watchdog.on_estop(events.now_ns(), engaged)
            if engaged:
                drive.on_stop()
            log_estop_events()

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
                    timers["publish"] = node.create_timer(1.0 / value, publish_state, clock=steady)
            return SetParametersResult(successful=True)

        node.add_on_set_parameters_callback(on_set_parameters)
        node.create_subscription(
            TeleopCommand,
            COMMAND_TOPIC,
            on_command,
            profile_for(TopicClass.TELEOP, profile, COMMAND_TOPIC),
        )
        node.create_subscription(
            Heartbeat,
            HEARTBEAT_TOPIC,
            on_heartbeat,
            profile_for(TopicClass.ESTOP, profile, HEARTBEAT_TOPIC),
        )
        node.create_subscription(
            EStop,
            ESTOP_TOPIC,
            on_estop,
            profile_for(TopicClass.ESTOP, profile, ESTOP_TOPIC),
        )
        node.create_subscription(
            LinkMode, MODE_TOPIC, on_mode, profile_for(TopicClass.TELEMETRY, profile, MODE_TOPIC)
        )
        node.create_subscription(Twist, NAV_TOPIC, on_nav, 1)
        node.create_timer(1.0 / INTEGRATION_HZ, integrate, clock=steady)
        timers["publish"] = node.create_timer(1.0 / state["tier_hz"], publish_state, clock=steady)
        node.get_logger().info(
            f"sim: {INTEGRATION_HZ:g} Hz integration, telemetry tier {state['tier_hz']:g} Hz"
        )
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for writer in writers:
            writer.close()
        node.destroy_node()
        try_shutdown()
