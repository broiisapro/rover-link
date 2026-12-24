"""Rover simulator node (FR-1.5, FR-1.7 rover side).

Integrates differential-drive kinematics at 50 Hz from the latest accepted
``TeleopCommand``; commands older than 300 ms are discarded with a log line.
A link-loss watchdog zeroes the commanded velocity when no heartbeat arrives
for 500 ms and re-arms after 1.0 s of continuous healthy heartbeats; an
operator e-stop wins, arrives by ``EStop(engaged=true)`` or by any heartbeat,
whichever is first, and is only cleared by ``EStop(engaged=false)``. The base
repeats the operator state all the time, so ``EstopGate`` drops repeats and
leftovers from before the last change before they reach the watchdog: they
produce no event and no state change.

``RoverState`` is published at the current telemetry tier (parameter
``tier_hz``, 10, 5 or 2 Hz, changeable at runtime) and every published state
is logged to ``telemetry_tx.jsonl``; received heartbeats, without copies, go to
``heartbeat_rx.jsonl`` and every watchdog transition to
``estop_events.jsonl``. The integration uses wall-clock ``dt``, so delayed
ticks cannot make the simulated motion drift from real time.
"""

from __future__ import annotations

import os

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.serialization import serialize_message
from rover_link_common import events
from rover_link_common.classes import TopicClass
from rover_link_common.lifecycle import try_shutdown
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import EStop, Heartbeat, RoverState, TeleopCommand

from rover_sim.commands import CommandFilter
from rover_sim.estop_gate import EstopGate
from rover_sim.heartbeats import HeartbeatFilter
from rover_sim.kinematics import Pose, battery_pct, step
from rover_sim.watchdog import ARMED, Watchdog

INTEGRATION_HZ = 50.0
DEFAULT_TIER_HZ = 10.0
TIER_CHOICES = (10.0, 5.0, 2.0)
STATE_TOPIC = "/rl/rover/state"
COMMAND_TOPIC = "/rl/teleop/cmd"
HEARTBEAT_TOPIC = "/rl/estop/heartbeat"
ESTOP_TOPIC = "/rl/estop/cmd"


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
        watchdog = Watchdog(start_ns=events.now_ns())
        estop_gate = EstopGate()
        heartbeats = HeartbeatFilter()
        state = {
            "pose": Pose(),
            "filter": CommandFilter(),
            "elapsed_s": 0.0,
            "seq": 0,
            "tier_hz": float(node.get_parameter("tier_hz").value),
            "last_step_ns": events.now_ns(),
            "applied_v": 0.0,
            "applied_w": 0.0,
        }
        if state["tier_hz"] not in TIER_CHOICES:
            node.get_logger().error(f"tier_hz must be one of {TIER_CHOICES}")
            raise SystemExit(2)
        timers: dict[str, object] = {"publish": None}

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
            dt = (now_ns - state["last_step_ns"]) / 1e9
            state["last_step_ns"] = now_ns
            state["elapsed_s"] += dt
            watchdog.update(now_ns)
            log_estop_events()
            if watchdog.state == ARMED:
                state["applied_v"] = state["filter"].linear_x
                state["applied_w"] = state["filter"].angular_z
            else:
                state["applied_v"] = 0.0
                state["applied_w"] = 0.0
            state["pose"] = step(state["pose"], state["applied_v"], state["applied_w"], dt)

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
            if estop_gate.heartbeat(bool(message.estop_engaged), message.t_sent_ns):
                watchdog.on_estop(t_recv_ns, engaged=True)
            log_estop_events()

        def on_estop(message: EStop) -> None:
            engaged = bool(message.engaged)
            if not estop_gate.accept(engaged, message.t_sent_ns):
                return
            watchdog.on_estop(events.now_ns(), engaged)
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
                    timers["publish"] = node.create_timer(1.0 / value, publish_state)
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
        node.create_timer(1.0 / INTEGRATION_HZ, integrate)
        timers["publish"] = node.create_timer(1.0 / state["tier_hz"], publish_state)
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
