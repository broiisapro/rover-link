"""Base-side heartbeat and explicit e-stop command.

Publishes ``Heartbeat`` on ``/rl/estop/heartbeat``, ``heartbeat_hz`` times a
second and twice each when ``heartbeat_burst`` is on, and the current
``EStop`` state on ``/rl/estop/cmd`` once a second. The state is also published
immediately whenever the ``estop_engaged`` parameter changes value. The
periodic republish is what lets a late-joining rover learn the operator state
in the baseline profile, whose volatile QoS does not replay the startup
message; the rover treats a repeated identical state as a no-op.

Every heartbeat carries the state too. The command is reliable, so on a lossy
link it can wait behind retransmissions for many seconds; heartbeats don't wait,
so the rover hears about a stop with the next one that gets through.

Every publish carries the same last known ``engaged``/``reason`` pair, so a
subscriber can never observe a state that was never set.
"""

from __future__ import annotations

import math
import os
from collections.abc import Callable

import rclpy
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rover_link_common import events
from rover_link_common.classes import TopicClass
from rover_link_common.lifecycle import try_shutdown
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import EStop, Heartbeat

DEFAULT_HZ = 10.0
#: The rover stops after 500 ms of silence. At 5 Hz two lost heartbeats in a row
#: are enough for that; above 50 Hz they would compete with what they protect.
MIN_HZ = 6.0
MAX_HZ = 50.0
#: Far enough from the original that one short loss doesn't take both.
BURST_GAP_S = 0.005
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


def heartbeat_message(latch: EstopLatch, seq: int, t_sent_ns: int) -> Heartbeat:
    return Heartbeat(seq=seq, t_sent_ns=t_sent_ns, estop_engaged=latch.engaged)


def period_s(heartbeat_hz: object) -> float:
    """The time between heartbeats; ValueError for a rate the rover can't rely on."""
    number = isinstance(heartbeat_hz, (int, float)) and not isinstance(heartbeat_hz, bool)
    if not number or math.isnan(heartbeat_hz) or not MIN_HZ <= heartbeat_hz <= MAX_HZ:
        raise ValueError(
            f"heartbeat_hz must be a number from {MIN_HZ:g} to {MAX_HZ:g}, not {heartbeat_hz!r}"
        )
    return 1.0 / heartbeat_hz


class HeartbeatSender:
    """Numbers and sends heartbeats, and can send the last one again."""

    def __init__(
        self,
        publish: Callable[[Heartbeat], None],
        latch: EstopLatch,
        clock: Callable[[], int] = events.now_ns,
    ) -> None:
        self._publish = publish
        self._latch = latch
        self._clock = clock
        self._seq = 0
        self._last: Heartbeat | None = None

    def beat(self) -> None:
        self._seq += 1
        self._last = heartbeat_message(self._latch, self._seq, self._clock())
        self._publish(self._last)

    def repeat(self) -> None:
        """Send an exact copy of the last heartbeat."""
        if self._last is not None:
            self._publish(self._last)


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
        # Dynamic typing, so that both 20 and 20.0 work in a settings file.
        node.declare_parameter("heartbeat_hz", DEFAULT_HZ, ParameterDescriptor(dynamic_typing=True))
        node.declare_parameter("heartbeat_burst", False)
        fixed = {
            name: node.get_parameter(name).value for name in ("heartbeat_hz", "heartbeat_burst")
        }
        try:
            period = period_s(fixed["heartbeat_hz"])
        except ValueError as exc:
            node.get_logger().error(str(exc))
            raise SystemExit(2) from exc
        sender = HeartbeatSender(heartbeat_pub.publish, latch)

        def publish_estop() -> None:
            estop_pub.publish(estop_message(latch, events.now_ns()))

        def on_set_parameters(params: list) -> SetParametersResult:
            for parameter in params:
                if parameter.name in fixed and parameter.value != fixed[parameter.name]:
                    return SetParametersResult(
                        successful=False, reason=f"{parameter.name} is read once at startup"
                    )
            for parameter in params:
                if parameter.name != "estop_engaged":
                    continue
                if latch.update(bool(parameter.value)):
                    node.get_logger().info(
                        f"operator e-stop engaged={latch.engaged} t_ns={events.now_ns()}"
                    )
                    publish_estop()
            return SetParametersResult(successful=True)

        node.add_on_set_parameters_callback(on_set_parameters)

        def repeat() -> None:
            repeat_timer.cancel()
            sender.repeat()

        # A timer on the wall clock stands still for as long as that was set back.
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        repeat_timer = node.create_timer(BURST_GAP_S, repeat, clock=steady)
        repeat_timer.cancel()

        def beat() -> None:
            sender.beat()
            if fixed["heartbeat_burst"]:
                repeat_timer.reset()

        node.create_timer(period, beat, clock=steady)
        node.create_timer(1.0 / REPUBLISH_HZ, publish_estop, clock=steady)
        publish_estop()
        node.get_logger().info(
            f"heartbeat and e-stop command ready: {fixed['heartbeat_hz']:g} Hz, "
            f"burst {'on' if fixed['heartbeat_burst'] else 'off'}"
        )
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        try_shutdown()
