"""Link monitor node: probes, echoes, window stats, rx bytes and RSSI (FR-1.13).

One instance runs per side. It sends probes at 10 Hz, echoes the peer's probes
unchanged, measures RTTs from the returning echoes, counts the serialized
bytes of every topic it receives from the peer, and publishes a LinkQuality
snapshot at 2 Hz. The probe/echo path runs in its own callback group so video
bytes can never delay it.

The fields of ``RssiSettings`` are this node's parameters, set in
``config/params.yaml``.
"""

from __future__ import annotations

import dataclasses
import os

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.exceptions import ParameterException
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rover_link_common import topics
from rover_link_common.bytes import ByteCounter
from rover_link_common.classes import TopicClass
from rover_link_common.events import EventWriter, now_ns, stream_path
from rover_link_common.lifecycle import try_shutdown
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import LinkProbe, LinkQuality, RoverState

from link_monitor.channel_rssi import RssiSettings, make_rssi
from link_monitor.core import PEER, MonitorCore, topics_received_from_peer

PROBE_PERIOD_S = 0.1
QUALITY_PERIOD_S = 0.5
STATE_TOPIC = "/rl/rover/state"


def declare_rssi_settings(node: Node) -> RssiSettings:
    """Declare every RSSI setting as a parameter and validate the values.

    The parameters are read-only because the model is built from them once: a
    change at run time is refused instead of silently ignored. Raises
    ``ParameterException`` for a wrong type and ``ValueError`` for a wrong value.
    """
    values = {
        field.name: node.declare_parameter(
            field.name, field.default, ParameterDescriptor(read_only=True)
        ).value
        for field in dataclasses.fields(RssiSettings)
    }
    return RssiSettings(**values)


class MonitorNode(Node):
    """The side-specific wrapper around :class:`MonitorCore`."""

    def __init__(self) -> None:
        super().__init__("monitor_node")
        self.declare_parameter("side", os.environ.get("RL_SIDE", ""))
        side = str(self.get_parameter("side").value)
        profile = os.environ.get("RL_PROFILE", "")
        if side not in PEER:
            self.get_logger().error(f"invalid side {side!r}; expected one of {PEER}")
            self.destroy_node()
            rclpy.shutdown()
            raise SystemExit(2)
        if not profile:
            self.get_logger().error("RL_PROFILE is not set")
            self.destroy_node()
            rclpy.shutdown()
            raise SystemExit(2)

        try:
            settings = declare_rssi_settings(self)
        except (ParameterException, ValueError) as exc:
            self.get_logger().error(str(exc))
            self.destroy_node()
            rclpy.shutdown()
            raise SystemExit(2) from None

        self.side = side
        self.peer = PEER[side]
        self.core = MonitorCore(side, rssi=make_rssi(settings))
        self.counter = ByteCounter()
        self._rx_totals = {cls: 0 for cls in TopicClass}
        self.writer = EventWriter(stream_path("link_quality"))

        probe_topic = f"/rl/link/probe/{side}"
        echo_topic = f"/rl/link/echo/{self.peer}"
        quality_topic = f"/rl/link/quality/{side}"
        self.probe_pub = self.create_publisher(
            LinkProbe, probe_topic, profile_for(TopicClass.LINK, profile, probe_topic)
        )
        self.echo_pub = self.create_publisher(
            LinkProbe, echo_topic, profile_for(TopicClass.LINK, profile, echo_topic)
        )
        self.quality_pub = self.create_publisher(
            LinkQuality, quality_topic, profile_for(TopicClass.LINK, profile, quality_topic)
        )

        fast_group = MutuallyExclusiveCallbackGroup()
        counting_group = MutuallyExclusiveCallbackGroup()

        logical = {
            f"/rl/link/probe/{self.peer}": self._on_peer_probe,
            f"/rl/link/echo/{self.side}": self._on_echo,
            STATE_TOPIC: self._on_rover_state,
        }
        table = topics.by_name()
        received = {
            spec.name: spec for spec in topics_received_from_peer(self.side, list(table.values()))
        }

        for name, spec in received.items():
            handler = logical.get(name, self._count_only)
            callback = self.counter.wrap(spec.cls, handler)
            group = fast_group if name in logical else counting_group
            self.create_subscription(
                topics.msg_class(spec),
                name,
                callback,
                profile_for(spec.cls, profile, name),
                callback_group=group,
            )
        for name, handler in logical.items():
            if name in received:
                continue
            spec = table[name]
            self.create_subscription(
                topics.msg_class(spec),
                name,
                handler,
                profile_for(spec.cls, profile, name),
                callback_group=fast_group,
            )

        self.create_timer(PROBE_PERIOD_S, self._send_probe, callback_group=fast_group)
        self.create_timer(QUALITY_PERIOD_S, self._publish_quality, callback_group=fast_group)
        self.get_logger().info(
            f"monitor for {side} probing {self.peer}, RSSI {self.core.rssi.source}"
        )

    def _send_probe(self) -> None:
        seq, t_sent_ns = self.core.next_probe(now_ns())
        msg = LinkProbe()
        msg.origin = self.side
        msg.seq = seq
        msg.t_sent_ns = t_sent_ns
        self.probe_pub.publish(msg)

    def _on_peer_probe(self, msg: LinkProbe) -> None:
        # Echo unchanged so the origin can compute RTT from its own t_sent_ns.
        self.echo_pub.publish(msg)

    def _on_echo(self, msg: LinkProbe) -> None:
        self.core.on_echo(int(msg.seq), int(msg.t_sent_ns), now_ns())

    def _on_rover_state(self, msg: RoverState) -> None:
        self.core.on_rover_state(msg.x, msg.y)

    def _count_only(self, _msg) -> None:
        """Byte accounting only; ByteCounter.wrap already did the counting."""

    def _account_rx_bytes(self, t_ns: int) -> None:
        """Feed per-class byte deltas into the sliding window."""
        totals = self.counter.snapshot()
        for cls in TopicClass:
            delta = totals[cls] - self._rx_totals[cls]
            self.core.add_rx_bytes(delta, t_ns)
            self._rx_totals[cls] = totals[cls]

    def _publish_quality(self) -> None:
        t_ns = now_ns()
        self._account_rx_bytes(t_ns)
        sample = self.core.quality(t_ns)
        msg = LinkQuality()
        msg.side = sample.side
        msg.t_ns = sample.t_ns
        msg.window_s = float(sample.window_s)
        msg.rtt_p50_ms = float(sample.rtt_p50_ms)
        msg.rtt_p95_ms = float(sample.rtt_p95_ms)
        msg.probe_loss_pct = float(sample.probe_loss_pct)
        msg.rx_kbps = float(sample.rx_kbps)
        msg.rssi_dbm = float(sample.rssi_dbm)
        msg.rssi_source = sample.rssi_source
        self.quality_pub.publish(msg)
        self.writer.write(sample.record())

    def close(self) -> None:
        self.writer.close()


def main() -> None:
    rclpy.init()
    node: MonitorNode | None = None
    executor: MultiThreadedExecutor | None = None
    try:
        node = MonitorNode()
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.close()
            node.destroy_node()
        try_shutdown()


if __name__ == "__main__":
    main()
