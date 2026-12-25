"""Rover-side bandwidth governor node.

Every second the governor folds the latest receiver report and link-quality
sample into a capacity estimate, allocates the budget, drives the ABR and
publishes ``BudgetAllocation`` / ``BitrateCommand``. Until the first report
and link sample arrive it republishes the conservative startup decision at a
fast rate, so the encoder never sits at its own 2000 kbit/s default on the
tuned profile. It also pushes the telemetry tier to ``/sim_node`` and the
science rate to ``/science_node`` through an rclpy parameter client; absent
nodes are logged once and retried on later ticks. On the baseline profile the
governor stays passive: no allocation, no bitrate commands, no parameter
writes.

On a profile with two radios the node also publishes ``VideoMode``: on every
change, and once a second so that a restarted encoder learns it. The first one
waits for the health of the radios, because a governor that restarts during an
outage must not ask for full video. Changes are logged to ``video_mode.jsonl``.

The fields of ``GovernorSettings`` are this node's parameters, set in
``config/params.yaml``.
"""

from __future__ import annotations

import dataclasses
import os
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.exceptions import ParameterException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rover_link_common.budget import load_budget
from rover_link_common.classes import TopicClass
from rover_link_common.events import EventWriter, now_ns, stream_path
from rover_link_common.lifecycle import try_shutdown
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import (
    BitrateCommand,
    BudgetAllocation,
    LinkQuality,
    RadioHealth,
    ReceiverReport,
    ScienceSample,
    VideoMode,
)

from link_governor.capacity import load_capacity_config
from link_governor.governor import GovernorCore, GovernorRunner
from link_governor.settings import GovernorSettings
from link_governor.ticks import TICK_S

ALLOCATION_TOPIC = "/rl/budget/allocation"
BITRATE_TOPIC = "/rl/video/bitrate_cmd"
QUALITY_TOPIC = "/rl/link/quality/rover"
REPORT_TOPIC = "/rl/video/receiver_report"
BASE_QUALITY_TOPIC = "/rl/link/quality/base"
SCIENCE_TOPIC = "/rl/science/sample"
RADIO_HEALTH_TOPIC = "/rl/link/radio_health"
MODE_TOPIC = "/rl/video/mode"
MODE_LOG = "video_mode"
TICK_PERIOD_S = TICK_S
STARTUP_PERIOD_S = 0.2
# Without a link monitor the mode is published after this many seconds: the
# stack counts as ready only once every topic has had a message.
MODE_WAIT_TICKS = 3
SIM_NODE = "sim_node"
SCIENCE_NODE = "science_node"


class RosGovernorPublisher:
    """BudgetAllocation and BitrateCommand publishers."""

    def __init__(self, node: Node, profile: str) -> None:
        self._allocation_pub = node.create_publisher(
            BudgetAllocation,
            ALLOCATION_TOPIC,
            profile_for(TopicClass.LINK, profile, ALLOCATION_TOPIC),
        )
        self._bitrate_pub = node.create_publisher(
            BitrateCommand,
            BITRATE_TOPIC,
            profile_for(TopicClass.LINK, profile, BITRATE_TOPIC),
        )

    def publish_allocation(
        self, capacity_kbps: float, allocation: dict[TopicClass, float], t_ns: int
    ) -> None:
        msg = BudgetAllocation()
        msg.t_ns = int(t_ns)
        msg.capacity_kbps = float(capacity_kbps)
        msg.classes = [cls.value for cls in TopicClass]
        msg.kbps = [float(allocation[cls]) for cls in TopicClass]
        self._allocation_pub.publish(msg)

    def publish_bitrate(self, bitrate_kbps: int, reason: str) -> None:
        msg = BitrateCommand()
        msg.bitrate_kbps = int(bitrate_kbps)
        msg.reason = reason
        self._bitrate_pub.publish(msg)


def steady_clock() -> Clock:
    """For timers: one on the wall clock stands still for as long as that was set back."""
    return Clock(clock_type=ClockType.STEADY_TIME)


class RosParameterSink:
    """Sets one parameter on one remote node, retrying until it is accepted.

    A missing node, a node without the parameter declared yet (the foundation
    stubs) or a transport error leaves the request pending and a periodic
    timer retries it, so the value lands as soon as the target node is ready.
    """

    def __init__(self, node: Node, remote_name: str, log=None, retry_period_s: float = 5.0) -> None:
        self.remote_name = remote_name
        self._client = AsyncParameterClient(node, remote_name)
        self._log = log
        self._pending: tuple[str, float] | None = None
        self._logged_failure = False
        node.create_timer(retry_period_s, self._retry, clock=steady_clock())

    def ready(self) -> bool:
        return self._client.services_are_ready()

    def set(self, name: str, value: float) -> None:
        self._pending = (name, float(value))
        self._send(name, float(value))

    def _retry(self) -> None:
        if self._pending is not None:
            self._send(*self._pending)

    def _send(self, name: str, value: float) -> None:
        if not self.ready():
            return
        future = self._client.set_parameters([Parameter(name, value=value)])

        def on_done(done_future, parameter_name: str = name) -> None:
            try:
                response = done_future.result()
            except Exception as exc:
                self._report_failure(parameter_name, str(exc))
                return
            for result in response.results:
                if not result.successful:
                    self._report_failure(parameter_name, result.reason or "rejected")
                    return
            if self._pending == (parameter_name, value):
                self._pending = None
            self._logged_failure = False

        future.add_done_callback(on_done)

    def _report_failure(self, name: str, detail: str) -> None:
        if self._log is not None and not self._logged_failure:
            self._log(f"parameter {name} on {self.remote_name} not accepted yet: {detail}")
            self._logged_failure = True


def declare_settings(node: Node) -> GovernorSettings:
    """Declare every governor setting as a parameter and validate the values.

    The parameters are read-only because the controllers are built from them
    once: a change at run time is refused instead of silently ignored. Raises
    ``ParameterException`` for a wrong type and ``ValueError`` for a wrong value.
    """
    values = {
        field.name: node.declare_parameter(
            field.name, field.default, ParameterDescriptor(read_only=True)
        ).value
        for field in dataclasses.fields(GovernorSettings)
    }
    return GovernorSettings(**values)


class GovernorNode(Node):
    """The ROS wrapper around :class:`GovernorRunner`."""

    def __init__(self) -> None:
        super().__init__("governor_node")
        profile = os.environ.get("RL_PROFILE", "")
        if not profile:
            self.get_logger().error("RL_PROFILE is not set")
            self.destroy_node()
            rclpy.shutdown()
            raise SystemExit(2)

        try:
            settings = declare_settings(self)
            cfg = load_budget(profile)
            capacity_cfg = load_capacity_config(profile)
        except (ParameterException, ValueError) as exc:
            self.get_logger().error(str(exc))
            self.destroy_node()
            rclpy.shutdown()
            raise SystemExit(2) from None

        logger = self.get_logger()
        self.runner = GovernorRunner(
            GovernorCore(cfg, capacity_cfg=capacity_cfg, settings=settings),
            RosGovernorPublisher(self, profile),
            RosParameterSink(self, SIM_NODE, logger.warning),
            RosParameterSink(self, SCIENCE_NODE, logger.warning),
            log=logger.warning,
        )
        self._report: ReceiverReport | None = None
        self._link: LinkQuality | None = None
        self._report_s: float | None = None

        steady = steady_clock()
        qos = profile_for(TopicClass.LINK, profile)
        self.create_subscription(ReceiverReport, REPORT_TOPIC, self._on_report, qos)
        self.create_subscription(LinkQuality, QUALITY_TOPIC, self._on_link, qos)
        if self.runner.core.science is not None:
            self.create_subscription(
                ScienceSample,
                SCIENCE_TOPIC,
                self._on_science,
                profile_for(TopicClass.SCIENCE, profile, SCIENCE_TOPIC),
            )
            # topics.yaml lists only the base as a reader of this topic: the
            # readiness check waits for every listed one, and with the setting
            # off nobody on the rover reads it.
            self.create_subscription(LinkQuality, BASE_QUALITY_TOPIC, self._on_base_link, qos)
        self._mode_writer: EventWriter | None = None
        if self.runner.core.failover is not None:
            self._mode_pub = self.create_publisher(
                VideoMode, MODE_TOPIC, profile_for(TopicClass.LINK, profile, MODE_TOPIC)
            )
            self._mode_writer = EventWriter(stream_path(MODE_LOG))
            self._mode_ticks = 0
            self._mode_known = False
            self.create_subscription(
                RadioHealth,
                RADIO_HEALTH_TOPIC,
                self._on_radio_health,
                profile_for(TopicClass.LINK, profile, RADIO_HEALTH_TOPIC),
            )
            self.create_timer(TICK_PERIOD_S, self._mode_tick, clock=steady)
        self.create_timer(TICK_PERIOD_S, self._tick, clock=steady)

        # The encoder starts from its own parameter default, and the first
        # regular tick cannot run until a receiver report and a link sample
        # exist. Publish the conservative start now and keep republishing it
        # at a fast rate until that tick, so the stream never runs at the old
        # 2000 kbit/s default on the tuned profile.
        self._started = False
        self.runner.publish_startup(now_s=time.monotonic(), t_ns=now_ns())
        self._startup_timer = self.create_timer(STARTUP_PERIOD_S, self._startup_tick, clock=steady)

        if cfg.enabled:
            logger.info("governor active with the tuned budget")
            if settings.loss_aware:
                logger.info(
                    "loss-aware mode on, video leaves "
                    f"{settings.reliable_headroom_frac:.0%} of the capacity free"
                )
            if settings.science_floor:
                logger.info("science reserve is held while science has data waiting")
        else:
            logger.info("budget disabled (baseline): governor stays passive")

    def _startup_tick(self) -> None:
        if self._started:
            return
        self.runner.publish_startup(now_s=time.monotonic(), t_ns=now_ns())

    def _on_report(self, msg: ReceiverReport) -> None:
        self._report = msg
        self._report_s = time.monotonic()

    def _on_link(self, msg: LinkQuality) -> None:
        self._link = msg

    def _on_science(self, msg: ScienceSample) -> None:
        now_s = time.monotonic()
        # Both stamps are this machine's wall clock; only their difference is used.
        age_s = (now_ns() - msg.t_sent_ns) / 1e9
        self.runner.core.science.note_sample(len(msg.payload), now_s - age_s, now_s)

    def _on_base_link(self, msg: LinkQuality) -> None:
        self.runner.core.science.note_arrivals(float(msg.rx_kbps), time.monotonic())

    def _on_radio_health(self, msg: RadioHealth) -> None:
        failover = self.runner.core.failover
        # Both stamps are the monitor's. After its clock was set back the last
        # answer lies ahead, and the monitor calls the radio down until the next.
        silent_s = abs(msg.t_ns - msg.last_reply_ns) / 1e9 if msg.last_reply_ns else None
        changed = failover.on_health(
            str(msg.radio), bool(msg.up), float(msg.rtt_ms), time.monotonic(), silent_s
        )
        if changed or (failover.heard and not self._mode_known):
            self._publish_mode(log=True)

    def _mode_tick(self) -> None:
        self._mode_ticks += 1
        changed = self.runner.core.failover.check(time.monotonic())
        if changed or self._mode_known:
            self._publish_mode(log=changed)
        elif self._mode_ticks >= MODE_WAIT_TICKS:
            self._publish_mode(log=True)

    def _publish_mode(self, log: bool = False) -> None:
        failover = self.runner.core.failover
        self._mode_known = True
        t_ns = now_ns()
        msg = VideoMode()
        msg.t_ns = int(t_ns)
        msg.mode = failover.mode
        msg.reason = failover.reason
        self._mode_pub.publish(msg)
        if log:
            self._mode_writer.write(
                {"t_ns": int(t_ns), "mode": failover.mode, "reason": failover.reason}
            )
            self.get_logger().info(f"video mode {failover.mode}: {failover.reason}")

    def close_log(self) -> None:
        if self._mode_writer is not None:
            self._mode_writer.close()

    def _tick(self) -> None:
        if self._report is None or self._link is None:
            return
        self._started = True
        if self._startup_timer is not None:
            self._startup_timer.cancel()
            self._startup_timer = None
        now_s = time.monotonic()
        # The governor ticks on a timer and reuses the last report, so it has
        # to measure how old that report is: a silent receiver is a congestion
        # signal, not a reason to hold the last estimate.
        age_s = 0.0 if self._report_s is None else now_s - self._report_s
        self.runner.tick(self._report, self._link, now_s, now_ns(), report_age_s=age_s)


def main() -> None:
    rclpy.init()
    node: GovernorNode | None = None
    try:
        node = GovernorNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close_log()
            node.destroy_node()
        try_shutdown()


if __name__ == "__main__":
    main()
