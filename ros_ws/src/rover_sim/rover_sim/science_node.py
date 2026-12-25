"""Science sample generator node.

Publishes ``ScienceSample`` at 1 Hz: a 32768-byte payload derived from
``RL_SEED`` and the sample sequence, with a CRC-32 over it. When the
profile's budget is enabled, publishing is gated by ``ClassRateLimiter`` at
the ``science_rate_kbps`` parameter (0 = unlimited): a denied attempt is
retried shortly after, so a throttled sample waits for its tokens and the
pacing follows the limiter's arithmetic instead of the retry cadence
(64 kbit/s -> one 32 KiB sample every 4.1 s). Every accepted sample is
appended to ``science_tx.jsonl`` with its serialized size.
"""

from __future__ import annotations

import os
import time

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.serialization import serialize_message
from rover_link_common import events
from rover_link_common.budget import ClassRateLimiter, load_budget
from rover_link_common.classes import TopicClass
from rover_link_common.lifecycle import try_shutdown
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import ScienceSample

from rover_sim.science import PAYLOAD_BYTES, ScienceSource

NOMINAL_PERIOD_NS = 1_000_000_000
RETRY_PERIOD_NS = 100_000_000
TOPIC = "/rl/science/sample"


def main() -> None:
    rclpy.init()
    node = rclpy.create_node("science_node")
    writer = None
    try:
        profile = os.environ.get("RL_PROFILE")
        if not profile:
            node.get_logger().error("RL_PROFILE is not set")
            raise SystemExit(2)

        seed = int(os.environ.get("RL_SEED", "42"))
        budget = load_budget(profile)
        node.declare_parameter("science_rate_kbps", 0.0)

        limiter = None
        if budget.enabled:
            limiter = ClassRateLimiter(
                float(node.get_parameter("science_rate_kbps").value), PAYLOAD_BYTES
            )
        source = ScienceSource(seed, limiter)

        writer = events.EventWriter(events.stream_path("science_tx"))
        publisher = node.create_publisher(
            ScienceSample, TOPIC, profile_for(TopicClass.SCIENCE, profile, TOPIC)
        )
        state = {"seq": 0, "earliest_next_ns": 0}

        def publish_sample() -> None:
            # Paced by a clock that is never set, unlike the stamps.
            steady_ns = time.monotonic_ns()
            if steady_ns < state["earliest_next_ns"]:
                return
            sample = source.next_sample(state["seq"])
            if sample is None:
                state["earliest_next_ns"] = steady_ns + RETRY_PERIOD_NS
                return
            payload, checksum = sample
            now_ns = events.now_ns()
            message = ScienceSample(
                seq=state["seq"], t_sent_ns=now_ns, crc32=checksum, payload=payload
            )
            publisher.publish(message)
            writer.write(
                {
                    "seq": state["seq"],
                    "t_sent_ns": now_ns,
                    "bytes": len(serialize_message(message)),
                }
            )
            state["seq"] += 1
            state["earliest_next_ns"] = steady_ns + NOMINAL_PERIOD_NS

        def on_set_parameters(params: list) -> SetParametersResult:
            for parameter in params:
                if parameter.name != "science_rate_kbps":
                    continue
                value = float(parameter.value)
                if value < 0:
                    return SetParametersResult(
                        successful=False, reason="science_rate_kbps must be >= 0"
                    )
                if limiter is not None:
                    limiter.set_rate(value)
            return SetParametersResult(successful=True)

        node.add_on_set_parameters_callback(on_set_parameters)
        # A timer on the wall clock stands still for as long as that was set back.
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        node.create_timer(RETRY_PERIOD_NS / 1e9, publish_sample, clock=steady)
        node.get_logger().info(
            f"science: seed={seed}, budget={'enabled' if budget.enabled else 'disabled'}"
        )
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if writer is not None:
            writer.close()
        node.destroy_node()
        try_shutdown()
