"""Base-side Rerun dashboard node (FR-1.21).

Subscribes to every topic base receives per ``configs/topics.yaml`` and logs
the 12 required entities through :mod:`rover_dashboard.mapping`, with QoS from
the shared profile. Sinks come from ``RL_RERUN_MODE`` / ``RL_RERUN_URL`` /
``RL_RERUN_FILE``. Logging happens on the DashboardLogger worker thread, so
ROS callbacks never block on Rerun.
"""

from __future__ import annotations

import os
from collections.abc import Callable, Mapping
from pathlib import Path
from typing import Any

import rclpy
import rerun as rr
from rclpy.executors import ExternalShutdownException
from rover_link_common import topics
from rover_link_common.events import now_ns
from rover_link_common.lifecycle import try_shutdown
from rover_link_common.qos import profile_for

from rover_dashboard.blueprint import blueprint
from rover_dashboard.mapping import DashboardLogger

DEFAULT_RERUN_URL = "rerun+http://host.docker.internal:9876/proxy"
VALID_MODES = ("connect", "save", "both", "off")


def resolve_settings(environ: Mapping[str, str]) -> tuple[str, str, str]:
    """Resolve (mode, url, file) from the environment.

    In save/both modes an unset ``RL_RERUN_FILE`` defaults to
    ``$RL_RUN_DIR/<side>/dashboard.rrd``, following the run-directory layout.
    """
    mode = (environ.get("RL_RERUN_MODE") or "save").strip().lower()
    if mode not in VALID_MODES:
        raise ValueError(f"RL_RERUN_MODE must be one of {', '.join(VALID_MODES)}, not {mode!r}")
    url = environ.get("RL_RERUN_URL") or DEFAULT_RERUN_URL
    file = (environ.get("RL_RERUN_FILE") or "").strip()
    if mode in ("save", "both") and not file:
        run_dir = (environ.get("RL_RUN_DIR") or "").strip()
        if not run_dir:
            raise ValueError(
                "RL_RERUN_MODE is save/both but neither RL_RERUN_FILE nor RL_RUN_DIR is set"
            )
        side = (environ.get("RL_SIDE") or "base").strip() or "base"
        file = str(Path(run_dir) / side / "dashboard.rrd")
    return mode, url, file


def build_sinks(mode: str, url: str, file: str) -> list[Any]:
    """The Rerun sinks selected by the mode (empty for ``off``)."""
    if mode == "off":
        return []
    sinks: list[Any] = []
    if mode in ("connect", "both"):
        sinks.append(rr.GrpcSink(url))
    if mode in ("save", "both"):
        Path(file).parent.mkdir(parents=True, exist_ok=True)
        sinks.append(rr.FileSink(file))
    return sinks


def _callback(logger: DashboardLogger, topic: str, cls: str) -> Callable[[Any], None]:
    def on_message(message: Any) -> None:
        logger.submit(topic, cls, message, now_ns())

    return on_message


def main() -> None:
    rclpy.init()
    node = rclpy.create_node("dashboard_node")
    stream = None
    logger = None
    try:
        profile = os.environ.get("RL_PROFILE", "tuned")
        mode, url, file = resolve_settings(os.environ)
        stream = rr.RecordingStream("rover-link-dashboard")
        stream.set_sinks(*build_sinks(mode, url, file), default_blueprint=blueprint())

        logger = DashboardLogger(stream)
        subscriptions = 0
        for spec in topics.load():
            if "base" not in spec.sub:
                continue
            node.create_subscription(
                topics.msg_class(spec),
                spec.name,
                _callback(logger, spec.name, spec.cls.value),
                profile_for(spec.cls, profile, spec.name),
            )
            subscriptions += 1
        node.get_logger().info(
            f"dashboard: mode={mode} subscriptions={subscriptions} profile={profile}"
        )

        logger.start()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if logger is not None:
            logger.stop()
            if logger.dropped or logger.errors:
                node.get_logger().warning(
                    f"dashboard: dropped={logger.dropped} errors={logger.errors}"
                )
        if stream is not None:
            stream.disconnect()
        node.destroy_node()
        try_shutdown()


if __name__ == "__main__":
    main()
