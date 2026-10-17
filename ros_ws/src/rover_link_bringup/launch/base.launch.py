"""Base-side nodes for Rover Link.

NODES is the source of truth for this side's node list, so later workstreams
only change node bodies, not this file.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

NODES = (
    {"package": "rover_teleop", "executable": "driver_node"},
    {"package": "rover_teleop", "executable": "heartbeat_node"},
    {"package": "rover_teleop", "executable": "base_logger_node"},
    {"package": "rover_video", "executable": "video_receiver_node"},
    {
        "package": "link_monitor",
        "executable": "monitor_node",
        "name": "link_monitor_base",
        "side": "base",
    },
    {"package": "rover_dashboard", "executable": "dashboard_node"},
)


def _node(entry: dict) -> Node:
    package = entry["package"]
    executable = entry["executable"]
    parameters = [os.path.join(get_package_share_directory(package), "config", "params.yaml")]
    if "side" in entry:
        parameters.append({"side": entry["side"]})
    return Node(
        package=package,
        executable=executable,
        name=entry.get("name", executable),
        output="screen",
        parameters=parameters,
    )


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([_node(entry) for entry in NODES])
