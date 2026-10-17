"""Rover-side nodes for Rover Link.

NODES is the source of truth for this side's node list, so later workstreams
only change node bodies, not this file.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

NODES = (
    {"package": "rover_sim", "executable": "sim_node"},
    {"package": "rover_sim", "executable": "science_node"},
    {"package": "rover_teleop", "executable": "teleop_receiver_node"},
    {"package": "rover_video", "executable": "encoder_node"},
    {
        "package": "link_monitor",
        "executable": "monitor_node",
        "name": "link_monitor_rover",
        "side": "rover",
    },
    {"package": "link_governor", "executable": "governor_node"},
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
