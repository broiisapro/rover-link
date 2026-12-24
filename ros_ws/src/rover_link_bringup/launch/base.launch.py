"""Base-side nodes for Rover Link.

NODES is the source of truth for this side's node list, so later workstreams
only change node bodies, not this file.
"""

from launch import LaunchDescription
from rover_link_bringup.nodes import describe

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


def generate_launch_description() -> LaunchDescription:
    return describe(NODES)
