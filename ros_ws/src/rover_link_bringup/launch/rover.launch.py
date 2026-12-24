"""Rover-side nodes for Rover Link.

NODES is the source of truth for this side's node list, so later workstreams
only change node bodies, not this file.
"""

from launch import LaunchDescription
from rover_link_bringup.nodes import describe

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


def generate_launch_description() -> LaunchDescription:
    return describe(NODES)
