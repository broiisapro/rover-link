"""Turns a launch file's NODES table into launch actions."""

from __future__ import annotations

import os
from collections.abc import Iterable

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

from rover_link_bringup.overrides import override_file


def _node(entry: dict, override: str | None) -> Node:
    package = entry["package"]
    executable = entry["executable"]
    # Order matters. rclpy applies every section that matches a node in the
    # order the sections first appear. The packages' own files use the `/**`
    # wildcard, so a section in a later file wins, by node name or wildcard.
    parameters = [os.path.join(get_package_share_directory(package), "config", "params.yaml")]
    if override is not None:
        parameters.append(override)
    if "side" in entry:
        parameters.append({"side": entry["side"]})
    return Node(
        package=package,
        executable=executable,
        name=entry.get("name", executable),
        output="screen",
        parameters=parameters,
    )


def describe(nodes: Iterable[dict]) -> LaunchDescription:
    """Build the launch description, with this run's settings if there are any."""
    override = override_file()
    return LaunchDescription([_node(entry, override) for entry in nodes])
