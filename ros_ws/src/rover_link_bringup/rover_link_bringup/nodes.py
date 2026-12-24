"""Turns a launch file's NODES table into launch actions."""

from __future__ import annotations

import os
import runpy
from collections.abc import Iterable
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from rover_link_common import topics

from rover_link_bringup.overrides import override_file


def _name(entry: dict) -> str:
    return entry.get("name", entry["executable"])


def known_nodes() -> set[str]:
    """Every node a settings file may name.

    Those of both launch files, and those the topic table lists as publishers,
    because an overlay can start more nodes than the two launch files do.
    """
    names = {spec.pub_node.split("/")[-1] for spec in topics.load()}
    names.discard("monitor_node")  # it runs under a name for each side
    folder = Path(get_package_share_directory("rover_link_bringup")) / "launch"
    for path in folder.glob("*.launch.py"):
        names |= {_name(entry) for entry in runpy.run_path(str(path))["NODES"]}
    return names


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
        name=_name(entry),
        output="screen",
        parameters=parameters,
    )


def describe(nodes: Iterable[dict]) -> LaunchDescription:
    """Build the launch description, with this run's settings if there are any."""
    override = override_file(known=known_nodes())
    return LaunchDescription([_node(entry, override) for entry in nodes])
