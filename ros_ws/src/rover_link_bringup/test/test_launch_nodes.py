"""Both launch files must list exactly the nodes of their side."""

import importlib.util
from pathlib import Path

from launch_ros.actions import Node

ROVER_NODES = {
    ("rover_sim", "sim_node", "sim_node", None),
    ("rover_sim", "science_node", "science_node", None),
    ("rover_teleop", "teleop_receiver_node", "teleop_receiver_node", None),
    ("rover_video", "encoder_node", "encoder_node", None),
    ("link_monitor", "monitor_node", "link_monitor_rover", "rover"),
    ("link_governor", "governor_node", "governor_node", None),
}

BASE_NODES = {
    ("rover_teleop", "driver_node", "driver_node", None),
    ("rover_teleop", "heartbeat_node", "heartbeat_node", None),
    ("rover_teleop", "base_logger_node", "base_logger_node", None),
    ("rover_video", "video_receiver_node", "video_receiver_node", None),
    ("link_monitor", "monitor_node", "link_monitor_base", "base"),
    ("rover_dashboard", "dashboard_node", "dashboard_node", None),
}


def _load(launch_file: str):
    path = Path(__file__).resolve().parents[1] / "launch" / launch_file
    spec = importlib.util.spec_from_file_location(launch_file, path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _declared(module) -> set[tuple[str, str, str, str | None]]:
    return {
        (
            entry["package"],
            entry["executable"],
            entry.get("name", entry["executable"]),
            entry.get("side"),
        )
        for entry in module.NODES
    }


def _built(module) -> list[Node]:
    description = module.generate_launch_description()
    return [entity for entity in description.entities if isinstance(entity, Node)]


def test_rover_launch_lists_exactly_rover_nodes():
    module = _load("rover.launch.py")
    assert _declared(module) == ROVER_NODES
    nodes = _built(module)
    assert len(nodes) == len(ROVER_NODES)
    assert {(node.node_package, node.node_executable) for node in nodes} == {
        (package, executable) for package, executable, _, _ in ROVER_NODES
    }


def test_base_launch_lists_exactly_base_nodes():
    module = _load("base.launch.py")
    assert _declared(module) == BASE_NODES
    nodes = _built(module)
    assert len(nodes) == len(BASE_NODES)
    assert {(node.node_package, node.node_executable) for node in nodes} == {
        (package, executable) for package, executable, _, _ in BASE_NODES
    }


def test_monitor_names_are_unique():
    assert "link_monitor_rover" not in {name for _, _, name, _ in BASE_NODES}
    assert "link_monitor_base" not in {name for _, _, name, _ in ROVER_NODES}
