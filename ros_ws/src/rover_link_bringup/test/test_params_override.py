"""The settings for one run reach every node and win over its own file."""

from __future__ import annotations

import importlib.util
import json
import os
import sys
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch_ros.actions import Node
from rover_link_bringup import nodes
from rover_link_bringup.overrides import ParamsOverrideError

LAUNCH_FILES = ("rover.launch.py", "base.launch.py")
SIDES = {"link_monitor_rover": "rover", "link_monitor_base": "base"}

# Stands in for a real node: it reports the settings that rclpy gives a node
# started with the arguments it received.
REPORT_SETTINGS = """
import json, sys
import rclpy

rclpy.init(args=sys.argv)
node = rclpy.create_node("unnamed", automatically_declare_parameters_from_overrides=True)
settings = {name: p.value for name, p in node.get_parameters_by_prefix("").items()}
with open(sys.argv[1], "w", encoding="utf-8") as out:
    json.dump({"node": node.get_name(), "settings": settings}, out, default=str)
node.destroy_node()
rclpy.shutdown()
"""


def _describe(monkeypatch, launch_file: str) -> dict[str, dict]:
    """Run a launch file's own code and return what it asked of each node."""
    asked: dict[str, dict] = {}

    def record(**kwargs) -> Node:
        asked[kwargs["name"]] = kwargs
        return Node(**kwargs)

    monkeypatch.setattr(nodes, "Node", record)
    path = Path(__file__).resolve().parents[1] / "launch" / launch_file
    spec = importlib.util.spec_from_file_location(launch_file, path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.generate_launch_description()
    assert len(asked) == len(module.NODES)
    return asked


def _own_file(package: str) -> str:
    return os.path.join(get_package_share_directory(package), "config", "params.yaml")


def _override(tmp_path, monkeypatch, text: str) -> str:
    path = tmp_path / "params_override.yaml"
    path.write_text(text, encoding="utf-8")
    monkeypatch.setenv("RL_PARAMS_OVERRIDE", str(path))
    return str(path)


def _settings_of(tmp_path, asked: dict) -> dict:
    """Launch the stand-in with one node's name and settings files."""
    script = tmp_path / "report_settings.py"
    script.write_text(REPORT_SETTINGS, encoding="utf-8")
    out = tmp_path / f"{asked['name']}.json"
    service = LaunchService()
    service.include_launch_description(
        LaunchDescription(
            [
                Node(
                    executable=sys.executable,
                    arguments=[str(script), str(out)],
                    name=asked["name"],
                    parameters=asked["parameters"],
                    output="screen",
                    # Settings are read above the middleware, and this one
                    # needs no router to be running.
                    additional_env={"RMW_IMPLEMENTATION": "rmw_fastrtps_cpp"},
                )
            ]
        )
    )
    assert service.run() == 0
    assert out.is_file(), "the stand-in node did not start; its output is above"
    report = json.loads(out.read_text(encoding="utf-8"))
    assert report["node"] == asked["name"]
    return report["settings"]


@pytest.mark.parametrize("launch_file", LAUNCH_FILES)
@pytest.mark.parametrize("value", [None, ""])
def test_nothing_is_added_when_unset_or_empty(monkeypatch, launch_file, value):
    if value is None:
        monkeypatch.delenv("RL_PARAMS_OVERRIDE", raising=False)
    else:
        monkeypatch.setenv("RL_PARAMS_OVERRIDE", value)

    for name, asked in _describe(monkeypatch, launch_file).items():
        side = [{"side": SIDES[name]}] if name in SIDES else []
        assert asked["parameters"] == [_own_file(asked["package"]), *side]


@pytest.mark.parametrize("launch_file", LAUNCH_FILES)
def test_every_node_loads_the_file_after_its_own(tmp_path, monkeypatch, launch_file):
    override = _override(
        tmp_path, monkeypatch, "encoder_node: {ros__parameters: {key_int_max: 7}}\n"
    )

    for name, asked in _describe(monkeypatch, launch_file).items():
        side = [{"side": SIDES[name]}] if name in SIDES else []
        assert asked["parameters"] == [_own_file(asked["package"]), override, *side]


def test_the_file_may_name_every_node_of_both_sides(monkeypatch):
    monkeypatch.delenv("RL_PARAMS_OVERRIDE", raising=False)
    started = {name for file in LAUNCH_FILES for name in _describe(monkeypatch, file)}
    assert len(started) > 10
    assert started <= nodes.known_nodes()
    assert "monitor_node" not in nodes.known_nodes()


@pytest.mark.parametrize("launch_file", LAUNCH_FILES)
def test_a_misspelt_node_stops_the_launch(tmp_path, monkeypatch, launch_file):
    _override(tmp_path, monkeypatch, "encoder: {ros__parameters: {key_int_max: 7}}\n")
    with pytest.raises(ParamsOverrideError, match="no such node"):
        _describe(monkeypatch, launch_file)


@pytest.mark.parametrize("launch_file", LAUNCH_FILES)
def test_a_missing_file_stops_the_launch(tmp_path, monkeypatch, launch_file):
    monkeypatch.setenv("RL_PARAMS_OVERRIDE", str(tmp_path / "gone.yaml"))
    with pytest.raises(ParamsOverrideError, match="gone.yaml"):
        _describe(monkeypatch, launch_file)


@pytest.mark.parametrize("key", ["encoder_node", "/encoder_node", "/**"])
def test_override_wins_over_the_nodes_own_file(tmp_path, monkeypatch, key):
    """The packages' own files use the `/**` wildcard; overrides use node names."""
    monkeypatch.delenv("RL_PARAMS_OVERRIDE", raising=False)
    before = _settings_of(tmp_path, _describe(monkeypatch, "rover.launch.py")["encoder_node"])
    assert before["key_int_max"] != 7

    _override(
        tmp_path,
        monkeypatch,
        f"{key}: {{ros__parameters: {{key_int_max: 7}}}}\n"
        "governor_node: {ros__parameters: {bitrate_kbps: 1}}\n",
    )
    after = _settings_of(tmp_path, _describe(monkeypatch, "rover.launch.py")["encoder_node"])

    assert after == {**before, "key_int_max": 7}


@pytest.mark.parametrize(
    ("launch_file", "name"),
    [("rover.launch.py", "link_monitor_rover"), ("base.launch.py", "link_monitor_base")],
)
def test_link_monitor_keeps_its_side(tmp_path, monkeypatch, launch_file, name):
    _override(tmp_path, monkeypatch, f"{name}: {{ros__parameters: {{radio_outage_ms: 900}}}}\n")

    settings = _settings_of(tmp_path, _describe(monkeypatch, launch_file)[name])

    assert settings["side"] == SIDES[name]
    assert settings["radio_outage_ms"] == 900
