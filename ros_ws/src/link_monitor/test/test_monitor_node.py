"""How the RSSI settings reach the node as ROS parameters.

The middleware calls of ``rclpy.node.Node`` are replaced, so the test needs no
router; the parameter names, defaults and types are the ones the node uses.
"""

from __future__ import annotations

import dataclasses
import json
from pathlib import Path
from types import SimpleNamespace

import pytest
import rclpy
import yaml
from link_monitor import monitor_node
from link_monitor.channel_rssi import ChannelRssi, RssiSettings
from link_monitor.rssi_model import RssiModel
from rclpy.exceptions import ParameterException
from rclpy.node import Node

PARAMS = Path(__file__).resolve().parents[1] / "config" / "params.yaml"


@pytest.fixture
def ros(monkeypatch, tmp_path):
    """A node without middleware; ``overrides`` plays the parameter file."""
    state = SimpleNamespace(overrides={}, declared={}, errors=[], infos=[], published=[])

    def declare_parameter(_self, name, default, descriptor=None):
        value = state.overrides.get(name, default)
        if type(value) is not type(default):
            raise ParameterException("wrong parameter type", name)
        state.declared[name] = SimpleNamespace(default=default, descriptor=descriptor)
        return SimpleNamespace(value=value)

    logger = SimpleNamespace(error=state.errors.append, info=state.infos.append)
    publisher = SimpleNamespace(publish=state.published.append)
    monkeypatch.setenv("RL_PROFILE", "tuned")
    monkeypatch.setenv("RL_SIDE", "rover")
    monkeypatch.setattr(monitor_node, "stream_path", lambda name: tmp_path / f"{name}.jsonl")
    monkeypatch.setattr(Node, "__init__", lambda _self, _name: None)
    monkeypatch.setattr(Node, "declare_parameter", declare_parameter)
    monkeypatch.setattr(
        Node, "get_parameter", lambda _self, name: SimpleNamespace(value="rover"), raising=False
    )
    monkeypatch.setattr(Node, "get_logger", lambda _self: logger)
    monkeypatch.setattr(Node, "destroy_node", lambda _self: None)
    monkeypatch.setattr(Node, "create_publisher", lambda *_args, **_kwargs: publisher)
    monkeypatch.setattr(Node, "create_subscription", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(Node, "create_timer", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(rclpy, "shutdown", lambda: None)
    state.log = tmp_path / "link_quality.jsonl"
    return state


def test_every_setting_is_a_declared_read_only_parameter(ros):
    node = monitor_node.MonitorNode()
    declared = {name: entry.default for name, entry in ros.declared.items() if name != "side"}
    assert declared == dataclasses.asdict(RssiSettings())
    # The node reads them once, so a later change must be refused, not ignored.
    assert all(ros.declared[name].descriptor.read_only for name in declared)
    assert type(node.core.rssi) is RssiModel
    assert ros.errors == []


@pytest.mark.parametrize(
    ("source", "label"), [("legacy", "simulated"), ("channel-model", "simulated:channel-model")]
)
def test_message_and_log_carry_the_label(ros, source, label):
    ros.overrides = {"rssi_source": source}
    node = monitor_node.MonitorNode()
    node._on_rover_state(SimpleNamespace(x=30.0, y=40.0))
    node._publish_quality()
    node.close()
    assert [message.rssi_source for message in ros.published] == [label]
    records = [json.loads(line) for line in ros.log.read_text().splitlines()]
    assert [record["rssi_source"] for record in records] == [label]
    assert records[0]["rssi_dbm"] == ros.published[0].rssi_dbm


def test_channel_settings_reach_the_model(ros):
    ros.overrides = {"rssi_source": "channel-model", "channel_path_loss_exponent": 3.5}
    node = monitor_node.MonitorNode()
    assert isinstance(node.core.rssi, ChannelRssi)
    assert node.core.rssi.settings == RssiSettings("channel-model", channel_path_loss_exponent=3.5)


@pytest.mark.parametrize(
    ("name", "value"),
    [
        ("rssi_source", "gps"),
        ("rssi_source", 3),
        ("channel_rician_k", -1.0),
        ("channel_rician_k", 5),
    ],
)
def test_a_bad_value_stops_the_node_and_names_the_parameter(ros, name, value):
    ros.overrides = {name: value}
    with pytest.raises(SystemExit) as stopped:
        monitor_node.MonitorNode()
    assert stopped.value.code == 2
    assert len(ros.errors) == 1
    assert name in ros.errors[0]
    assert ros.published == []


def test_the_shipped_file_lists_every_setting_with_its_default():
    shipped = yaml.safe_load(PARAMS.read_text())["/**"]["ros__parameters"]
    assert shipped == dataclasses.asdict(RssiSettings())
    # ROS reads "5" as an integer and refuses it for a decimal setting.
    assert [type(value) for value in shipped.values()] == [
        type(value) for value in dataclasses.asdict(RssiSettings()).values()
    ]
