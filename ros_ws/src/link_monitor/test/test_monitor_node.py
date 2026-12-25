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
from link_monitor.radio_health import RadioSettings
from link_monitor.radio_interface import RadioInterface
from link_monitor.rssi_model import RssiModel
from rclpy.clock import ClockType
from rclpy.exceptions import ParameterException
from rclpy.node import Node

PARAMS = Path(__file__).resolve().parents[1] / "config" / "params.yaml"
DEFAULTS = {**dataclasses.asdict(RssiSettings()), **dataclasses.asdict(RadioSettings())}
PROBE_24 = "/rl/link/probe_radio24"


@pytest.fixture
def ros(monkeypatch, tmp_path):
    """A node without middleware; ``overrides`` plays the parameter file."""
    state = SimpleNamespace(
        overrides={}, declared={}, errors=[], infos=[], published=[], sent=[], heard={}, timers=[]
    )
    state.side = "rover"
    state.clocks = []

    def declare_parameter(_self, name, default, descriptor=None):
        value = state.overrides.get(name, default)
        if type(value) is not type(default):
            raise ParameterException("wrong parameter type", name)
        state.declared[name] = SimpleNamespace(default=default, descriptor=descriptor)
        return SimpleNamespace(value=value)

    logger = SimpleNamespace(error=state.errors.append, info=state.infos.append)

    def create_publisher(_self, _type, topic, _qos):
        def publish(message):
            state.published.append(message)
            state.sent.append((topic, message))

        return SimpleNamespace(publish=publish)

    monkeypatch.setenv("RL_PROFILE", "tuned")
    monkeypatch.setenv("RL_SIDE", "rover")
    monkeypatch.setattr(monitor_node, "stream_path", lambda name: tmp_path / f"{name}.jsonl")
    monkeypatch.setattr(Node, "__init__", lambda _self, _name: None)
    monkeypatch.setattr(Node, "declare_parameter", declare_parameter)
    monkeypatch.setattr(
        Node, "get_parameter", lambda _self, name: SimpleNamespace(value=state.side), raising=False
    )
    monkeypatch.setattr(Node, "get_logger", lambda _self: logger)
    monkeypatch.setattr(Node, "destroy_node", lambda _self: None)
    monkeypatch.setattr(Node, "create_publisher", create_publisher)
    monkeypatch.setattr(
        Node,
        "create_subscription",
        lambda _self, _type, topic, callback, _qos, **_kwargs: state.heard.update(
            {topic: callback}
        ),
    )

    def create_timer(_self, _period_s, callback, callback_group=None, clock=None):
        state.timers.append(callback.__name__)
        state.clocks.append(clock)

    monkeypatch.setattr(Node, "create_timer", create_timer)
    monkeypatch.setattr(rclpy, "shutdown", lambda: None)
    state.log = tmp_path / "link_quality.jsonl"
    return state


def test_every_setting_is_a_declared_read_only_parameter(ros):
    node = monitor_node.MonitorNode()
    declared = {name: entry.default for name, entry in ros.declared.items() if name != "side"}
    assert declared == DEFAULTS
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
    ros.overrides = {"rssi_source": "channel-model", "path_loss_exponent": 3.5}
    node = monitor_node.MonitorNode()
    assert isinstance(node.core.rssi, ChannelRssi)
    assert node.core.rssi.settings == RssiSettings("channel-model", path_loss_exponent=3.5)


@pytest.mark.parametrize(
    ("name", "value"),
    [
        ("rssi_source", "gps"),
        ("rssi_source", 3),
        ("rician_k", -1.0),
        ("rician_k", 5),
        ("radio_outage_ms", 0),
        ("radio_outage_ms", 600.0),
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
    assert shipped == DEFAULTS
    # ROS reads "5" as an integer and refuses it for a decimal setting.
    assert [type(value) for value in shipped.values()] == [
        type(value) for value in DEFAULTS.values()
    ]


@pytest.fixture
def dual(ros, monkeypatch):
    """The two-radio profile."""
    monkeypatch.setenv("RL_PROFILE", "tuned-dual")
    ros.health_log = ros.log.with_name("radio_health.jsonl")
    # Counters that move by 1000 bytes per reading, except on a dead radio.
    ros.dead = set()
    counters = {}

    def read(interface):
        if interface not in ros.dead:
            counters[interface] = counters.get(interface, 0) + 1000
        return counters.get(interface, 0), counters.get(interface, 0)

    monkeypatch.setattr(
        monitor_node,
        "RadioInterface",
        lambda host, log: RadioInterface(host, log, find=lambda name: name, read=read),
    )
    return ros


def _probe(origin, seq=1, t_sent_ns=5):
    return monitor_node.LinkProbe(origin=origin, seq=seq, t_sent_ns=t_sent_ns)


@pytest.mark.parametrize("side", ["rover", "base"])
@pytest.mark.parametrize("profile", ["tuned", "baseline"])
def test_one_radio_profiles_have_no_radio_probes(ros, monkeypatch, side, profile):
    ros.side = side
    monkeypatch.setenv("RL_PROFILE", profile)
    node = monitor_node.MonitorNode()
    node._send_probe()
    node.close()
    assert [topic for topic, _ in ros.sent] == [f"/rl/link/probe/{side}"]
    assert ros.timers == ["_send_probe", "_publish_quality"]
    assert not ros.log.with_name("radio_health.jsonl").exists()


def test_the_rover_probes_both_radios_and_reports_their_health(dual):
    node = monitor_node.MonitorNode()
    assert dual.timers.count("_probe_radios") == dual.timers.count("_publish_health") == 1
    for _ in range(3):
        node._probe_radios()
        # Only radio24 answers.
        sent = [message for topic, message in dual.sent if topic == PROBE_24][-1]
        assert sent.origin == "rover"
        dual.heard[PROBE_24](_probe("base", sent.seq, sent.t_sent_ns))
    node._publish_health()
    node.close()
    health = [message for topic, message in dual.sent if topic == "/rl/link/radio_health"]
    assert [(message.radio, message.up) for message in health] == [
        ("radio900", False),
        ("radio24", True),
    ]
    assert health[1].rx_kbps > 0.0
    records = [json.loads(line) for line in dual.health_log.read_text().splitlines()]
    assert [(record["radio"], record["up"]) for record in records] == [
        ("radio900", False),
        ("radio24", True),
    ]


def test_answers_that_took_the_other_radio_do_not_count(dual):
    dual.dead.add("rover-radio24")
    node = monitor_node.MonitorNode()
    for _ in range(5):
        node._probe_radios()
        for topic, message in dual.sent[-2:]:
            dual.heard[topic](_probe("base", message.seq, message.t_sent_ns))
    node._publish_health()
    node.close()
    health = [message for topic, message in dual.sent if topic == "/rl/link/radio_health"]
    assert {message.radio: message.up for message in health} == {
        "radio900": True,
        "radio24": False,
    }


def test_the_base_answers_the_rover_over_the_same_radio(dual):
    dual.side = "base"
    node = monitor_node.MonitorNode()
    dual.heard[PROBE_24](_probe("rover", 7, 123))
    [(topic, answer)] = dual.sent
    assert topic == PROBE_24
    assert (answer.origin, answer.seq, answer.t_sent_ns) == ("base", 7, 123)
    # It hears its own answer on the shared topic. Answering it would never end.
    dual.heard[PROBE_24](answer)
    assert len(dual.sent) == 1
    # The base reports nothing about the radios; it only answers.
    assert "_publish_health" not in dual.timers
    node.close()
    assert not dual.health_log.exists()


def test_the_rover_ignores_its_own_probes(dual):
    node = monitor_node.MonitorNode()
    for _ in range(3):
        node._probe_radios()
        dual.heard[PROBE_24]([message for topic, message in dual.sent if topic == PROBE_24][-1])
    node._publish_health()
    assert not any(message.up for topic, message in dual.sent if topic.endswith("radio_health"))


def test_received_classes_count_for_their_radio(dual):
    node = monitor_node.MonitorNode()
    dual.heard["/rl/teleop/cmd"](monitor_node.LinkProbe())
    node._publish_health()
    rates = {m.radio: m.rx_kbps for topic, m in dual.sent if topic.endswith("radio_health")}
    assert rates["radio900"] > 0.0
    assert rates["radio24"] == 0.0


def test_the_outage_time_reaches_the_probes(dual):
    dual.overrides = {"radio_outage_ms": 900}
    node = monitor_node.MonitorNode()
    assert {probe.outage_ns for probe in node.radios.values()} == {900_000_000}


def test_no_timer_stands_still_while_the_clock_is_behind(ros, monkeypatch):
    monkeypatch.setenv("RL_PROFILE", "tuned-dual")
    monitor_node.MonitorNode()
    assert len(ros.clocks) == 4
    assert {getattr(clock, "clock_type", None) for clock in ros.clocks} == {ClockType.STEADY_TIME}
