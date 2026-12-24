"""How the governor's settings reach the node as ROS parameters.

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
from link_governor import governor_node
from link_governor.settings import GovernorSettings
from rclpy.exceptions import ParameterException
from rclpy.node import Node

PARAMS = Path(__file__).resolve().parents[1] / "config" / "params.yaml"


@pytest.fixture
def ros(monkeypatch):
    """A node without middleware; ``overrides`` plays the parameter file."""
    state = SimpleNamespace(overrides={}, declared={}, errors=[], infos=[], published=[], heard={})

    def declare_parameter(_self, name, default, descriptor):
        value = state.overrides.get(name, default)
        if type(value) is not type(default):
            raise ParameterException("wrong parameter type", name)
        state.declared[name] = SimpleNamespace(default=default, descriptor=descriptor)
        return SimpleNamespace(value=value)

    logger = SimpleNamespace(
        error=state.errors.append, info=state.infos.append, warning=state.infos.append
    )
    publisher = SimpleNamespace(publish=state.published.append)
    monkeypatch.setenv("RL_PROFILE", "tuned")
    monkeypatch.setattr(Node, "__init__", lambda _self, _name: None)
    monkeypatch.setattr(Node, "declare_parameter", declare_parameter)
    monkeypatch.setattr(Node, "get_logger", lambda _self: logger)
    monkeypatch.setattr(Node, "destroy_node", lambda _self: None)
    monkeypatch.setattr(Node, "create_publisher", lambda *_args: publisher)
    monkeypatch.setattr(
        Node,
        "create_subscription",
        lambda _self, _type, topic, callback, _qos, **options: state.heard.update(
            {topic: (callback, options)}
        ),
    )
    monkeypatch.setattr(Node, "create_timer", lambda *_args: None)
    monkeypatch.setattr(governor_node, "AsyncParameterClient", lambda *_args: None)
    monkeypatch.setattr(rclpy, "shutdown", lambda: None)
    return state


def test_every_setting_is_a_declared_read_only_parameter(ros):
    node = governor_node.GovernorNode()
    assert {name: entry.default for name, entry in ros.declared.items()} == dataclasses.asdict(
        GovernorSettings()
    )
    # The node reads them once, so a later change must be refused, not ignored.
    assert all(entry.descriptor.read_only for entry in ros.declared.values())
    assert node.runner.core.settings == GovernorSettings()
    assert ros.errors == []


def test_parameter_values_reach_the_decisions(ros):
    ros.overrides = {"loss_aware": True, "reliable_headroom_frac": 0.3}
    node = governor_node.GovernorNode()
    assert node.runner.core.settings == GovernorSettings(True, 0.3)
    assert any("loss-aware" in line for line in ros.infos)


def test_the_science_floor_listens_only_when_it_is_on(ros):
    extra = {governor_node.SCIENCE_TOPIC, governor_node.BASE_QUALITY_TOPIC}
    governor_node.GovernorNode()
    assert not extra & set(ros.heard)

    ros.overrides = {"science_floor": True}
    node = governor_node.GovernorNode()
    assert extra <= set(ros.heard)
    assert any("science reserve" in line for line in ros.infos)
    stamp = governor_node.now_ns()
    ros.heard[governor_node.SCIENCE_TOPIC][0](
        SimpleNamespace(payload=bytes(32768), t_sent_ns=stamp - 100_000_000)
    )
    ros.heard[governor_node.BASE_QUALITY_TOPIC][0](SimpleNamespace(rx_kbps=400.0))
    now_s = governor_node.now_ns() / 1e9
    hold = node.runner.core.science.update(100.0, now_s, rate_kbps=275.0)
    assert hold.waiting
    assert hold.floor_kbps == 275.0
    # Two that took five seconds to get here waited behind a full router.
    for _ in range(2):
        ros.heard[governor_node.SCIENCE_TOPIC][0](
            SimpleNamespace(payload=bytes(32768), t_sent_ns=stamp - 5_000_000_000)
        )
    hold = node.runner.core.science.update(100.0, now_s + 1.0, rate_kbps=275.0)
    assert hold.floor_kbps < 100.0


class Dual:
    """The node on two radios, with the link monitor's reports and two clocks."""

    def __init__(self, ros, monkeypatch, tmp_path) -> None:
        monkeypatch.setenv("RL_PROFILE", "tuned-dual")
        monkeypatch.setenv("RL_RUN_DIR", str(tmp_path))
        monkeypatch.setenv("RL_SIDE", "rover")
        self.wall_ns = 1_000_000_000_000
        self.steady_s = 50.0
        self.answered_ns = 0
        monkeypatch.setattr(governor_node, "now_ns", lambda: self.wall_ns)
        monkeypatch.setattr(governor_node.time, "monotonic", lambda: self.steady_s)
        self.ros = ros
        self.node = governor_node.GovernorNode()

    def modes(self) -> list[str]:
        return [msg.mode for msg in self.ros.published if hasattr(msg, "mode")]

    def wait(self, seconds: float) -> None:
        self.wall_ns += round(seconds * 1e9)
        self.steady_s += seconds

    def report(self, up: bool, seconds: float) -> None:
        for _ in range(round(seconds / 0.2)):
            self.wait(0.2)
            if up:
                self.answered_ns = self.wall_ns - 50_000_000
            self.ros.heard[governor_node.RADIO_HEALTH_TOPIC][0](
                SimpleNamespace(
                    radio="radio24",
                    up=up,
                    rtt_ms=20.0,
                    t_ns=self.wall_ns,
                    last_reply_ns=self.answered_ns,
                )
            )


@pytest.fixture
def dual(ros, monkeypatch, tmp_path):
    made = Dual(ros, monkeypatch, tmp_path)
    yield made
    made.node.close_log()


def test_two_radios_publish_and_log_every_change_of_the_video_mode(dual, tmp_path):
    node = dual.node
    dual.report(True, 1.0)
    assert dual.modes() == ["full"]
    dual.report(False, 1.0)
    assert dual.modes() == ["full", "thumbnail"]
    node._mode_tick()  # the repeat, which is not a change
    dual.report(True, 2.0)
    assert dual.modes() == ["full", "thumbnail", "thumbnail", "full"]
    node.close_log()
    lines = (tmp_path / "rover" / "video_mode.jsonl").read_text().splitlines()
    rows = [json.loads(line) for line in lines]
    assert [(row["mode"], row["reason"]) for row in rows] == [
        ("full", "start"),
        ("thumbnail", "radio24 down"),
        ("full", "radio24 up"),
    ]
    assert all(set(row) == {"t_ns", "mode", "reason"} for row in rows)


def test_a_restart_during_an_outage_never_asks_for_full_video(dual):
    """The encoder still sends small pictures. One message would end that."""
    dual.answered_ns = dual.wall_ns - 3_000_000_000
    assert dual.modes() == []
    dual.node._mode_tick()
    dual.report(False, 1.0)
    dual.node._mode_tick()
    assert set(dual.modes()) == {"thumbnail"}


def test_the_mode_is_published_without_a_link_monitor_too(dual):
    """The stack counts as ready only once every topic has had a message."""
    for _ in range(5):
        dual.wait(1.0)
        dual.node._mode_tick()
    assert set(dual.modes()) == {"full"}


def test_reports_that_stop_end_full_video(dual, tmp_path):
    dual.report(True, 2.0)
    for _ in range(5):
        dual.wait(1.0)
        dual.node._mode_tick()
    assert dual.modes()[-1] == "thumbnail"
    rows = (tmp_path / "rover" / "video_mode.jsonl").read_text().splitlines()
    assert [json.loads(row)["reason"] for row in rows] == ["start", "no health reports"]


def test_a_clock_set_back_does_not_hold_the_small_pictures(dual):
    dual.report(True, 2.0)
    dual.report(False, 1.0)
    dual.report(True, 0.4)
    dual.wall_ns -= 600_000_000_000
    dual.report(True, 2.0)
    assert dual.modes()[-1] == "full"


def test_one_radio_has_no_video_mode(ros):
    governor_node.GovernorNode()
    assert governor_node.RADIO_HEALTH_TOPIC not in ros.heard
    assert not any(hasattr(msg, "mode") for msg in ros.published)


def test_the_science_floor_listens_to_nothing_on_baseline(ros, monkeypatch):
    monkeypatch.setenv("RL_PROFILE", "baseline")
    ros.overrides = {"science_floor": True}
    governor_node.GovernorNode()
    assert governor_node.SCIENCE_TOPIC not in ros.heard


@pytest.mark.parametrize(
    ("name", "value"),
    [
        ("reliable_headroom_frac", 1.0),
        ("reliable_headroom_frac", -0.1),
        ("reliable_headroom_frac", float("nan")),
        ("reliable_headroom_frac", 1),
        ("loss_aware", "yes"),
        ("science_floor", 1),
        ("recover_hold_ms", -1),
        ("recover_hold_ms", True),
    ],
)
def test_a_bad_value_stops_the_node_and_names_the_parameter(ros, name, value):
    ros.overrides = {name: value}
    with pytest.raises(SystemExit) as stopped:
        governor_node.GovernorNode()
    assert stopped.value.code == 2
    assert len(ros.errors) == 1
    assert name in ros.errors[0]
    assert ros.published == []


def test_parameter_file_ships_every_setting_at_its_default():
    """A setting that exists only in the code is one nobody finds."""
    data = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    shipped = data["/**"]["ros__parameters"]
    defaults = dataclasses.asdict(GovernorSettings())
    assert shipped == defaults
    # ROS rejects an integer for a double parameter, so the types matter too.
    assert {name: type(value) for name, value in shipped.items()} == {
        name: type(value) for name, value in defaults.items()
    }
