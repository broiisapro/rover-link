"""The rover's own senders while its wall clock is set back."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest
from rclpy.clock import ClockType
from rover_sim import odometry, science_node

CONFIGS = Path(__file__).resolve().parents[4] / "configs"
S = 1_000_000_000


def _clock_types(node: MagicMock) -> list[object]:
    calls = node.create_timer.call_args_list
    return [getattr(call.kwargs.get("clock"), "clock_type", None) for call in calls]


@pytest.fixture
def science(monkeypatch, tmp_path) -> SimpleNamespace:
    """The science node without middleware, on two clocks that the test moves."""
    now = SimpleNamespace(wall_ns=1_790_000_000 * S, steady_ns=50 * S)
    node = MagicMock()
    node.get_parameter.return_value = MagicMock(value=0.0)
    monkeypatch.setenv("RL_PROFILE", "tuned")
    monkeypatch.setenv("RL_RUN_DIR", str(tmp_path))
    monkeypatch.setenv("RL_SIDE", "rover")
    if CONFIGS.is_dir():
        monkeypatch.setenv("RL_CONFIG_DIR", str(CONFIGS))
    monkeypatch.setattr(science_node.rclpy, "init", lambda: None)
    monkeypatch.setattr(science_node.rclpy, "create_node", lambda _name: node)
    monkeypatch.setattr(science_node.rclpy, "spin", lambda _node: None)
    monkeypatch.setattr(science_node, "try_shutdown", lambda: None)
    monkeypatch.setattr(science_node, "serialize_message", lambda _message: b"")
    monkeypatch.setattr(science_node.events, "EventWriter", MagicMock())
    monkeypatch.setattr(science_node.events, "now_ns", lambda: now.wall_ns)
    monkeypatch.setattr(science_node.time, "monotonic_ns", lambda: now.steady_ns)
    science_node.main()
    tick = node.create_timer.call_args.args[1]
    sent = node.create_publisher.return_value.publish
    return SimpleNamespace(now=now, node=node, tick=tick, sent=sent)


def test_no_timer_stands_still_while_the_clock_is_behind(science: SimpleNamespace) -> None:
    assert _clock_types(science.node) == [ClockType.STEADY_TIME]

    node = MagicMock()
    odometry.OdometryPublisher(node)
    assert _clock_types(node) == [ClockType.STEADY_TIME]


def test_science_keeps_its_pace_when_the_clock_is_set_back(science: SimpleNamespace) -> None:
    science.tick()
    assert science.sent.call_count == 1

    science.now.wall_ns -= 3600 * S
    science.now.steady_ns += S // 2
    science.tick()
    assert science.sent.call_count == 1, "one sample a second, not more"
    science.now.steady_ns += S // 2
    science.tick()
    assert science.sent.call_count == 2, "and not an hour of silence"
    assert science.sent.call_args.args[0].t_sent_ns == science.now.wall_ns
