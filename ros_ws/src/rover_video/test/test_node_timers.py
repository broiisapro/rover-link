"""Both nodes keep working while the wall clock is set back.

A timer on the node's own clock would wait for as long as the clock was set
back, and no video would be sent or shown until then.
"""

from __future__ import annotations

from collections.abc import Callable
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest
from rclpy.clock import ClockType
from rclpy.node import Node
from rover_video import encoder_node, video_receiver_node


@pytest.fixture
def timer_clocks(monkeypatch: pytest.MonkeyPatch, tmp_path) -> list:
    """The clock of every timer a node makes, without middleware or encoders."""
    clocks: list = []
    parameters = {"fec_enabled": True}

    def create_timer(_self, _period_s: float, _callback: Callable, clock=None) -> MagicMock:
        clocks.append(clock)
        return MagicMock()

    monkeypatch.setenv("RL_PROFILE", "tuned")
    monkeypatch.setenv("RL_RUN_DIR", str(tmp_path))
    monkeypatch.setenv("RL_SIDE", "rover")
    monkeypatch.setattr(Node, "__init__", lambda _self, _name: None)
    monkeypatch.setattr(Node, "get_logger", lambda _self: MagicMock())
    monkeypatch.setattr(
        Node,
        "declare_parameter",
        lambda _self, name, default: parameters.setdefault(name, default),
    )
    monkeypatch.setattr(
        Node, "get_parameter", lambda _self, name: SimpleNamespace(value=parameters[name])
    )
    monkeypatch.setattr(Node, "create_publisher", lambda *_args: MagicMock())
    monkeypatch.setattr(Node, "create_subscription", lambda *_args: MagicMock())
    monkeypatch.setattr(Node, "create_timer", create_timer)
    pipeline = MagicMock(codec="h264", bitrate_kbps=500, last_error=None)
    monkeypatch.setattr(encoder_node, "EncoderPipeline", MagicMock(return_value=pipeline))
    return clocks


@pytest.mark.parametrize(
    ("make_node", "timers"),
    [(encoder_node.EncoderNode, 2), (video_receiver_node.VideoReceiverNode, 4)],
)
def test_no_timer_stands_still_while_the_clock_is_behind(
    timer_clocks: list, make_node: Callable, timers: int
) -> None:
    make_node()
    assert len(timer_clocks) == timers
    assert {getattr(clock, "clock_type", None) for clock in timer_clocks} == {ClockType.STEADY_TIME}
