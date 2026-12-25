"""The base goes on sending while its wall clock is set back.

A ROS timer runs on the wall clock unless told otherwise, and then stands still
for as long as that was set back: no heartbeats, no commands, no driving.
"""

from __future__ import annotations

from pathlib import Path
from unittest.mock import MagicMock

import pytest
from rclpy.clock import ClockType
from rover_teleop import driver_node, heartbeat_node

CONFIGS = Path(__file__).resolve().parents[4] / "configs"


@pytest.mark.parametrize(("module", "count"), [(heartbeat_node, 3), (driver_node, 1)])
def test_no_timer_stands_still_while_the_clock_is_behind(monkeypatch, tmp_path, module, count):
    values: dict[str, object] = {}
    node = MagicMock()
    node.declare_parameter.side_effect = lambda name, default, *_: values.update({name: default})
    node.get_parameter.side_effect = lambda name: MagicMock(value=values[name])
    monkeypatch.setenv("RL_PROFILE", "tuned")
    monkeypatch.setenv("RL_RUN_DIR", str(tmp_path))
    monkeypatch.setenv("RL_SIDE", "base")
    if CONFIGS.is_dir():
        monkeypatch.setenv("RL_CONFIG_DIR", str(CONFIGS))
    monkeypatch.setattr(module.rclpy, "init", lambda: None)
    monkeypatch.setattr(module.rclpy, "create_node", lambda _name: node)
    monkeypatch.setattr(module.rclpy, "spin", lambda _node: None)
    monkeypatch.setattr(module, "try_shutdown", lambda: None)

    module.main()

    clocks = [call.kwargs.get("clock") for call in node.create_timer.call_args_list]
    assert len(clocks) == count
    assert {getattr(clock, "clock_type", None) for clock in clocks} == {ClockType.STEADY_TIME}
