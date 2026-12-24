"""configs/nav2/nav2.yaml against what the rover and the mode manager expect."""

from __future__ import annotations

import os
from pathlib import Path

import pytest
import yaml


def _configs() -> Path:
    # Under colcon the tests run from the image, where the configs are elsewhere.
    checkout = Path(__file__).resolve().parents[4] / "configs"
    return checkout if checkout.is_dir() else Path(os.environ["RL_CONFIG_DIR"])


@pytest.fixture(scope="module")
def nav2() -> dict:
    return yaml.safe_load((_configs() / "nav2" / "nav2.yaml").read_text(encoding="utf-8"))


def _costmap(nav2: dict, name: str) -> dict:
    return nav2[name][name]["ros__parameters"]


def test_everything_happens_in_the_frames_the_rover_publishes(nav2: dict) -> None:
    """There is no map frame: nothing here corrects the odometry."""
    for name in ("bt_navigator", "behavior_server"):
        assert nav2[name]["ros__parameters"]["global_frame"] == "odom", name
        assert nav2[name]["ros__parameters"]["robot_base_frame"] == "base_link", name
    for name in ("global_costmap", "local_costmap"):
        assert _costmap(nav2, name)["global_frame"] == "odom", name
        assert _costmap(nav2, name)["robot_base_frame"] == "base_link", name


def test_the_empty_map_reaches_past_every_drive(nav2: dict) -> None:
    """Off the map there is no way back: the longest drive goes 300 m out."""
    costmap = _costmap(nav2, "global_costmap")
    assert not costmap.get("rolling_window", False)
    for origin, size in (("origin_x", "width"), ("origin_y", "height")):
        assert costmap[origin] <= -350.0
        assert costmap[origin] + costmap[size] >= 350.0


def test_nav2_commands_more_often_than_the_rover_forgets_them(nav2: dict) -> None:
    from rover_sim.drive_source import NAV_TIMEOUT_NS

    period_ns = 1e9 / nav2["controller_server"]["ros__parameters"]["controller_frequency"]
    assert 3 * period_ns <= NAV_TIMEOUT_NS


def test_a_busy_computer_does_not_end_the_return(nav2: dict) -> None:
    """Nav2 gives its planner 20 ms to answer, and drops the goal if it is late."""
    assert nav2["bt_navigator"]["ros__parameters"].get("default_server_timeout", 20) >= 1000


def test_any_heading_is_fine_at_the_goal(nav2: dict) -> None:
    """A breadcrumb is a position. Turning on the spot there would gain nothing."""
    checker = nav2["controller_server"]["ros__parameters"]["goal_checker"]
    assert checker["yaw_goal_tolerance"] > 3.1416


def test_launch_starts_nav2_and_the_mode_manager(nav2: dict) -> None:
    pytest.importorskip("launch_ros")
    from importlib.util import module_from_spec, spec_from_file_location

    path = Path(__file__).resolve().parents[1] / "launch" / "autonomy.launch.py"
    spec = spec_from_file_location("autonomy_launch", path)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)

    # A name without settings would start with Nav2's defaults, in a map frame.
    assert set(module.NAV2.values()) <= set(nav2)
    executables = [
        action.node_executable for action in module.generate_launch_description().entities
    ]
    assert sorted(executables) == sorted(
        [*module.NAV2.values(), "lifecycle_manager", "mode_manager_node"]
    )
