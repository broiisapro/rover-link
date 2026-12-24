"""configs/scenarios/autonomy_handoff.yaml against the drive, the signal and Nav2.

The scenario only shows a return if the rover is far outside the good signal
when the link dies, and near enough to be back before the deadline.
"""

from __future__ import annotations

import os
from itertools import takewhile
from pathlib import Path

import pytest
import yaml
from link_monitor.rssi_model import RssiModel
from rover_autonomy.breadcrumbs import MIN_RSSI_DBM, SPACING_M, BreadcrumbTrail
from rover_autonomy.mode_manager import BLACKOUT_NS, HEALTHY_NS
from rover_teleop.profile import expand, load_profile

SEEDS = range(200)
STATE_HZ, QUALITY_HZ = 10, 2
#: How much farther the rover may get before a blackout ordered at a distance acts.
OVERSHOOT_M = 6.0
#: Noticing the blackout (0.5 s), waiting it out (2 s), turning round, and slack.
BEFORE_DRIVING_BACK_S = 8.0


def _configs() -> Path:
    # Under colcon the tests run from the image, where the configs are elsewhere.
    checkout = Path(__file__).resolve().parents[4] / "configs"
    return checkout if checkout.is_dir() else Path(os.environ["RL_CONFIG_DIR"])


def _read(name: str) -> dict:
    return yaml.safe_load((_configs() / name).read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def scenario() -> dict:
    return _read("scenarios/autonomy_handoff.yaml")


def _drive(scenario: dict):
    path = _configs() / "teleop_profile.yaml"
    return load_profile(path, drive=scenario["drive"]["teleop_profile"])


def test_the_fields_are_the_agreed_ones(scenario: dict) -> None:
    assert scenario == {
        "kind": "scenario",
        "name": "autonomy_handoff",
        "profile": "tuned",
        "compose": ["docker/compose.nav.yaml"],
        "drive": {"teleop_profile": "out_of_range"},
        "blackout": {"when": "distance_from_base_m_gt", "value": 80.0},
        "deadline_s": 60,
        "tolerance_m": 1.0,
        "resume_after_healthy_s": 2,
    }


def test_the_waits_match_the_mode_manager(scenario: dict) -> None:
    assert scenario["resume_after_healthy_s"] * 1e9 == HEALTHY_NS
    assert BEFORE_DRIVING_BACK_S > 0.5 + BLACKOUT_NS / 1e9


def test_nav2_stops_well_inside_the_tolerance(scenario: dict) -> None:
    controller = _read("nav2/nav2.yaml")["controller_server"]["ros__parameters"]
    assert controller["goal_checker"]["xy_goal_tolerance"] <= scenario["tolerance_m"] / 2


@pytest.mark.parametrize("seed", [0, 1, 7, 42, 1234])
def test_the_drive_goes_out_and_outlasts_a_slow_recovery(scenario: dict, seed: int) -> None:
    segments = expand(_drive(scenario), seed)

    straight_out = list(takewhile(lambda segment: segment.angular_z == 0.0, segments))
    reach = sum(segment.linear_x * segment.duration_s for segment in straight_out)
    assert reach >= scenario["blackout"]["value"] + 2 * OVERSHOOT_M
    # The operator keeps commanding speed until long after the rover is back.
    # Otherwise nobody would notice a rover that obeys them while it should hold.
    speed = max(segment.linear_x for segment in segments)
    commanding_s = sum(s.duration_s for s in segments if s.linear_x == speed)
    until_back_s = scenario["blackout"]["value"] / speed + scenario["deadline_s"]
    # The link may take 2 min to become steady, and the resume 1 min more.
    assert commanding_s >= until_back_s + 180.0


def test_there_is_always_a_way_back_and_always_time_for_it(scenario: dict) -> None:
    speed = max(segment.linear_x for segment in _drive(scenario).segments)
    nav2 = _read("nav2/nav2.yaml")["controller_server"]["ros__parameters"]
    return_speed = nav2["FollowPath"]["desired_linear_vel"]
    blackout_m = scenario["blackout"]["value"]

    ways_back = []
    for seed in SEEDS:
        signal, trail, rssi = RssiModel(seed=seed), BreadcrumbTrail(), 0.0
        for tick in range(int(blackout_m / speed * STATE_HZ) + 1):
            x = tick * speed / STATE_HZ
            if tick % (STATE_HZ // QUALITY_HZ) == 0:
                rssi = signal.rssi_dbm(x)
            trail.offer(t_ns=tick, x=x, y=0.0, rssi_dbm=rssi, probe_loss_pct=0.0)
        ways_back.append(blackout_m - trail.latest().x)

    longest = max(ways_back) + OVERSHOOT_M
    assert BEFORE_DRIVING_BACK_S + longest / return_speed < scenario["deadline_s"]
    # One lucky reading far out may leave a late crumb; it must stay the exception.
    assert sorted(ways_back)[len(ways_back) // 20] > 2 * SPACING_M
    assert RssiModel(seed=0).mean_dbm(blackout_m) < MIN_RSSI_DBM - 5.0
