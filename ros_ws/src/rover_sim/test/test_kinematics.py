"""Kinematics, battery and stale-command filter tests."""

import math

import pytest
from rover_sim.commands import CommandFilter
from rover_sim.kinematics import Pose, battery_pct, step


def test_straight_line_and_turn():
    pose = Pose()
    for _ in range(100):
        pose = step(pose, 0.5, 0.0, 0.02)
    assert pose.x == pytest.approx(1.0, abs=0.01)
    assert pose.y == pytest.approx(0.0, abs=0.01)
    assert pose.yaw == pytest.approx(0.0, abs=0.01)

    pose = Pose()
    for _ in range(50):
        pose = step(pose, 0.0, math.pi / 2, 0.02)
    assert pose.yaw == pytest.approx(math.pi / 2, abs=0.01)
    assert pose.x == pytest.approx(0.0, abs=0.01)
    assert pose.y == pytest.approx(0.0, abs=0.01)


def test_arc_matches_closed_form():
    seconds = 1.0
    v, w = 1.0, math.pi / 2
    pose = Pose()
    steps = 50
    for _ in range(steps):
        pose = step(pose, v, w, seconds / steps)

    radius = v / w
    assert pose.yaw == pytest.approx(w * seconds, abs=1e-9)
    assert pose.x == pytest.approx(radius * math.sin(w * seconds), abs=1e-9)
    assert pose.y == pytest.approx(radius * (1.0 - math.cos(w * seconds)), abs=1e-9)


def test_step_size_does_not_change_the_result():
    stepped = Pose()
    for _ in range(100):
        stepped = step(stepped, 0.4, 0.6, 0.02)
    once = step(Pose(), 0.4, 0.6, 2.0)
    assert stepped.x == pytest.approx(once.x, abs=1e-9)
    assert stepped.y == pytest.approx(once.y, abs=1e-9)
    assert stepped.yaw == pytest.approx(once.yaw, abs=1e-9)


def test_stale_command_rejected():
    # Contract boundary, hard-coded rather than read from the module: an
    # accepted-command test must fail if the 300 ms rule is weakened.
    threshold_ns = 300_000_000
    now_ns = 10_000_000_000

    filt = CommandFilter()
    assert filt.linear_x == 0.0
    assert filt.angular_z == 0.0

    earlier_ns = now_ns - 250_000_000
    assert filt.offer(
        now_ns=earlier_ns, seq=1, t_sent_ns=earlier_ns - 100_000_000, linear_x=0.5, angular_z=0.0
    )
    assert filt.linear_x == 0.5
    assert filt.last_seq == 1
    assert filt.accepted == 1

    assert filt.offer(
        now_ns=now_ns, seq=2, t_sent_ns=now_ns - threshold_ns, linear_x=-0.5, angular_z=0.1
    )
    assert filt.last_seq == 2

    assert not filt.offer(
        now_ns=now_ns, seq=3, t_sent_ns=now_ns - threshold_ns - 1, linear_x=-1.0, angular_z=-1.0
    )
    assert filt.linear_x == -0.5
    assert filt.angular_z == 0.1
    assert filt.last_seq == 2
    assert filt.discarded == 1
    assert filt.accepted == 2


def test_battery_drains_linearly_and_clamps():
    assert battery_pct(0.0) == 100.0
    assert battery_pct(100.0) == pytest.approx(95.0)
    assert battery_pct(200.0) == pytest.approx(90.0)
    assert battery_pct(1e9) == 0.0
