"""The whole handoff: out of range, blackout, back by itself, operator resumes.

Plays configs/scenarios/autonomy_handoff.yaml, so every distance and time limit
comes from that file.
"""

from __future__ import annotations

import math
import time
from pathlib import Path

import pytest
import yaml
from test_autonomy_nav2 import (
    NavStack,
    follow_the_state,
    nav2_stack,
    position,
    recorded_states,
    wait_for_nav2,
)
from test_autonomy_resume import stream, wait_for_mode
from test_heartbeat_estop import interface, wait_until_armed

pytestmark = pytest.mark.nav

REPO_ROOT = Path(__file__).resolve().parents[2]
SCENARIO = REPO_ROOT / "configs" / "scenarios" / "autonomy_handoff.yaml"


def _wait_until_farther_out_than(stack: NavStack, limit_m: float, timeout_s: float = 120.0) -> None:
    deadline = time.monotonic() + timeout_s
    distance_m = 0.0
    while time.monotonic() < deadline:
        distance_m = math.hypot(*position(stack))
        if distance_m > limit_m:
            return
    raise AssertionError(f"the rover only got {distance_m:.1f} m out")


def _cut(stack: NavStack, devices: dict[str, str]) -> None:
    for side, dev in devices.items():
        cut = stack.exec(side, "tc", "qdisc", "add", "dev", dev, "root", "netem", "loss", "100%")
        assert cut.returncode == 0, cut.stderr


def _restore(stack: NavStack, devices: dict[str, str]) -> None:
    for side, dev in devices.items():
        assert stack.exec(side, "tc", "qdisc", "del", "dev", dev, "root").returncode == 0


def _assert_stood_still(states: list[dict[str, float]], from_ns: int, to_ns: int) -> None:
    """Nobody drives between these two times. The driver commands 2 m/s throughout."""
    span = [s for s in states if from_ns <= s["t_sent_ns"] <= to_ns]
    # At least one a second: a gap in the record would hide what this looks for.
    assert len(span) >= max(1.0, (to_ns - from_ns) / 1e9), f"only {len(span)} states"
    assert {(s["v"], s["w"]) for s in span} == {(0.0, 0.0)}
    assert len({(s["x"], s["y"], s["yaw"]) for s in span}) == 1


def _wait_for_a_steady_link(stack: NavStack, steady_s: float, timeout_s: float = 120.0) -> None:
    """Heartbeats out and telemetry back without a gap, as an operator would wait.

    After a long outage the link can work for a second and then be silent again
    for many, so one good moment is not enough.
    """
    streams = (("rover", "heartbeat_rx.jsonl"), ("base", "telemetry_rx.jsonl"))
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        now_ns = time.time_ns()
        start_ns = now_ns - int(steady_s * 1e9)
        gaps_ns = []
        for side, name in streams:
            times = [record["t_recv_ns"] for record in stream(stack, side, name)]
            times = [start_ns, *(t for t in times if t > start_ns), now_ns]
            gaps_ns.append(max(b - a for a, b in zip(times, times[1:], strict=False)))
        if max(gaps_ns) < 1_000_000_000:
            return
        time.sleep(0.5)
    raise AssertionError(f"no steady link within {timeout_s} s, largest gaps {gaps_ns} ns")


def _resume_as_told(stack: NavStack, timeout_s: float = 90.0) -> int:
    """Run the operator's command until it works; return how often it was refused.

    A resume is reliable, so it travels over TCP. After a long outage TCP waits
    for its next try, up to about as long as the outage was, while everything
    over UDP already flows. The command then says so and asks to be run again.
    """
    run = ("ros2", "run", "rover_teleop", "resume_node", "--ros-args", "-p", "operator_name:=me")
    deadline = time.monotonic() + timeout_s
    refused = 0
    while True:
        result = stack.exec("base", *run)
        if result.returncode == 0:
            assert "RESUMED: the operator has control" in result.stdout
            return refused
        assert "NOT RESUMED" in result.stdout, result.stdout + result.stderr
        refused += 1
        assert time.monotonic() < deadline, result.stdout + result.stderr


def test_the_rover_comes_back_and_the_operator_takes_over() -> None:
    scenario = yaml.safe_load(SCENARIO.read_text(encoding="utf-8"))
    with nav2_stack({"driver_node": scenario["drive"]}) as stack:
        wait_until_armed(stack)
        wait_for_nav2(stack)
        assert wait_for_mode(stack, "TELEOP", timeout_s=30.0)["reason"] == "start"
        devices = {side: interface(stack, side) for side in ("base", "rover")}

        states_file = follow_the_state(stack)
        assert scenario["blackout"]["when"] == "distance_from_base_m_gt"
        _wait_until_farther_out_than(stack, scenario["blackout"]["value"])
        # The rover's own clock, like every time stamp in its logs.
        cut_ns = int(stack.exec("rover", "date", "+%s%N").stdout)
        _cut(stack, devices)

        returning = wait_for_mode(stack, "AUTONOMY_RETURN", timeout_s=20.0)
        target = returning["target_x"], returning["target_y"]
        way_back_m = math.dist(position(stack), target)
        held = wait_for_mode(stack, "AUTONOMY_HOLD", timeout_s=scenario["deadline_s"])
        there = position(stack)
        took_s = (held["t_ns"] - cut_ns) / 1e9
        print(f"\n{way_back_m:.1f} m to go, {math.dist(there, target):.2f} m off, {took_s:.1f} s")

        assert held["reason"] == "arrived"
        assert math.dist(there, target) <= scenario["tolerance_m"]
        assert took_s <= scenario["deadline_s"]
        assert way_back_m > 2 * scenario["tolerance_m"], "hardly any way back: this proves nothing"
        crumbs = stream(stack, "rover", "breadcrumbs.jsonl")
        # The last second before the blackout may hold one that was taken back.
        last = [crumb for crumb in crumbs if crumb["t_ns"] < cut_ns - 1_000_000_000][-1]
        assert target == (last["x"], last["y"])

        _restore(stack, devices)
        _wait_for_a_steady_link(stack, scenario["resume_after_healthy_s"] + 2.0)
        assert stream(stack, "rover", "mode_events.jsonl")[-1]["mode"] == "AUTONOMY_HOLD"
        refused = _resume_as_told(stack)
        given = wait_for_mode(stack, "TELEOP", timeout_s=5.0)
        control_s = (given["t_ns"] - cut_ns) / 1e9
        print(f"{control_s:.1f} s until the operator had control, {refused} refused")
        assert given["reason"] == "resumed by me"

        # Obeying the operator again: this also shows that commands kept coming.
        deadline = time.monotonic() + 10.0
        while (state := recorded_states(states_file)[-1])["v"] != 2.0:
            assert time.monotonic() < deadline, state
            time.sleep(0.2)
        assert state["estop_state"] == 0.0
        degraded = stream(stack, "rover", "mode_events.jsonl")[1]
        states = recorded_states(states_file)
        # A mode takes a moment to reach the simulator, and one step to act.
        settle_ns = 200_000_000
        _assert_stood_still(states, degraded["t_ns"] + settle_ns, returning["t_ns"])
        _assert_stood_still(states, held["t_ns"] + settle_ns, given["t_ns"])

        modes = [event["mode"] for event in stream(stack, "rover", "mode_events.jsonl")]
        assert modes == ["TELEOP", "LINK_DEGRADED", "AUTONOMY_RETURN", "AUTONOMY_HOLD", "TELEOP"]
