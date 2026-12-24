"""One node dies and is started again on the real stack. The rover must not move
because of it: neither lifts a stop, neither assumes a link nobody has proven."""

from __future__ import annotations

import json
import time

import pytest
from test_heartbeat_estop import ARMED, OPERATOR, rover_state, wait_until_armed

pytestmark = pytest.mark.docker


def _records(stack, side: str, name: str) -> list[dict]:
    path = stack.run_dir / side / name
    lines = path.read_text(encoding="utf-8").splitlines(keepends=True) if path.is_file() else []
    return [json.loads(line) for line in lines if line.endswith("\n")]


def _restart(stack, side: str, package: str, node: str) -> int:
    """Kill the node, start a new one; return the rover's time between the two."""
    killed = stack.exec(side, "pkill", "-KILL", "-f", f"lib/{package}/{node}")
    assert killed.returncode == 0, killed.stderr
    time.sleep(1.0)
    assert stack.exec(side, "pgrep", "-f", f"lib/{package}/{node}").returncode != 0
    between_ns = int(stack.exec("rover", "date", "+%s%N").stdout)
    started = stack.compose("exec", "-d", side, "ros2", "run", package, node)
    assert started.returncode == 0, started.stderr
    return between_ns


def _set_stop(stack, engaged: bool) -> None:
    value = str(engaged).lower()
    result = stack.exec("base", "ros2", "param", "set", "/heartbeat_node", "estop_engaged", value)
    assert "successful" in result.stdout, result.stdout + result.stderr


def _wait_for_state(stack, estop_state: str, timeout_s: float = 20.0) -> None:
    deadline = time.monotonic() + timeout_s
    state: dict[str, str] = {}
    while time.monotonic() < deadline:
        state = rover_state(stack)
        if state.get("estop_state") == estop_state:
            return
        time.sleep(0.2)
    raise AssertionError(f"expected estop_state={estop_state}; the rover says {state}")


def test_restarting_the_heartbeats_does_not_lift_the_operators_stop(stack) -> None:
    wait_until_armed(stack)
    _set_stop(stack, True)
    _wait_for_state(stack, OPERATOR)

    between_ns = _restart(stack, "base", "rover_teleop", "heartbeat_node")
    deadline = time.monotonic() + 30.0
    fresh: list[dict] = []
    # Three seconds of heartbeats, so the repeated "not engaged" came as well.
    while len(fresh) < 30:
        assert time.monotonic() < deadline, f"only {len(fresh)} heartbeats after the restart"
        fresh = [r for r in _records(stack, "rover", "heartbeat_rx.jsonl")]
        fresh = [r for r in fresh if r["t_sent_ns"] > between_ns]
        time.sleep(0.5)
    for _ in range(3):
        state = rover_state(stack)
        assert state["estop_state"] == OPERATOR, state
        assert float(state["v"]) == float(state["w"]) == 0.0, state

    # The new node says "not engaged" already, so the stop is engaged again first.
    _set_stop(stack, True)
    _set_stop(stack, False)
    _wait_for_state(stack, ARMED)


def test_a_restarted_rover_waits_for_a_second_of_heartbeats(stack) -> None:
    wait_until_armed(stack)

    between_ns = _restart(stack, "rover", "rover_sim", "sim_node")
    deadline = time.monotonic() + 30.0
    events: list[dict] = []
    while len(events) < 2:
        assert time.monotonic() < deadline, f"after the restart: {events}"
        events = _records(stack, "rover", "estop_events.jsonl")
        events = [event for event in events if event["t_ns"] > between_ns]
        time.sleep(0.2)
    assert [event["event"] for event in events[:2]] == ["failsafe_engaged", "failsafe_rearmed"]
    assert events[1]["t_ns"] - events[0]["t_ns"] >= 1_000_000_000
