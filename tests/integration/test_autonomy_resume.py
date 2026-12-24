"""After a blackout the operator's commands do nothing until they resume.

The mode manager runs next to the rover's own nodes in the main image. That
image has no Nav2, so the rover holds where it lost the link instead of driving
back; who may drive it afterwards is the same question either way.
"""

from __future__ import annotations

import json
import time

import pytest
from rover_link_harness import schemas
from test_heartbeat_estop import interface, rover_state, wait_until_armed

pytestmark = pytest.mark.docker

ARMED = "0"


def stream(stack, side: str, name: str) -> list[dict]:
    path = stack.run_dir / side / name
    text = path.read_text(encoding="utf-8") if path.is_file() else ""
    return [json.loads(line) for line in text.splitlines(keepends=True) if line.endswith("\n")]


def wait_for_mode(stack, mode: str, timeout_s: float) -> dict:
    deadline = time.monotonic() + timeout_s
    seen: list[dict] = []
    while time.monotonic() < deadline:
        seen = stream(stack, "rover", "mode_events.jsonl")
        if seen and seen[-1]["mode"] == mode:
            return seen[-1]
        time.sleep(0.2)
    log = stack.run_dir / "rover" / "mode_manager.log"
    said = log.read_text()[-2000:] if log.is_file() else ""
    raise AssertionError(f"no {mode} within {timeout_s} s: {seen}\n{said}")


def _moving(state: dict[str, str]) -> bool:
    return float(state["v"]) != 0.0 or float(state["w"]) != 0.0


def _wait_until_moving(stack, timeout_s: float = 20.0) -> None:
    deadline = time.monotonic() + timeout_s
    state: dict[str, str] = {}
    while time.monotonic() < deadline:
        state = rover_state(stack)
        if "v" in state and _moving(state):
            return
    raise AssertionError(f"the rover stands still: {state}")


def _start_mode_manager(stack) -> None:
    run = "ros2 run rover_autonomy mode_manager_node >> $RL_RUN_DIR/rover/mode_manager.log 2>&1"
    assert stack.compose("exec", "-d", "rover", "sh", "-c", run).returncode == 0


def _resume(stack) -> None:
    resumed = stack.exec(
        "base",
        "ros2",
        "run",
        "rover_teleop",
        "resume_node",
        "--ros-args",
        "-p",
        "operator_name:=me",
    )
    assert resumed.returncode == 0, resumed.stdout + resumed.stderr
    assert "RESUMED: the operator has control" in resumed.stdout
    assert wait_for_mode(stack, "TELEOP", timeout_s=5.0)["reason"] == "resumed by me"


def test_no_teleop_after_autonomy_without_ack(stack) -> None:
    wait_until_armed(stack)
    _start_mode_manager(stack)
    wait_for_mode(stack, "TELEOP", timeout_s=30.0)
    _wait_until_moving(stack)
    time.sleep(5.0)  # some good driving, for a breadcrumb

    devices = {side: interface(stack, side) for side in ("rover", "base")}
    for side, dev in devices.items():
        cut = stack.exec(side, "tc", "qdisc", "add", "dev", dev, "root", "netem", "loss", "100%")
        assert cut.returncode == 0, cut.stderr
    held = wait_for_mode(stack, "AUTONOMY_HOLD", timeout_s=20.0)
    assert held["reason"] == "return failed: navigation is not installed"
    for side, dev in devices.items():
        assert stack.exec(side, "tc", "qdisc", "del", "dev", dev, "root").returncode == 0

    wait_until_armed(stack)
    # The link is back and the driver never stopped sending. For 6 s, long
    # enough to count as healthy, none of it may move the rover.
    watch_ns = time.time_ns()
    deadline = time.monotonic() + 6.0
    while time.monotonic() < deadline:
        state = rover_state(stack)
        assert not _moving(state), state
    fresh = [
        record
        for record in stream(stack, "rover", "teleop_rx.jsonl")
        if record["t_recv_ns"] > watch_ns and not record["stale"]
    ]
    assert len(fresh) > 60, "hardly any command arrived, so this proves nothing"
    assert state["estop_state"] == ARMED, state

    _resume(stack)
    _wait_until_moving(stack)

    modes = [event["mode"] for event in stream(stack, "rover", "mode_events.jsonl")]
    assert modes == ["TELEOP", "LINK_DEGRADED", "AUTONOMY_RETURN", "AUTONOMY_HOLD", "TELEOP"]
    for name in ("mode_events.jsonl", "breadcrumbs.jsonl"):
        records = stream(stack, "rover", name)
        assert records, name
        for record in records:
            schemas.OPTIONAL_STREAMS[name].model_validate(record)


def test_a_restarted_mode_manager_waits_for_the_operator(stack) -> None:
    """The link is fine and the driver sends, but nobody knows what happened before."""
    wait_until_armed(stack)
    _wait_until_moving(stack)

    node = "lib/rover_autonomy/mode_manager_node"
    assert stack.exec("rover", "pkill", "-KILL", "-f", node).returncode == 0
    _start_mode_manager(stack)
    assert wait_for_mode(stack, "AUTONOMY_HOLD", timeout_s=30.0)["reason"] == "restarted"

    time.sleep(1.0)
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        state = rover_state(stack)
        assert not _moving(state), state
        assert state["estop_state"] == ARMED, state

    _resume(stack)
    _wait_until_moving(stack)
