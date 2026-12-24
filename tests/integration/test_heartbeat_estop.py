"""An operator e-stop while the reliable path to the rover is dead.

The e-stop command and its repeats travel over TCP, heartbeats over UDP. Here
every TCP packet between the two sides is dropped and every UDP packet has a
20 % chance of being lost, in both directions. The stop must still take effect
within 500 ms, and lifting it must still need the command.
"""

from __future__ import annotations

import json
import re
import time

import pytest
from rover_link_harness.impair.netem import parse_interface

pytestmark = pytest.mark.docker

STOP_LIMIT_NS = 500_000_000
LOSS_PCT = 20
PEER = {"rover": "base", "base": "rover"}
ARMED = "0"
OPERATOR = "2"
#: Whether the rover may drive after each event.
MAY_DRIVE = {
    "failsafe_engaged": False,
    "failsafe_rearmed": True,
    "operator_estop": False,
    "operator_clear": True,
}


def wait_until_armed(stack, timeout_s: float = 90.0) -> None:
    """Wait for the router, for readiness and for a rover that may drive.

    A ROS command that starts before the router never connects to it. The state
    decides at the end, not the events: a clean start logs none.
    """
    deadline = time.monotonic() + timeout_s
    while ":7447" not in stack.exec("rover", "ss", "-tln", timeout=30.0).stdout:
        assert time.monotonic() < deadline, "no router on the rover"
        time.sleep(0.5)
    ready = stack.exec("rover", "/opt/rl/ready.sh")
    assert ready.returncode == 0, ready.stdout + ready.stderr
    state: dict[str, str] = {}
    while time.monotonic() < deadline:
        state = _rover_state(stack)
        if state.get("estop_state") == ARMED:
            return
        time.sleep(0.5)
    raise AssertionError(f"the rover never armed: {state}")


def _interface(stack, side: str) -> str:
    result = stack.exec(
        side, "sh", "-c", f"ip -o route get $(getent hosts {PEER[side]} | cut -d' ' -f1)"
    )
    interface = parse_interface(result.stdout)
    assert interface, f"{side}: no interface in {result.stdout!r} {result.stderr!r}"
    return interface


def _block_tcp(stack, side: str, dev: str) -> None:
    """Everything loses 20 %; TCP is steered into a queue that loses all of it."""
    commands = (
        f"tc qdisc add dev {dev} root handle 1: prio bands 3 priomap {' '.join(['0'] * 16)}",
        f"tc qdisc add dev {dev} parent 1:1 handle 10: netem loss {LOSS_PCT}%",
        f"tc qdisc add dev {dev} parent 1:2 handle 20: netem loss 100%",
        f"tc filter add dev {dev} parent 1: protocol ip u32 match ip protocol 6 0xff flowid 1:2",
    )
    result = stack.exec(side, "sh", "-c", " && ".join(commands))
    assert result.returncode == 0, f"{side}: {result.stderr}"


def _dropped(stack, side: str, dev: str) -> dict[str, int]:
    """Packets dropped so far by each netem queue, by handle."""
    result = stack.exec(side, "tc", "-s", "-j", "qdisc", "show", "dev", dev)
    assert result.returncode == 0, result.stderr
    return {q["handle"]: q["drops"] for q in json.loads(result.stdout) if q["kind"] == "netem"}


def _estop_events(stack) -> list[dict]:
    path = stack.run_dir / "rover" / "estop_events.jsonl"
    text = path.read_text(encoding="utf-8") if path.is_file() else ""
    return [json.loads(line) for line in text.splitlines(keepends=True) if line.endswith("\n")]


def _wait_for_event(stack, name: str, after_ns: int, timeout_s: float) -> dict:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        for event in _estop_events(stack):
            if event["event"] == name and event["t_ns"] >= after_ns:
                return event
        time.sleep(0.2)
    raise AssertionError(f"no {name} within {timeout_s:.0f} s; events: {_estop_events(stack)}")


def _rover_state(stack) -> dict[str, str]:
    result = stack.exec(
        "rover", "timeout", "10", "ros2", "topic", "echo", "--once", "/rl/rover/state"
    )
    pairs = (line.partition(":") for line in result.stdout.splitlines() if ":" in line)
    return {key.strip(): value.strip() for key, _, value in pairs}


def _operator_sets(stack, engaged: bool) -> int:
    """Change the operator's e-stop at the base; return when the base did it."""
    value = str(engaged).lower()
    result = stack.exec("base", "ros2", "param", "set", "/heartbeat_node", "estop_engaged", value)
    assert "successful" in result.stdout, result.stdout + result.stderr
    pattern = re.compile(rf"operator e-stop engaged={engaged} t_ns=(\d+)")
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        stamps = pattern.findall(stack.compose("logs", "--no-color", "base").stdout)
        if stamps:
            return int(stamps[-1])
        time.sleep(0.5)
    raise AssertionError("the base never logged the operator's change")


def test_estop_arrives_by_heartbeat_when_the_command_cannot(stack) -> None:
    wait_until_armed(stack)
    devices = {side: _interface(stack, side) for side in PEER}

    try:
        for side, dev in devices.items():
            _block_tcp(stack, side, dev)
        time.sleep(2.0)

        pressed_ns = _operator_sets(stack, True)
        stop = _wait_for_event(stack, "operator_estop", pressed_ns, timeout_s=5.0)
        # If every heartbeat of the first half second is lost, the link-loss
        # failsafe is what stops the rover, so look at the state and not only
        # at who caused it.
        may_drive = True
        for event in _estop_events(stack):
            if event["t_ns"] <= pressed_ns + STOP_LIMIT_NS:
                may_drive = MAY_DRIVE[event["event"]]
        delay_ms = (stop["t_ns"] - pressed_ns) / 1e6
        print(f"operator e-stop reached the rover after {delay_ms:.0f} ms")
        assert not may_drive, (
            f"still driving 500 ms after the stop; it arrived at {delay_ms:.0f} ms"
        )

        state = _rover_state(stack)
        assert state.get("estop_state") == OPERATOR, state
        assert float(state["v"]) == 0.0 and float(state["w"]) == 0.0, state

        # Heartbeats now say "not engaged" again, but may not lift the stop.
        lifted_ns = _operator_sets(stack, False)
        time.sleep(3.0)
        assert _rover_state(stack).get("estop_state") == OPERATOR
        assert not [e for e in _estop_events(stack) if e["event"] == "operator_clear"]

        assert _dropped(stack, "base", devices["base"])["20:"] > 0, "no TCP packet was blocked"
    finally:
        for side, dev in devices.items():
            stack.exec(side, "tc", "qdisc", "del", "dev", dev, "root")

    # The command gets through once TCP recovers from its retransmission pause.
    _wait_for_event(stack, "operator_clear", lifted_ns, timeout_s=90.0)
