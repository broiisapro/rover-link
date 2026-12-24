"""Stack-level rover node checks (Epic 01).

Drives the real two-container stack: the publish rates of the teleop and
telemetry topics, every JSONL stream the rover nodes write against the frozen
pydantic schemas, and the link-loss failsafe when the base is stopped. The
module fixture brings the stack up and always tears it down.
"""

from __future__ import annotations

import json
import os
import re
import time
import uuid
from pathlib import Path

import pytest
from rover_link_harness import schemas
from rover_link_harness.compose import Compose

pytestmark = pytest.mark.docker

REPO_ROOT = Path(__file__).resolve().parents[2]

STATE_TOPIC = "/rl/rover/state"
TELEOP_TOPIC = "/rl/teleop/cmd"

STATE_HZ_RANGE = (7.0, 13.0)
TELEOP_HZ_RANGE = (16.0, 24.0)

STREAMS_BY_SIDE = {
    "base": ("teleop_tx.jsonl", "telemetry_rx.jsonl", "science_rx.jsonl"),
    "rover": (
        "teleop_rx.jsonl",
        "heartbeat_rx.jsonl",
        "telemetry_tx.jsonl",
        "science_tx.jsonl",
        "estop_events.jsonl",
    ),
}


def _topic_rate(stack, service: str, topic: str, seconds: float = 14.0) -> float:
    """Average receive rate of one topic on one side, via `ros2 topic hz`."""
    result = stack.exec(
        service,
        "timeout",
        "-k",
        "3",
        str(int(seconds)),
        "ros2",
        "topic",
        "hz",
        topic,
        "--window",
        "40",
        timeout=seconds + 45.0,
    )
    rates = re.findall(r"average rate: ([0-9.]+)", result.stdout)
    assert rates, f"no hz sample for {topic} on {service}:\n{result.stdout}\n{result.stderr}"
    return float(rates[-1])


def _read_stream(run_dir: Path, side: str, name: str) -> list[dict]:
    path = run_dir / side / name
    lines = [line for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
    records = []
    for index, line in enumerate(lines):
        try:
            records.append(json.loads(line))
        except json.JSONDecodeError:
            if index == len(lines) - 1:
                break
            raise
    return records


def _wait_for_stream(
    run_dir: Path, side: str, name: str, lines: int, timeout_s: float
) -> list[dict]:
    deadline = time.monotonic() + timeout_s
    path = run_dir / side / name
    records: list[dict] = []
    while time.monotonic() < deadline:
        if path.is_file():
            records = _read_stream(run_dir, side, name)
            if len(records) >= lines:
                return records
        time.sleep(0.5)
    raise AssertionError(
        f"{side}/{name} has {len(records)} lines after {timeout_s:.0f} s, expected >= {lines}"
    )


def _state_fields(stack, service: str) -> dict[str, str]:
    """One /rl/rover/state message from one side, as a field mapping."""
    result = stack.exec(
        service,
        "timeout",
        "-k",
        "3",
        "10",
        "ros2",
        "topic",
        "echo",
        "--once",
        STATE_TOPIC,
        timeout=30.0,
    )
    fields: dict[str, str] = {}
    for line in result.stdout.splitlines():
        if ":" in line:
            key, _, value = line.partition(":")
            fields[key.strip()] = value.strip()
    return fields


def _wait_for_estop_state(stack, service: str, expected: int, timeout_s: float) -> None:
    deadline = time.monotonic() + timeout_s
    fields: dict[str, str] = {}
    while time.monotonic() < deadline:
        fields = _state_fields(stack, service)
        if fields.get("estop_state") == str(expected):
            return
        time.sleep(1.0)
    raise AssertionError(f"estop_state is {fields.get('estop_state')!r}, expected {expected}")


@pytest.mark.docker
def test_baseline_stack_ready() -> None:
    """A baseline stack reaches readiness on both sides.

    The e-stop command is published once at startup and then once a second.
    Under the baseline profile its QoS is volatile, so the rover's readiness
    check misses the startup message unless the state is republished. This test
    runs before the module-wide tuned stack is created, so only one stack is up.
    """
    run_name = f"it-baseline-ready-{uuid.uuid4().hex[:8]}"
    (REPO_ROOT / "runs" / run_name).mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env.update(
        COMPOSE_PROJECT_NAME=f"rl-it-baseline-ready-{uuid.uuid4().hex[:8]}",
        RL_IMAGE=env.get("RL_IMAGE", "rover-link:dev"),
        RL_RERUN_MODE="off",
    )
    compose = Compose(repo_root=REPO_ROOT, env=env)
    try:
        compose.up(profile="baseline", run_dir=f"/runs/{run_name}")
    finally:
        compose.down()


@pytest.mark.docker
def test_topic_rates_match_the_contract(stack):
    state_hz = _topic_rate(stack, "base", STATE_TOPIC)
    assert STATE_HZ_RANGE[0] <= state_hz <= STATE_HZ_RANGE[1], (
        f"{STATE_TOPIC} at {state_hz:.2f} Hz, expected ~10 Hz"
    )

    teleop_hz = _topic_rate(stack, "rover", TELEOP_TOPIC)
    assert TELEOP_HZ_RANGE[0] <= teleop_hz <= TELEOP_HZ_RANGE[1], (
        f"{TELEOP_TOPIC} at {teleop_hz:.2f} Hz, expected ~20 Hz"
    )


@pytest.mark.docker
def test_streams_validate_against_frozen_schemas(stack):
    for side, names in STREAMS_BY_SIDE.items():
        for name in names:
            minimum = 0 if name == "estop_events.jsonl" else 2
            records = _wait_for_stream(stack.run_dir, side, name, lines=minimum, timeout_s=30.0)
            model = schemas.STREAMS[name]
            for record in records:
                model.model_validate(record)


def _set_param(stack, name: str, value: str) -> str:
    result = stack.exec("base", "ros2", "param", "set", "/driver_node", name, value, timeout=60.0)
    return result.stdout + result.stderr


def _wait_for_motion(stack, moving: bool, timeout_s: float) -> dict[str, str]:
    """Rover state once it drives, or once it stands still."""
    deadline = time.monotonic() + timeout_s
    fields: dict[str, str] = {}
    while time.monotonic() < deadline:
        fields = _state_fields(stack, "rover")
        still = float(fields.get("v", "nan")) == 0.0 and float(fields.get("w", "nan")) == 0.0
        if fields.get("estop_state") == "0" and still is not moving:
            return fields
        time.sleep(0.5)
    raise AssertionError(f"rover is not {'moving' if moving else 'still'}: {fields}")


@pytest.mark.docker
def test_rover_stands_still_without_commands_while_heartbeats_arrive(stack):
    _wait_for_estop_state(stack, "rover", expected=0, timeout_s=20.0)
    _wait_for_motion(stack, moving=True)

    paused = stack.exec("base", "pkill", "-STOP", "-f", "driver_node")
    assert paused.returncode == 0, paused.stderr
    try:
        _wait_for_motion(stack, moving=False)
        for _ in range(4):
            fields = _state_fields(stack, "rover")
            assert float(fields["v"]) == float(fields["w"]) == 0.0, fields
            assert fields["estop_state"] == "0", fields
    finally:
        stack.exec("base", "pkill", "-CONT", "-f", "driver_node")

    _wait_for_motion(stack, moving=True)


@pytest.mark.docker
def test_held_drive_stands_still_until_released(stack):
    """Longer than the default drive's longest stop, so a pause can't pass as a hold."""
    _wait_for_estop_state(stack, "rover", expected=0, timeout_s=20.0)

    assert "successful" in _set_param(stack, "hold_drive", "true")
    held = _wait_for_motion(stack, moving=False, timeout_s=15.0)
    time.sleep(5.0)
    later = _state_fields(stack, "rover")
    assert (later["x"], later["y"], later["yaw"]) == (held["x"], held["y"], held["yaw"])

    assert "successful" in _set_param(stack, "hold_drive", "false")
    _wait_for_motion(stack, moving=True, timeout_s=15.0)


@pytest.mark.docker
def test_drive_is_chosen_at_startup_only(stack):
    assert "read once at startup" in _set_param(stack, "teleop_profile", "ridge_occlusion")

    unknown = stack.exec(
        "base",
        "ros2",
        "run",
        "rover_teleop",
        "driver_node",
        "--ros-args",
        "-r",
        "__node:=driver_node_unknown_drive",
        "-p",
        "teleop_profile:=nowhere",
        timeout=60.0,
    )
    assert unknown.returncode != 0
    assert "unknown drive 'nowhere'" in unknown.stdout + unknown.stderr


@pytest.mark.docker
def test_rover_stands_still_without_commands_while_heartbeats_arrive(stack):
    _wait_for_estop_state(stack, "rover", expected=0, timeout_s=20.0)
    _wait_for_motion(stack, moving=True, timeout_s=20.0)

    paused = stack.exec("base", "pkill", "-STOP", "-f", "driver_node")
    assert paused.returncode == 0, paused.stderr
    try:
        _wait_for_motion(stack, moving=False, timeout_s=20.0)
        for _ in range(4):
            fields = _state_fields(stack, "rover")
            assert float(fields["v"]) == float(fields["w"]) == 0.0, fields
            assert fields["estop_state"] == "0", fields
    finally:
        stack.exec("base", "pkill", "-CONT", "-f", "driver_node")

    _wait_for_motion(stack, moving=True, timeout_s=20.0)


@pytest.mark.docker
def test_failsafe_when_base_stops(stack):
    _wait_for_estop_state(stack, "rover", expected=0, timeout_s=20.0)

    t_before_ns = time.time_ns()
    stopped = stack.compose("stop", "-t", "20", "base")
    assert stopped.returncode == 0, stopped.stderr

    deadline = time.monotonic() + 6.0
    fresh_event = None
    while time.monotonic() < deadline:
        events = _read_stream(stack.run_dir, "rover", "estop_events.jsonl")
        fresh = [
            event
            for event in events
            if event["event"] == "failsafe_engaged" and event["t_ns"] >= t_before_ns
        ]
        if fresh:
            fresh_event = fresh[0]
            break
        time.sleep(0.3)
    assert fresh_event is not None, "no fresh failsafe_engaged after stopping base"

    fields = _state_fields(stack, "rover")
    assert fields.get("estop_state") == "1", fields
    assert float(fields.get("v", "nan")) == 0.0, fields
    assert float(fields.get("w", "nan")) == 0.0, fields
