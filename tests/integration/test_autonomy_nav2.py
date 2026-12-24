"""Nav2 drives the rover: back after a blackout, and to a goal sent by hand.

Runs the rover on the image with Nav2, with docker/compose.nav.yaml starting
rover_autonomy's launch file as it would for a user.
"""

from __future__ import annotations

import math
import os
import random
import subprocess
import time
import uuid
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path

import pytest
import yaml
from rover_link_harness.compose import Compose
from test_autonomy_resume import stream, wait_for_mode
from test_heartbeat_estop import interface, rover_state, wait_until_armed

pytestmark = pytest.mark.nav

REPO_ROOT = Path(__file__).resolve().parents[2]
#: Nav2's goal tolerance, plus what the rover rolls on before it is told to stop.
CLOSE_M = 0.6
#: RoverState, in the order of its message file.
STATE_FIELDS = ("seq", "t_sent_ns", "x", "y", "yaw", "v", "w", "battery_pct", "estop_state")


class NavStack:
    """The overlay's stack, with the methods the other tests' helpers use."""

    def __init__(self, compose: Compose, run_dir: Path) -> None:
        self._compose = compose
        self.run_dir = run_dir

    def exec(self, side: str, *cmd: str, timeout: float = 120.0) -> subprocess.CompletedProcess:
        return self._compose.exec_in(side, cmd)

    def compose(self, *args: str) -> subprocess.CompletedProcess:
        return self._compose.compose_output(*args)


@contextmanager
def nav2_stack(params: dict | None = None) -> Iterator[NavStack]:
    """The rover on the image with Nav2; ``params`` are settings per node."""
    run_name = f"it-nav-{uuid.uuid4().hex[:8]}"
    run_dir = REPO_ROOT / "runs" / run_name
    run_dir.mkdir(parents=True)
    env = dict(os.environ)
    env.pop("RL_EXTRA_LAUNCH", None)
    env.setdefault("COMPOSE_PROJECT_NAME", f"rl-it-nav-{random.randrange(0, 1 << 32):08x}")
    env.update(RL_RUN_DIR=f"/runs/{run_name}", RL_RERUN_MODE="off")
    if params is not None:
        tree = {node: {"ros__parameters": values} for node, values in params.items()}
        (run_dir / "params.yaml").write_text(yaml.safe_dump(tree), encoding="utf-8")
        env["RL_PARAMS_OVERRIDE"] = f"/runs/{run_name}/params.yaml"
    compose = Compose(repo_root=REPO_ROOT, env=env, compose_files=["docker/compose.nav.yaml"])
    try:
        compose.up(profile="tuned", run_dir=env["RL_RUN_DIR"])
        yield NavStack(compose, run_dir)
    finally:
        log = compose.compose_output("logs", "--no-color", "--no-log-prefix", "rover").stdout
        (run_dir / "rover.log").write_text(log, encoding="utf-8")
        compose.down()


@pytest.fixture(scope="module")
def nav_stack() -> Iterator[NavStack]:
    with nav2_stack() as stack:
        yield stack


def wait_for_nav2(stack: NavStack, timeout_s: float = 60.0) -> None:
    deadline = time.monotonic() + timeout_s
    said = ""
    while time.monotonic() < deadline:
        said = stack.exec("rover", "ros2", "lifecycle", "get", "/bt_navigator").stdout
        if "active [3]" in said.splitlines():  # after warnings from Zenoh
            return
        time.sleep(1.0)
    raise AssertionError(f"Nav2 is not active: {said!r}")


def position(stack: NavStack) -> tuple[float, float]:
    state = rover_state(stack)
    return float(state["x"]), float(state["y"])


def follow_the_state(stack: NavStack) -> Path:
    """Have the rover write its state to a file, ten times a second.

    Asking for it takes a second or more each time, and what the blackout waits
    for lasts less than that.
    """
    path = stack.run_dir / "rover" / "state.csv"
    echo = "PYTHONUNBUFFERED=1 ros2 topic echo --csv /rl/rover/state"
    started = stack.compose(
        "exec", "-d", "rover", "sh", "-c", f"{echo} > $RL_RUN_DIR/rover/{path.name}"
    )
    assert started.returncode == 0, started.stderr
    return path


def recorded_states(path: Path) -> list[dict[str, float]]:
    lines = path.read_text(encoding="utf-8").splitlines(keepends=True) if path.is_file() else []
    rows = [line.split(",") for line in lines if line.endswith("\n")]
    return [
        dict(zip(STATE_FIELDS, map(float, row), strict=True))
        for row in rows
        if len(row) == len(STATE_FIELDS)
    ]


def _prepare_the_cut(stack: NavStack, devices: dict[str, str]) -> Path:
    """Both sides cut the link as soon as the returned file exists.

    A command sent at that moment would come a second or more too late.
    """
    signal = stack.run_dir / "cut"
    for side, dev in devices.items():
        wait = f"while [ ! -e $RL_RUN_DIR/{signal.name} ]; do sleep 0.05; done"
        cut = f"tc qdisc add dev {dev} root netem loss 100%"
        waiting = stack.compose("exec", "-d", side, "sh", "-c", f"{wait}; {cut}")
        assert waiting.returncode == 0, waiting.stderr
    return signal


def _wait_until_away_from_the_last_breadcrumb(
    stack: NavStack, states: Path, timeout_s: float = 90.0
) -> None:
    """Return while the rover drives straight and has something to drive back.

    Breadcrumbs are 2 m apart, and the rover drives on until the link is cut.
    """
    deadline = time.monotonic() + timeout_s
    state = None
    while time.monotonic() < deadline:
        state = (recorded_states(states) or [None])[-1]
        crumbs = stream(stack, "rover", "breadcrumbs.jsonl")
        if state and crumbs and state["v"] >= 0.45:
            last = crumbs[-1]["x"], crumbs[-1]["y"]
            if 1.0 <= math.dist((state["x"], state["y"]), last) <= 1.3:
                return
        time.sleep(0.05)
    raise AssertionError(f"never on a straight between two breadcrumbs, last at {state}")


def _pose(x: float, y: float) -> str:
    position = f"position: {{x: {x}, y: {y}}}"
    return f"{{header: {{frame_id: odom}}, pose: {{{position}, orientation: {{w: 1.0}}}}}}"


def _send_goal(stack: NavStack, action: str, kind: str, goal: str) -> str:
    command = ("timeout", "90", "ros2", "action", "send_goal", action, f"nav2_msgs/action/{kind}")
    result = stack.exec("rover", *command, goal)
    return result.stdout + result.stderr


def test_nav2_is_ready(nav_stack: NavStack) -> None:
    wait_until_armed(nav_stack)
    wait_for_nav2(nav_stack)
    actions = nav_stack.exec("rover", "ros2", "action", "list").stdout.split()
    assert "/navigate_to_pose" in actions


def test_the_rover_drives_back_after_a_blackout(nav_stack: NavStack) -> None:
    wait_for_mode(nav_stack, "TELEOP", timeout_s=30.0)
    devices = {side: interface(nav_stack, side) for side in ("base", "rover")}
    states = follow_the_state(nav_stack)
    signal = _prepare_the_cut(nav_stack, devices)
    _wait_until_away_from_the_last_breadcrumb(nav_stack, states)
    signal.touch()
    held = wait_for_mode(nav_stack, "AUTONOMY_HOLD", timeout_s=40.0)
    returned_to = position(nav_stack)
    for side in devices:
        shown = nav_stack.exec(side, "tc", "qdisc", "show").stdout
        assert "loss 100%" in shown, f"{side} was never cut: {shown}"
    for side, dev in devices.items():
        assert nav_stack.exec(side, "tc", "qdisc", "del", "dev", dev, "root").returncode == 0

    assert held["reason"] == "arrived"
    events = stream(nav_stack, "rover", "mode_events.jsonl")
    assert [event["mode"] for event in events] == [
        "TELEOP",
        "LINK_DEGRADED",
        "AUTONOMY_RETURN",
        "AUTONOMY_HOLD",
    ]
    target = events[2]["target_x"], events[2]["target_y"]
    before = [
        state for state in recorded_states(states) if state["t_sent_ns"] <= events[2]["t_ns"]
    ][-1]
    stopped_at = before["x"], before["y"]
    assert math.dist(stopped_at, target) > CLOSE_M, "nothing to drive back, so this proves nothing"
    assert math.dist(returned_to, target) <= CLOSE_M


def test_a_goal_sent_by_hand_is_reached(nav_stack: NavStack) -> None:
    # The mode manager would keep the wheels from Nav2 while the link is up.
    assert nav_stack.exec("rover", "pkill", "-f", "mode_manager_node").returncode == 0
    mode = ("/rl/autonomy/mode", "rover_link_msgs/msg/LinkMode", "{mode: AUTONOMY_RETURN}")
    announce = ("exec", "-d", "rover", "ros2", "topic", "pub", "-r", "5", *mode)
    assert nav_stack.compose(*announce).returncode == 0

    x, y = position(nav_stack)
    goal = x - 8.0, y + 6.0  # 10 m away
    said = _send_goal(nav_stack, "/navigate_to_pose", "NavigateToPose", f"{{pose: {_pose(*goal)}}}")
    assert "Goal finished with status: SUCCEEDED" in said, said[-1500:]
    assert math.dist(position(nav_stack), goal) <= CLOSE_M


def test_there_is_a_way_back_from_the_far_end_of_the_longest_drive(nav_stack: NavStack) -> None:
    request = f"{{start: {_pose(301.0, 0.0)}, goal: {_pose(290.0, 0.0)}, use_start: true}}"
    said = _send_goal(nav_stack, "/compute_path_to_pose", "ComputePathToPose", request)
    assert "Goal finished with status: SUCCEEDED" in said, said[-1500:]
