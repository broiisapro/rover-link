"""On two radios, video and science use ``radio24``, driving and telemetry ``radio900``.

Interface counters do not say what the bytes were. So one kind of sender is
paused at a time, and whatever stops flowing on each radio was its traffic.

Not measured here: the e-stop command, which is a few messages and would vanish
in the 5 % allowed on the wrong radio, link messages and small pictures.
``harness/tests/test_render_zenoh.py`` applies Zenoh's own rule to every topic.
"""

from __future__ import annotations

import contextlib
import os
import random
import time
import uuid
from collections.abc import Iterator
from pathlib import Path

import pytest
from rover_link_harness.compose import Compose

REPO_ROOT = Path(__file__).resolve().parents[2]
RADIOS = ("radio900", "radio24")
WINDOW_S = 30.0
MIN_SHARE = 0.95


@pytest.fixture(scope="module")
def dual_stack():
    run_name = f"it-dualmap-{uuid.uuid4().hex[:8]}"
    (REPO_ROOT / "runs" / run_name).mkdir(parents=True)
    env = os.environ | {
        "COMPOSE_PROJECT_NAME": f"rl-it-dualmap-{random.randrange(0, 1 << 32):08x}",
        "RL_RUN_DIR": f"/runs/{run_name}",
        "RL_RERUN_MODE": "off",
    }
    stack = Compose(repo_root=REPO_ROOT, env=env)
    try:
        stack.up(profile="tuned-dual", run_dir=env["RL_RUN_DIR"])
        time.sleep(15)  # the video bitrate climbs at first
        yield stack
    finally:
        stack.down()


def _shell(stack: Compose, side: str, script: str) -> str:
    result = stack.exec_in(side, ["bash", "-c", script])
    assert result.returncode == 0, f"{side}: {script}: {result.stdout}{result.stderr}"
    return result.stdout


def _sent_per_s(stack: Compose, side: str) -> dict[str, float]:
    """Bytes a second this side sends on each radio, over one window."""
    names = stack.radio_interfaces(side)
    files = " ".join(f"/sys/class/net/{names[radio]}/statistics/tx_bytes" for radio in RADIOS)
    # Clock and counters are read together, inside the container.
    read = f"date +%s%N; cat {files}"
    first = [int(value) for value in _shell(stack, side, read).split()]
    time.sleep(WINDOW_S)
    last = [int(value) for value in _shell(stack, side, read).split()]
    seconds = (last[0] - first[0]) / 1e9
    return {radio: (last[i] - first[i]) / seconds for i, radio in enumerate(RADIOS, start=1)}


@contextlib.contextmanager
def _paused(stack: Compose, side: str, nodes: tuple[str, ...]) -> Iterator[None]:
    if not nodes:
        yield
        return
    pattern = "|".join(f"/{node}( |$)" for node in nodes)
    count = _shell(stack, side, f"pgrep -cf '{pattern}'")
    assert int(count) >= len(nodes)
    _shell(stack, side, f"pkill -STOP -f '{pattern}'")
    try:
        time.sleep(2)
        yield
    finally:
        _shell(stack, side, f"pkill -CONT -f '{pattern}'")


def _traffic_of(stack: Compose, side: str, nodes: tuple[str, ...]) -> dict[str, float]:
    """What the side no longer sends on each radio while these nodes are paused."""
    running = _sent_per_s(stack, side)
    with _paused(stack, side, nodes):
        paused = _sent_per_s(stack, side)
    print(f"{side} {nodes}: running {running}, paused {paused}")
    return {radio: running[radio] - paused[radio] for radio in RADIOS}


VIDEO = ("encoder_node",)


@pytest.mark.docker
@pytest.mark.parametrize("attempt", [1, 2])
@pytest.mark.parametrize(
    ("side", "nodes", "without", "radio", "at_least"),
    [
        ("rover", VIDEO, (), "radio24", 20_000),
        ("base", ("driver_node", "heartbeat_node"), (), "radio900", 1_000),
        # The video rate goes up and down by more than these two send.
        ("rover", ("science_node",), VIDEO, "radio24", 1_000),
        ("rover", ("sim_node",), VIDEO, "radio900", 500),
    ],
    ids=["video", "teleop-and-heartbeats", "science", "telemetry"],
)
def test_traffic_uses_the_radio_of_its_class(
    dual_stack, side, nodes, without, radio, at_least, attempt
):
    with _paused(dual_stack, side, without):
        traffic = _traffic_of(dual_stack, side, nodes)
    assert traffic[radio] > at_least, traffic
    share = traffic[radio] / sum(max(value, 0.0) for value in traffic.values())
    print(f"{nodes}: {100 * share:.1f} % on {radio}")
    assert share >= MIN_SHARE, traffic
