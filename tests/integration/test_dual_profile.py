"""The ``tuned-dual`` profile on a running stack with two radios."""

from __future__ import annotations

import itertools
import json
import os
import random
import re
import shutil
import time
import uuid
from pathlib import Path

import pytest
from rover_link_harness.compose import Compose

REPO_ROOT = Path(__file__).resolve().parents[2]


# The routers give up a silent link after 60 s, and then the hard part starts.
OUTAGE_S = 95.0
# The rover stops by itself when no heartbeat arrives for this long.
FAILSAFE_MS = 500
BACK_WITHIN_S = 30.0
# Video has a radio of its own, so it goes on while the control radio is dead.
VIDEO_GAP_MS = 5_000


@pytest.fixture(scope="module")
def dual(tmp_path_factory):
    # Until the profile has a budget of its own, use the one for a single radio.
    tmp_path = tmp_path_factory.mktemp("dual")
    configs = tmp_path / "configs"
    shutil.copytree(REPO_ROOT / "configs", configs)
    budget = configs / "profiles/tuned-dual/budget.yaml"
    if not budget.is_file():
        shutil.copy2(configs / "profiles/tuned/budget.yaml", budget)
    overlay = tmp_path / "configs.yaml"
    mount = f"    volumes: ['{configs}:/opt/rl/configs:ro']\n"
    overlay.write_text(f"services:\n  rover:\n{mount}  base:\n{mount}", encoding="utf-8")

    run_name = f"it-dualprofile-{uuid.uuid4().hex[:8]}"
    run_dir = REPO_ROOT / "runs" / run_name
    run_dir.mkdir(parents=True)
    env = dict(os.environ)
    env.update(
        COMPOSE_PROJECT_NAME=f"rl-it-dualprofile-{random.randrange(0, 1 << 32):08x}",
        RL_RUN_DIR=f"/runs/{run_name}",
        RL_RERUN_MODE="off",
    )
    stack = Compose(repo_root=REPO_ROOT, env=env, compose_files=[overlay])
    try:
        stack.up(profile="tuned-dual", run_dir=env["RL_RUN_DIR"])
        yield stack, run_dir
    finally:
        stack.down()


def _cut(stack: Compose, radio: str) -> None:
    for side in ("rover", "base"):
        interface = stack.radio_interfaces(side)[radio]
        command = ["tc", "qdisc", "add", "dev", interface, "root", "netem", "loss", "100%"]
        assert stack.exec_in(side, command).returncode == 0


def _restore(stack: Compose, radio: str) -> None:
    for side in ("rover", "base"):
        interface = stack.radio_interfaces(side)[radio]
        assert stack.exec_in(side, ["tc", "qdisc", "del", "dev", interface, "root"]).returncode == 0


def _rate(stack: Compose, radio: str, seconds: float = 3.0) -> float:
    """Bytes a second that the rover sends over this radio."""
    path = f"/sys/class/net/{stack.radio_interfaces('rover')[radio]}/statistics/tx_bytes"
    first = int(stack.exec_in("rover", ["cat", path]).stdout)
    start = time.monotonic()
    time.sleep(seconds)
    last = int(stack.exec_in("rover", ["cat", path]).stdout)
    return (last - first) / (time.monotonic() - start)


def _wait_for_rate(stack: Compose, radio: str, wanted: float) -> tuple[float, float]:
    start = time.monotonic()
    while True:
        rate = _rate(stack, radio)
        took = time.monotonic() - start
        if rate >= wanted or took > BACK_WITHIN_S:
            return rate, took


@pytest.fixture(scope="module")
def normal(dual) -> dict[str, float]:
    """What each radio carries before any outage, in bytes a second.

    Measured once and not at the start of each test: for a while after an outage
    a radio can still carry traffic of the other one. The smallest of a few
    values, because the nodes announce themselves at the start.
    """
    stack, _ = dual
    rates = {radio: min(_rate(stack, radio) for _ in range(5)) for radio in ("radio900", "radio24")}
    print(f"normal B/s: {rates}")
    return rates


def _wait_until_quiet(stack: Compose, radio: str, limit: float) -> tuple[float, float]:
    start = time.monotonic()
    while True:
        rate = _rate(stack, radio)
        took = time.monotonic() - start
        if rate <= limit or took > BACK_WITHIN_S:
            return rate, took


def _longest_gap_ms(path: Path, start_ns: int, end_ns: int) -> float:
    times = [start_ns]
    for line in path.read_text(encoding="utf-8").splitlines():
        try:
            t_ns = json.loads(line)["t_recv_ns"]
        except json.JSONDecodeError:
            continue  # the line being written
        if start_ns <= t_ns <= end_ns:
            times.append(t_ns)
    times.append(end_ns)
    return max(b - a for a, b in itertools.pairwise(times)) / 1e6


@pytest.mark.docker
def test_routers_open_four_links_in_order(dual):
    stack, run_dir = dual
    addresses = {}
    for radio in ("radio900", "radio24"):
        found = stack.exec_in("rover", ["getent", "ahostsv4", f"rover-{radio}"])
        addresses[found.stdout.split()[0]] = radio
    log = (run_dir / "base/zenohd.log").read_text(encoding="utf-8", errors="replace")
    opened = [
        (match[1], addresses[match[2]])
        for line in log.splitlines()
        if "New transport link opened" in line
        and (match := re.search(r"dst: (tcp|udp)/([\d.]+):7447", line))
    ]
    assert opened == [
        ("tcp", "radio900"),
        ("udp", "radio900"),
        ("tcp", "radio24"),
        ("udp", "radio24"),
    ], log


@pytest.mark.docker
def test_a_long_outage_of_the_video_radio_does_not_reach_control(dual, normal):
    """Every link shares one Zenoh session, so a dead radio can stop the other one.

    Neither radio has a rate limit here, so radio900 always has room for control.
    """
    stack, run_dir = dual
    before = normal["radio24"]
    assert before > 20_000

    start_ns = time.time_ns()
    _cut(stack, "radio24")
    time.sleep(OUTAGE_S)
    _restore(stack, "radio24")
    rate, took = _wait_for_rate(stack, "radio24", before / 2)
    control, control_took = _wait_until_quiet(stack, "radio900", normal["radio900"] * 2)
    # The way back counts too: that is when traffic moves between the radios.
    end_ns = time.time_ns()

    gaps = {
        name: _longest_gap_ms(run_dir / "rover" / f"{name}_rx.jsonl", start_ns, end_ns)
        for name in ("heartbeat", "teleop")
    }
    print(
        f"longest gap in ms: {gaps}; radio24 {before:.0f} B/s, then {rate:.0f} after {took:.0f} s; "
        f"radio900 {control:.0f} B/s another {control_took:.0f} s later"
    )
    assert max(gaps.values()) < FAILSAFE_MS
    assert rate >= before / 2, "radio24 is back, but nothing uses it"
    assert control <= normal["radio900"] * 2, "radio24 is back, but radio900 still has its traffic"


@pytest.mark.docker
def test_the_control_radio_is_used_again_after_an_outage(dual, normal):
    stack, run_dir = dual
    before = normal["radio900"]
    assert before > 1_000
    start_ns = time.time_ns()
    _cut(stack, "radio900")
    time.sleep(OUTAGE_S)
    _restore(stack, "radio900")
    rate, took = _wait_for_rate(stack, "radio900", before / 2)
    gap = _longest_gap_ms(run_dir / "base/video_rx.jsonl", start_ns, time.time_ns())
    print(
        f"radio900 {before:.0f} B/s, then {rate:.0f} after {took:.0f} s; "
        f"longest gap in the video {gap:.0f} ms"
    )
    assert rate >= before / 2, "radio900 is back, but nothing uses it"
    assert gap < VIDEO_GAP_MS
