"""Closed-loop adaptive bitrate under a rate cap (Epic 03, issue #99).

The test drives the real two-container stack through the whole loop: a rate
cap makes the receiver report loss or RTT growth, the governor estimates
capacity, allocates the budget and commands a lower encoder bitrate; removing
the cap lets the controller climb again. A second baseline stack under the
same cap keeps its 2000 kbit/s pin and accumulates a higher video stall rate,
which is the comparison the tuned profile has to win.
"""

from __future__ import annotations

import json
import os
import re
import subprocess
import time
import uuid
from dataclasses import dataclass
from pathlib import Path

import pytest
from rover_link_harness.metrics import stall_stats

pytestmark = pytest.mark.docker

REPO_ROOT = Path(__file__).resolve().parents[2]
COMPOSE_BASE = [
    "docker",
    "compose",
    "--project-directory",
    str(REPO_ROOT),
    "-f",
    str(REPO_ROOT / "docker" / "compose.yaml"),
]

CAP_KBIT = 800
CAP_DEADLINE_S = 20.0
RECOVERY_DEADLINE_S = 40.0
RECOVERY_TARGET_KBPS = 1500
MIN_DISPLAYABLE_FPS = 12.0


@dataclass
class BaselineStack:
    env: dict[str, str]
    run_dir: Path


def _read_jsonl(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    records: list[dict] = []
    with path.open(encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if line:
                try:
                    records.append(json.loads(line))
                except json.JSONDecodeError:
                    continue
    return records


def _latest_bitrate(run_dir: Path) -> tuple[int, str] | None:
    records = _read_jsonl(run_dir / "rover" / "bitrate.jsonl")
    if not records:
        return None
    last = records[-1]
    return int(last["bitrate_kbps"]), str(last.get("reason", ""))


def _wait_for_ready(env: dict[str, str], timeout_s: float = 120.0) -> None:
    deadline = time.monotonic() + timeout_s
    result = None
    while time.monotonic() < deadline:
        result = subprocess.run(
            COMPOSE_BASE + ["exec", "-T", "base", "/opt/rl/ready.sh"],
            env=env,
            capture_output=True,
            text=True,
            timeout=60.0,
        )
        if result.returncode == 0:
            return
        time.sleep(2.0)
    detail = "" if result is None else f"\n{result.stdout}\n{result.stderr}"
    raise AssertionError(f"base not ready after {timeout_s:.0f} s{detail}")


def _exec(env: dict[str, str], service: str, *cmd: str, timeout: float = 60.0):
    return subprocess.run(
        COMPOSE_BASE + ["exec", "-T", service, *cmd],
        env=env,
        capture_output=True,
        text=True,
        timeout=timeout,
    )


def _peer_ip(env: dict[str, str], side: str, peer: str) -> str:
    result = _exec(env, side, "getent", "hosts", peer)
    assert result.returncode == 0 and result.stdout.split(), result.stderr
    return result.stdout.split()[0]


def _iface(env: dict[str, str], side: str, peer_ip: str) -> str:
    result = _exec(env, side, "ip", "-o", "route", "get", peer_ip)
    assert result.returncode == 0, result.stderr
    match = re.search(r"dev (\S+)", result.stdout)
    assert match, result.stdout
    return match.group(1)


def _apply_rate_cap(env: dict[str, str], kbit: int) -> dict[str, str]:
    ifaces: dict[str, str] = {}
    for side, peer in (("rover", "base"), ("base", "rover")):
        iface = _iface(env, side, _peer_ip(env, side, peer))
        result = _exec(
            env,
            side,
            "tc",
            "qdisc",
            "replace",
            "dev",
            iface,
            "root",
            "netem",
            "rate",
            f"{kbit}kbit",
        )
        assert result.returncode == 0, f"{side}: {result.stderr}"
        ifaces[side] = iface
    return ifaces


def _clear_rate_cap(env: dict[str, str], ifaces: dict[str, str]) -> None:
    for side, iface in ifaces.items():
        _exec(env, side, "tc", "qdisc", "del", "dev", iface, "root")


def _video_metrics(run_dir: Path, window_s: float = 8.0):
    records = _read_jsonl(run_dir / "base" / "video_rx.jsonl")
    assert records, "no video_rx.jsonl records"
    t_hi_ns = max(record["t_recv_ns"] for record in records)
    t_lo_ns = t_hi_ns - int(window_s * 1e9)
    return stall_stats(records, t_lo_ns, t_hi_ns)


def _source_kbps(run_dir: Path, window_s: float = 5.0) -> float:
    """Measured clean-link encoder rate over the last ``window_s`` seconds."""
    records = _read_jsonl(run_dir / "rover" / "video_tx.jsonl")
    if not records:
        return 0.0
    t_hi_ns = max(record["t_sent_ns"] for record in records)
    t_lo_ns = t_hi_ns - int(window_s * 1e9)
    total_bytes = sum(
        record["bytes"] for record in records if t_lo_ns <= record["t_sent_ns"] <= t_hi_ns
    )
    return total_bytes * 8 / 1000.0 / window_s


def _wait_for_bitrate(
    run_dir: Path,
    predicate,
    deadline_s: float,
    description: str,
) -> tuple[int, str]:
    deadline = time.monotonic() + deadline_s
    latest = _latest_bitrate(run_dir)
    while time.monotonic() < deadline:
        latest = _latest_bitrate(run_dir)
        if latest is not None and predicate(latest[0]):
            return latest
        time.sleep(0.5)
    assert latest is not None, "no bitrate.jsonl records"
    raise AssertionError(
        f"{description} within {deadline_s:.0f} s; last target {latest[0]} kbit/s ({latest[1]})"
    )


@pytest.fixture(scope="module")
def baseline_stack() -> BaselineStack:
    image = os.environ.get("RL_IMAGE", "rover-link:dev")
    present = subprocess.run(["docker", "image", "inspect", image], capture_output=True, text=True)
    if present.returncode != 0:
        pytest.fail(f"image {image!r} not found; build it first (make image) or set RL_IMAGE")

    project = f"rl-it-abr-baseline-{uuid.uuid4().hex[:8]}"
    run_name = f"it-abr-baseline-{uuid.uuid4().hex[:8]}"
    run_dir = REPO_ROOT / "runs" / run_name
    run_dir.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env.update(
        COMPOSE_PROJECT_NAME=project,
        RL_IMAGE=image,
        RL_PROFILE="baseline",
        RL_RUN_DIR=f"/runs/{run_name}",
    )
    up = subprocess.run(
        COMPOSE_BASE + ["up", "-d"], env=env, capture_output=True, text=True, timeout=600.0
    )
    if up.returncode != 0:
        subprocess.run(
            COMPOSE_BASE + ["down", "-v", "--remove-orphans"],
            env=env,
            capture_output=True,
            timeout=300.0,
        )
        pytest.fail(f"baseline compose up failed:\n{up.stdout}\n{up.stderr}")
    try:
        yield BaselineStack(env=env, run_dir=run_dir)
    finally:
        subprocess.run(
            COMPOSE_BASE + ["down", "-v", "--remove-orphans"],
            env=env,
            capture_output=True,
            timeout=300.0,
        )


@pytest.mark.docker
def test_abr_closed_loop_under_rate_cap(stack, baseline_stack):
    """Tuned adapts to an 800 kbit/s cap and recovers; baseline does not."""
    _wait_for_ready(stack.env)
    source_kbps = _source_kbps(stack.run_dir)
    if source_kbps < 0.9 * RECOVERY_TARGET_KBPS:
        pytest.skip(
            f"production video source delivers only {source_kbps:.0f} kbit/s; "
            f"the {RECOVERY_TARGET_KBPS} kbit/s recovery check needs the richer "
            "source from issue #89"
        )

    cap_ifaces = _apply_rate_cap(stack.env, CAP_KBIT)
    try:
        target = _wait_for_bitrate(
            stack.run_dir,
            lambda kbps: kbps < CAP_KBIT,
            CAP_DEADLINE_S,
            f"bitrate target did not drop below the {CAP_KBIT} kbit/s cap",
        )
        assert target[1] == "abr", target

        # Give the controller a few seconds on its new target, then measure
        # what the viewer actually sees.
        time.sleep(5.0)
        tuned_capped = _video_metrics(stack.run_dir)
        assert tuned_capped.displayable_fps >= MIN_DISPLAYABLE_FPS, (
            f"displayable fps {tuned_capped.displayable_fps:.1f} below "
            f"{MIN_DISPLAYABLE_FPS} with the cap applied"
        )
    finally:
        _clear_rate_cap(stack.env, cap_ifaces)

    _wait_for_bitrate(
        stack.run_dir,
        lambda kbps: kbps > RECOVERY_TARGET_KBPS,
        RECOVERY_DEADLINE_S,
        "bitrate target did not climb above "
        f"{RECOVERY_TARGET_KBPS} kbit/s after the cap was removed",
    )

    _wait_for_ready(baseline_stack.env)
    baseline_ifaces = _apply_rate_cap(baseline_stack.env, CAP_KBIT)
    try:
        time.sleep(20.0)
        pinned = _latest_bitrate(baseline_stack.run_dir)
        assert pinned is not None, "no baseline bitrate.jsonl records"
        assert pinned == (2000, "baseline"), f"baseline target changed: {pinned}"

        baseline_capped = _video_metrics(baseline_stack.run_dir)
        assert baseline_capped.pct > tuned_capped.pct, (
            f"baseline stall {baseline_capped.pct:.1f} % is not above the tuned "
            f"{tuned_capped.pct:.1f} % under the same cap"
        )
    finally:
        _clear_rate_cap(baseline_stack.env, baseline_ifaces)
