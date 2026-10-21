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
import subprocess
import time
import uuid
from dataclasses import dataclass
from pathlib import Path

import pytest
from rover_link_harness.impair.netem import NetemBackend
from rover_link_harness.metrics import stall_stats
from rover_link_harness.schemas import ConditionParams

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
# The controller overshoots on the way down: while the queue is congested the
# receiver reports are lost with the video, the stale-evidence rule (K44)
# decays the estimate to the floor, and the target recovers only once the
# queue drains. The viewer keeps 12 fps within a few seconds of the target
# bottoming out, so the cap phase allows this adaptation before measuring.
CAPPED_FPS_DEADLINE_S = 30.0
# Queue depth for the cap. The harness derives 10 packets (about 100 ms of
# full-size packets) for 800 kbit/s, which is too small for an H.264 keyframe
# burst: every keyframe after the first was lost and the receiver stayed
# non-displayable for the whole cap. 30 packets still keeps the RTT signal
# bounded (netem's own default is 1000 packets, which buffered seconds of
# video). The rate itself is the issue's 800 kbit/s.
CAP_LIMIT_PKTS = 30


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


def _apply_rate_cap(exec_in) -> NetemBackend:
    """Apply the issue's rate cap through the harness netem builder.

    The rate is the issue's 800 kbit/s on both sides. The queue limit is set
    explicitly: the harness-derived 10 packets drops every keyframe burst,
    and netem's default 1000-packet queue buffers seconds of video, so the
    ABR sees either a dead stream or an 8 s RTT instead of the rate cap.
    """
    backend = NetemBackend(exec_in)
    backend.apply(
        ConditionParams(
            loss_pct=0.0,
            loss_model="bernoulli",
            delay_ms=0,
            jitter_ms=0,
            rate_kbit=CAP_KBIT,
            limit_pkts=CAP_LIMIT_PKTS,
        )
    )
    return backend


def _video_metrics(run_dir: Path, window_s: float = 8.0):
    records = _read_jsonl(run_dir / "base" / "video_rx.jsonl")
    assert records, "no video_rx.jsonl records"
    t_hi_ns = max(record["t_recv_ns"] for record in records)
    t_lo_ns = t_hi_ns - int(window_s * 1e9)
    return stall_stats(records, t_lo_ns, t_hi_ns)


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
        f"{description} within {deadline_s:.0f} s; last target {latest[0]} kbit/s "
        f"({latest[1]}, run {run_dir})"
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
def test_abr_closed_loop_under_rate_cap(stack, request):
    """Tuned adapts to an 800 kbit/s cap and recovers; baseline does not.

    The baseline stack is created only after the tuned recovery check has
    passed. Two stacks each run a video encoder and decoder, and starting the
    second one during the tuned measurement adds enough CPU contention to
    stall the encoder, which the ABR correctly reads as loss and backs off;
    the comparison does not need the two stacks to run concurrently.
    """
    _wait_for_ready(stack.env)

    cap_backend = _apply_rate_cap(lambda side, argv: stack.exec(side, *argv))
    try:
        target = _wait_for_bitrate(
            stack.run_dir,
            lambda kbps: kbps < CAP_KBIT,
            CAP_DEADLINE_S,
            f"bitrate target did not drop below the {CAP_KBIT} kbit/s cap",
        )
        # The tuned profile never emits a baseline pin; a keyframe request
        # (K48) logs the unchanged target with its own reason, so any
        # non-baseline reason means the governor's ABR is driving the target.
        assert target[1] != "baseline", target

        # Measure what the viewer sees once the stream has recovered on the
        # new target, and fail if it never does.
        deadline = time.monotonic() + CAPPED_FPS_DEADLINE_S
        tuned_capped = _video_metrics(stack.run_dir)
        while time.monotonic() < deadline and tuned_capped.displayable_fps < MIN_DISPLAYABLE_FPS:
            time.sleep(2.0)
            tuned_capped = _video_metrics(stack.run_dir)
        assert tuned_capped.displayable_fps >= MIN_DISPLAYABLE_FPS, (
            f"displayable fps {tuned_capped.displayable_fps:.1f} below "
            f"{MIN_DISPLAYABLE_FPS} {CAPPED_FPS_DEADLINE_S:.0f} s after the cap "
            "was applied"
        )
    finally:
        cap_backend.clear()

    _wait_for_bitrate(
        stack.run_dir,
        lambda kbps: kbps > RECOVERY_TARGET_KBPS,
        RECOVERY_DEADLINE_S,
        "bitrate target did not climb above "
        f"{RECOVERY_TARGET_KBPS} kbit/s after the cap was removed",
    )

    baseline_stack = request.getfixturevalue("baseline_stack")
    _wait_for_ready(baseline_stack.env)
    baseline_backend = _apply_rate_cap(lambda side, argv: _exec(baseline_stack.env, side, *argv))
    try:
        time.sleep(20.0)
        pinned = _latest_bitrate(baseline_stack.run_dir)
        assert pinned is not None, "no baseline bitrate.jsonl records"
        # bitrate.jsonl records applied changes only, so the unchanged pin
        # leaves the startup record in place; read the live command to prove
        # the governor is still pinning 2000 with the baseline reason.
        assert pinned[0] == 2000, f"baseline target changed: {pinned}"
        command = _exec(
            baseline_stack.env,
            "rover",
            "ros2",
            "topic",
            "echo",
            "--once",
            "/rl/video/bitrate_cmd",
            timeout=30.0,
        )
        assert "bitrate_kbps: 2000" in command.stdout, command.stdout
        assert "reason: baseline" in command.stdout, command.stdout

        baseline_capped = _video_metrics(baseline_stack.run_dir)
        assert baseline_capped.pct > tuned_capped.pct, (
            f"baseline stall {baseline_capped.pct:.1f} % is not above the tuned "
            f"{tuned_capped.pct:.1f} % under the same cap"
        )
    finally:
        baseline_backend.clear()
