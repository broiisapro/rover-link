"""Video resilience under packet loss on the tuned profile (issue #121).

Starts a tuned stack, applies 5 % loss on both radio egress paths, measures
30 s of video and checks that displayable frames keep flowing and that the
stall percentage stays under the value this PR establishes from its own runs
(with margin). The measured numbers are printed so a failure shows both the
threshold and the sample.
"""

from __future__ import annotations

import json
import os
import random
import subprocess
import time
import uuid
from dataclasses import dataclass
from pathlib import Path

import pytest
from rover_link_harness import metrics
from rover_link_harness.impair.netem import NetemBackend
from rover_link_harness.schemas import ConditionParams

REPO_ROOT = Path(__file__).resolve().parents[2]
COMPOSE_BASE = [
    "docker",
    "compose",
    "--project-directory",
    str(REPO_ROOT),
    "-f",
    str(REPO_ROOT / "docker" / "compose.yaml"),
]
LOSS_PCT = 5.0
# The ABR starts conservatively (K51) and probes upward, then backs off when a
# receiver report shows loss, so the first minute is a transient. This test is
# a steady-state resilience check: wait until the displayable-frame rate has
# stopped moving (two consecutive 10 s windows within 15 %), with a floor on
# the settling time, then measure 30 s. The transient is what the sweep's 5 s
# warm-up measures, and it is documented in the epic-06 note.
SETTLE_MIN_S = 30.0
SETTLE_MAX_S = 100.0
STABLE_WINDOW_S = 10.0
STABLE_TOLERANCE = 0.15
MEASURE_S = 30.0
MIN_DISPLAYABLE_FPS = 12.0
MAX_STALL_PCT = 20.0


@dataclass
class TunedStack:
    env: dict[str, str]
    run_dir: Path

    def compose(self, *args: str, timeout: float = 120.0) -> subprocess.CompletedProcess:
        return subprocess.run(
            COMPOSE_BASE + list(args),
            env=self.env,
            capture_output=True,
            text=True,
            timeout=timeout,
        )

    def exec(self, service: str, *cmd: str, timeout: float = 120.0) -> subprocess.CompletedProcess:
        return self.compose("exec", "-T", service, *cmd, timeout=timeout)


def _records(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    lines = [line for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
    records = []
    for index, line in enumerate(lines):
        try:
            records.append(json.loads(line))
        except json.JSONDecodeError:
            # Reading a live stream can catch the producer's write in progress.
            if index == len(lines) - 1:
                break
            raise
    return records


def _displayable_fps(path: Path, span_s: float) -> float:
    cutoff_ns = time.time_ns() - int(span_s * 1e9)
    window = [record for record in _records(path) if record["t_recv_ns"] > cutoff_ns]
    if not window:
        return 0.0
    return sum(1 for record in window if record["displayable"]) / span_s


def _wait_until_settled(path: Path) -> tuple[float, float]:
    """Wait until two consecutive displayable-fps windows agree within 15 %."""
    started = time.monotonic()
    previous = _displayable_fps(path, STABLE_WINDOW_S)
    while True:
        time.sleep(5.0)
        current = _displayable_fps(path, STABLE_WINDOW_S)
        elapsed = time.monotonic() - started
        stable = previous > 0 and abs(current - previous) <= STABLE_TOLERANCE * max(
            current, previous
        )
        if stable and elapsed >= SETTLE_MIN_S:
            return current, elapsed
        if elapsed >= SETTLE_MAX_S:
            return current, elapsed
        previous = current


@pytest.fixture(scope="module")
def tuned_stack() -> TunedStack:
    image = os.environ.get("RL_IMAGE", "rover-link:dev")
    present = subprocess.run(["docker", "image", "inspect", image], capture_output=True, text=True)
    if present.returncode != 0:
        pytest.fail(f"image {image!r} not found; build it first (make image) or set RL_IMAGE")

    project = f"rl-it-res-{random.randrange(0, 1 << 32):08x}"
    run_name = f"it-res-{uuid.uuid4().hex[:8]}"
    run_dir = REPO_ROOT / "runs" / run_name
    run_dir.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env.update(
        COMPOSE_PROJECT_NAME=project,
        RL_IMAGE=image,
        RL_PROFILE="tuned",
        RL_RUN_DIR=f"/runs/{run_name}",
        RL_RERUN_MODE="off",
    )
    up = subprocess.run(
        COMPOSE_BASE + ["up", "-d"],
        env=env,
        capture_output=True,
        text=True,
        timeout=600.0,
    )
    if up.returncode != 0:
        subprocess.run(
            COMPOSE_BASE + ["down", "-v", "--remove-orphans"],
            env=env,
            capture_output=True,
            timeout=300.0,
        )
        pytest.fail(f"compose up failed:\n{up.stdout}\n{up.stderr}")

    stack = TunedStack(env=env, run_dir=run_dir)
    try:
        deadline = time.monotonic() + 60.0
        while time.monotonic() < deadline:
            ready = stack.exec("base", "/opt/rl/ready.sh", "--timeout", "20", timeout=120.0)
            if ready.returncode == 0:
                break
            time.sleep(1.0)
        else:
            pytest.fail(f"base is not ready: {ready.stdout}\n{ready.stderr}")
        yield stack
    finally:
        subprocess.run(
            COMPOSE_BASE + ["down", "-v", "--remove-orphans"],
            env=env,
            capture_output=True,
            timeout=300.0,
        )


@pytest.mark.docker
def test_tuned_video_resilience_under_five_percent_loss(tuned_stack: TunedStack) -> None:
    backend = NetemBackend(lambda side, argv: tuned_stack.exec(side, *argv))
    params = ConditionParams(loss_pct=LOSS_PCT, loss_model="bernoulli", delay_ms=0, jitter_ms=0)
    video_rx = tuned_stack.run_dir / "base" / "video_rx.jsonl"
    backend.apply(params)
    try:
        settled_fps, settle_s = _wait_until_settled(video_rx)
        print(
            f"5 % loss tuned: settled at {settled_fps:.1f} displayable fps after {settle_s:.0f} s"
        )
        t_lo_ns = time.time_ns()
        time.sleep(MEASURE_S)
        t_hi_ns = time.time_ns()
    finally:
        backend.clear()
    for side in ("rover", "base"):
        show = tuned_stack.exec(side, "tc", "qdisc", "show", "dev", backend.interface(side))
        assert show.returncode == 0, show.stderr
        assert "netem" not in show.stdout, f"{side} still has a netem qdisc:\n{show.stdout}"

    records = _records(video_rx)
    stats = metrics.stall_stats(records, t_lo_ns, t_hi_ns)
    print(
        f"5 % loss tuned: stall {stats.pct:.1f} %, "
        f"{stats.per_min:.1f} stalls/min, {stats.displayable_fps:.1f} displayable fps, "
        f"{len(records)} video_rx records"
    )
    assert stats.displayable_fps >= MIN_DISPLAYABLE_FPS, (
        f"only {stats.displayable_fps:.1f} displayable fps under {LOSS_PCT:.0f} % loss"
    )
    assert stats.pct <= MAX_STALL_PCT, (
        f"stall {stats.pct:.1f} % exceeds the {MAX_STALL_PCT:.0f} % established bound"
    )
