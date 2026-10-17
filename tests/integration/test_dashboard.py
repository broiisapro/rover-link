"""The dashboard recording of a real stack run (FR-1.21).

A 20 s stack run with ``RL_RERUN_MODE=save`` must leave a footer-complete
``.rrd`` under the run directory that the pinned viewer verifies and that
contains every required entity.
"""

from __future__ import annotations

import os
import random
import subprocess
import time
import uuid
from dataclasses import dataclass
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
COMPOSE_BASE = [
    "docker",
    "compose",
    "--project-directory",
    str(REPO_ROOT),
    "-f",
    str(REPO_ROOT / "docker" / "compose.yaml"),
]
RECORDING_SECONDS = 20


@dataclass
class DashboardStack:
    env: dict[str, str]
    recording: Path

    def compose(self, *args: str, timeout: float = 180.0) -> subprocess.CompletedProcess:
        return subprocess.run(
            COMPOSE_BASE + list(args),
            env=self.env,
            capture_output=True,
            text=True,
            timeout=timeout,
        )


@pytest.fixture(scope="module")
def dashboard_stack() -> DashboardStack:
    image = os.environ.get("RL_IMAGE", "rover-link:dev")
    present = subprocess.run(["docker", "image", "inspect", image], capture_output=True, text=True)
    if present.returncode != 0:
        pytest.fail(f"image {image!r} not found; build it first (make image) or set RL_IMAGE")

    project = os.environ.get("COMPOSE_PROJECT_NAME") or f"rl-it-{random.randrange(0, 1 << 32):08x}"
    run_name = f"it-{uuid.uuid4().hex[:8]}"
    run_dir = REPO_ROOT / "runs" / run_name
    run_dir.mkdir(parents=True, exist_ok=True)

    env = dict(os.environ)
    env.update(
        COMPOSE_PROJECT_NAME=project,
        RL_IMAGE=image,
        RL_RUN_DIR=f"/runs/{run_name}",
        RL_RERUN_MODE="save",
        RL_RERUN_FILE=f"/runs/{run_name}/base/dashboard.rrd",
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

    try:
        yield DashboardStack(env=env, recording=run_dir / "base" / "dashboard.rrd")
    finally:
        subprocess.run(
            COMPOSE_BASE + ["down", "-v", "--remove-orphans"],
            env=env,
            capture_output=True,
            timeout=300.0,
        )


def _run_tool(*args: str, timeout: float = 180.0) -> subprocess.CompletedProcess:
    return subprocess.run(
        ["uv", "run", *args],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        timeout=timeout,
    )


@pytest.mark.docker
def test_saved_recording_verifies_and_has_every_entity(dashboard_stack: DashboardStack) -> None:
    time.sleep(RECORDING_SECONDS)

    stopped = dashboard_stack.compose("stop", "-t", "15", timeout=180.0)
    assert stopped.returncode == 0, stopped.stderr

    recording = dashboard_stack.recording
    assert recording.is_file(), f"no recording at {recording}"
    assert recording.stat().st_size > 0, "recording is empty"

    verify = _run_tool("rerun", "rrd", "verify", str(recording))
    assert verify.returncode == 0, verify.stdout + verify.stderr

    check = _run_tool("rover-link", "rrd-check", str(recording))
    assert check.returncode == 0, check.stdout + check.stderr
    assert "RRD CHECK PASSED: 12/12 entities" in check.stdout
