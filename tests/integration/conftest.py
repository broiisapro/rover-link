"""Shared fixture for the Docker stack integration tests."""

from __future__ import annotations

import json
import os
import random
import subprocess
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


@dataclass
class Stack:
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

    def container_id(self, service: str) -> str:
        result = self.compose("ps", "-q", service, timeout=30.0)
        assert result.returncode == 0, result.stderr
        ids = result.stdout.strip().splitlines()
        assert ids, f"no container for service {service!r}"
        return ids[0]

    def inspect(self, service: str) -> dict:
        result = subprocess.run(
            ["docker", "inspect", self.container_id(service)],
            capture_output=True,
            text=True,
            timeout=60.0,
        )
        assert result.returncode == 0, result.stderr
        return json.loads(result.stdout)[0]

    def network_inspect(self, name: str) -> dict:
        result = subprocess.run(
            ["docker", "network", "inspect", name],
            capture_output=True,
            text=True,
            timeout=60.0,
        )
        assert result.returncode == 0, result.stderr
        return json.loads(result.stdout)[0]


@pytest.fixture(scope="module")
def stack() -> Stack:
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
        yield Stack(env=env, run_dir=run_dir)
    finally:
        subprocess.run(
            COMPOSE_BASE + ["down", "-v", "--remove-orphans"],
            env=env,
            capture_output=True,
            timeout=300.0,
        )
