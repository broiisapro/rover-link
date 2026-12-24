"""Settings for one run, read back from the running nodes.

The stack starts with a settings file in its run folder, the way a measurement
does. A second stack names a file that is not there: it has to stop, because a
run that fell back to the defaults would be recorded under the wrong label.
"""

from __future__ import annotations

import os
import re
import subprocess
import time
import uuid
from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path

import pytest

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
SIDES = ("rover", "base")
OVERRIDE_NAME = "params_override.yaml"

# Neither value is the default, in the code or in the package's own file. The
# heartbeat node runs in the other container, so it shows that both are reached.
OVERRIDE = """\
encoder_node:
  ros__parameters:
    key_int_max: 7
heartbeat_node:
  ros__parameters:
    estop_engaged: true
"""


@dataclass
class OverrideStack:
    env: dict[str, str]

    def compose(self, *args: str, timeout: float = 120.0) -> subprocess.CompletedProcess:
        return subprocess.run(
            COMPOSE_BASE + list(args),
            env=self.env,
            capture_output=True,
            text=True,
            timeout=timeout,
        )

    def wait_for_router(self, side: str, timeout_s: float = 60.0) -> None:
        """A ROS command that starts before the router never connects to it."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            result = self.compose("exec", "-T", side, "ss", "-tln", timeout=30.0)
            if result.returncode == 0 and ":7447" in result.stdout:
                return
            time.sleep(0.5)
        logs = self.compose("logs", side).stdout
        raise AssertionError(f"no router on {side} after {timeout_s:.0f} s:\n{logs[-3000:]}")

    def param(self, side: str, node: str, name: str, timeout_s: float = 60.0) -> str:
        """Read one setting, waiting for the node to be up."""
        deadline = time.monotonic() + timeout_s
        while True:
            result = self.compose(
                "exec", "-T", side, "ros2", "param", "get", "--no-daemon", f"/{node}", name
            )
            # The value counts even if closing the session fails afterwards.
            match = re.search(r"^\w+ value is: (.*)$", result.stdout, re.MULTILINE)
            if match:
                return match.group(1).strip()
            if time.monotonic() >= deadline:
                logs = self.compose("logs", side).stdout
                raise AssertionError(
                    f"could not read {name} from /{node}:\n{result.stdout}\n{result.stderr}\n"
                    f"{side} log:\n{logs[-3000:]}"
                )
            time.sleep(1.0)


@contextmanager
def _stack(override: str | None) -> Iterator[OverrideStack]:
    """Start a stack that points at a settings file, writing it unless None."""
    image = os.environ.get("RL_IMAGE", "rover-link:dev")
    present = subprocess.run(["docker", "image", "inspect", image], capture_output=True, text=True)
    if present.returncode != 0:
        pytest.fail(f"image {image!r} not found; build it first (make image) or set RL_IMAGE")

    run_name = f"it-params-{uuid.uuid4().hex[:8]}"
    run_dir = REPO_ROOT / "runs" / run_name
    run_dir.mkdir(parents=True, exist_ok=True)
    if override is not None:
        (run_dir / OVERRIDE_NAME).write_text(override, encoding="utf-8")
    env = dict(os.environ)
    env.update(
        COMPOSE_PROJECT_NAME=f"rl-{run_name}",
        RL_IMAGE=image,
        RL_PROFILE="tuned",
        RL_RUN_DIR=f"/runs/{run_name}",
        RL_PARAMS_OVERRIDE=f"/runs/{run_name}/{OVERRIDE_NAME}",
        RL_RERUN_MODE="off",
    )
    stack = OverrideStack(env=env)
    try:
        up = stack.compose("up", "-d", timeout=600.0)
        assert up.returncode == 0, f"compose up failed:\n{up.stdout}\n{up.stderr}"
        yield stack
    finally:
        stack.compose("down", "-v", "--remove-orphans", timeout=300.0)


@pytest.fixture(scope="module")
def override_stack() -> Iterator[OverrideStack]:
    with _stack(OVERRIDE) as stack:
        for side in SIDES:
            stack.wait_for_router(side)
        yield stack


def test_override_wins_over_the_encoders_own_file(override_stack):
    assert override_stack.param("rover", "encoder_node", "key_int_max") == "7"


def test_setting_not_overridden_keeps_its_own_value(override_stack):
    # 500 comes from the package's own file; the default in the code is 2000,
    # so this also fails if the override replaces that file.
    assert override_stack.param("rover", "encoder_node", "bitrate_kbps") == "500"


def test_override_reaches_the_base(override_stack):
    assert override_stack.param("base", "heartbeat_node", "estop_engaged") == "True"


def test_link_monitors_keep_their_side(override_stack):
    for side in SIDES:
        assert override_stack.param(side, f"link_monitor_{side}", "side") == side


def test_missing_file_stops_both_containers():
    with _stack(None) as stack:
        deadline = time.monotonic() + 90.0
        for side in SIDES:
            while True:
                listed = stack.compose("ps", "-a", "--format", "{{.State}} {{.ExitCode}}", side)
                assert listed.returncode == 0, listed.stderr
                state, _, code = listed.stdout.strip().partition(" ")
                if state == "exited" or time.monotonic() >= deadline:
                    break
                time.sleep(1.0)
            logs = stack.compose("logs", side)
            output = logs.stdout + logs.stderr
            assert state == "exited", f"{side} is {listed.stdout.strip()!r}:\n{output[-3000:]}"
            assert code != "0", output[-3000:]
            assert "RL_PARAMS_OVERRIDE is set but there is no such file" in output, output[-3000:]
            assert stack.env["RL_PARAMS_OVERRIDE"] in output, output[-3000:]
