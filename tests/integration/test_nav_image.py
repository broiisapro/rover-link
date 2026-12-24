"""The image with Nav2 and the overlay that runs the rover on it."""

from __future__ import annotations

import os
import random
import time
import uuid
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path

import pytest
from rover_link_harness.compose import Compose

REPO_ROOT = Path(__file__).resolve().parents[2]
AUTONOMY_LAUNCH = REPO_ROOT / "ros_ws/src/rover_autonomy/launch/autonomy.launch.py"
PACKAGES = ("navigation2", "nav2_bringup", "nav2_loopback_sim", "rover_link_bringup")


@contextmanager
def nav_stack(**extra_env: str) -> Iterator[Compose]:
    run_name = f"it-nav-{uuid.uuid4().hex[:8]}"
    (REPO_ROOT / "runs" / run_name).mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env.pop("RL_EXTRA_LAUNCH", None)
    env.update(
        COMPOSE_PROJECT_NAME=f"rl-it-nav-{random.randrange(0, 1 << 32):08x}",
        RL_RUN_DIR=f"/runs/{run_name}",
        RL_RERUN_MODE="off",
        **extra_env,
    )
    stack = Compose(repo_root=REPO_ROOT, env=env, compose_files=["docker/compose.nav.yaml"])
    try:
        stack.up(profile="tuned", run_dir=env["RL_RUN_DIR"])
        yield stack
    finally:
        stack.down()


def rover_log(stack: Compose) -> str:
    return stack.compose_output("logs", "--no-log-prefix", "rover").stdout


@pytest.mark.nav
def test_rover_has_nav2_and_the_base_does_not():
    with nav_stack() as stack:
        for package in PACKAGES:
            found = stack.exec_in("rover", ["ros2", "pkg", "prefix", package])
            assert found.returncode == 0, f"{package}: {found.stdout}{found.stderr}"
        missing = stack.exec_in("base", ["ros2", "pkg", "prefix", "navigation2"])
        assert missing.returncode != 0, missing.stdout

        name = "rover_autonomy autonomy.launch.py"
        expected = (
            f"entrypoint: also launching {name}"
            if AUTONOMY_LAUNCH.is_file()
            else f"entrypoint: {name} is not in this image; continuing without it"
        )
        assert rover_log(stack).splitlines().count(expected) == 1, rover_log(stack)


@pytest.mark.nav
def test_the_extra_launch_file_runs_and_stops_with_the_rover():
    launch = "nav2_map_server map_saver_server.launch.py"
    with nav_stack(RL_EXTRA_LAUNCH=launch) as stack:
        deadline = time.monotonic() + 30
        while True:
            nodes = stack.exec_in("rover", ["ros2", "node", "list"]).stdout.split()
            if "/map_saver" in nodes:
                break
            assert time.monotonic() < deadline, f"{nodes}\n{rover_log(stack)}"
            time.sleep(1)

        stack.run_compose("stop")
        log = rover_log(stack)
        assert "[map_saver_server-1]: process has finished cleanly" in log, log
        exit_codes = {
            side: stack.compose_output("ps", "-a", "--format", "{{.ExitCode}}", side).stdout.strip()
            for side in ("rover", "base")
        }
        # The base has no second launch file, so it shows what a normal stop
        # returns. 137 would mean that Docker had to kill the container.
        assert exit_codes["rover"] == exit_codes["base"] != "137", f"{exit_codes}\n{log}"
