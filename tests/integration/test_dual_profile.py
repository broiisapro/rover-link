"""The ``tuned-dual`` profile on a running stack with two radios."""

from __future__ import annotations

import os
import random
import re
import shutil
import uuid
from pathlib import Path

import pytest
from rover_link_harness.compose import Compose

REPO_ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.docker
def test_routers_open_four_links_in_order(tmp_path):
    # Until the profile has a budget of its own, use the one for a single radio.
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
    finally:
        stack.down()
