"""``rover-link scenario`` plays the handoff on the real stack, as a user would."""

from __future__ import annotations

import json
import os
import random
import re
import subprocess
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.nav
def test_the_handoff_scenario_passes_from_the_command_line(tmp_path) -> None:
    env = dict(os.environ)
    env.setdefault("COMPOSE_PROJECT_NAME", f"rl-it-scenario-{random.randrange(0, 1 << 32):08x}")
    result = subprocess.run(
        [
            *("uv", "run", "rover-link", "scenario"),
            *("configs/scenarios/autonomy_handoff.yaml", "--out", str(tmp_path)),
        ],
        cwd=REPO_ROOT,
        env=env,
        capture_output=True,
        text=True,
        timeout=900,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert re.fullmatch(
        r"SCENARIO PASSED: reached breadcrumb within 1\.0 m "
        r"in \d+\.\d s \(T <= 60\); link restored",
        result.stdout.splitlines()[-1],
    )
    played = json.loads((tmp_path / "scenario.json").read_text(encoding="utf-8"))
    print(
        f"{played['way_back_m']} m to go, {played['off_m']} m off, {played['took_s']} s, "
        f"resumed {played['resumed_after_s']} s after the link was back, "
        f"try {played['resume_tries']}, load {played['load_start']} and {played['load_end']}"
    )
    left = subprocess.run(
        ["docker", "ps", "-aq", "--filter", f"name={env['COMPOSE_PROJECT_NAME']}"],
        capture_output=True,
        text=True,
    )
    assert left.stdout == "", "the stack is still there"
