"""The real bypass and failsafe check (FR-1.22).

``rover-link bypass-check`` owns the stack lifecycle here: it brings the tuned
stack up, blacks out both radio egress paths for 5 s and tears everything down
again. The test only asserts the K28 result and that no stack is left running.
"""

from __future__ import annotations

import json
import os
import subprocess
from pathlib import Path

import pytest
from rover_link_harness import bypass

REPO_ROOT = Path(__file__).resolve().parents[2]
COMPOSE_BASE = [
    "docker",
    "compose",
    "--project-directory",
    str(REPO_ROOT),
    "-f",
    str(REPO_ROOT / "docker" / "compose.yaml"),
]


@pytest.mark.docker
def test_bypass_check_passes_on_the_tuned_stack(tmp_path):
    out = tmp_path / "bypass.json"
    code = bypass.main(out=str(out), repo_root=REPO_ROOT)
    assert code == 0, out.read_text() if out.exists() else "no bypass.json"

    payload = json.loads(out.read_text())
    assert set(payload) == {
        "blackout_delivered",
        "failsafe_ms",
        "rearm_ms",
        "t_blackout_start_ns",
        "t_blackout_end_ns",
        "passed",
    }
    assert payload["passed"] is True
    assert payload["blackout_delivered"] == 0
    assert payload["failsafe_ms"] is not None and payload["failsafe_ms"] <= 600.0
    assert payload["rearm_ms"] is not None and payload["rearm_ms"] <= 3000.0
    assert payload["t_blackout_end_ns"] > payload["t_blackout_start_ns"]

    remaining = subprocess.run(
        COMPOSE_BASE + ["ps", "-q"],
        env=dict(os.environ),
        capture_output=True,
        text=True,
        timeout=60.0,
    )
    assert remaining.returncode == 0, remaining.stderr
    assert remaining.stdout.strip() == "", f"stack left running: {remaining.stdout}"
