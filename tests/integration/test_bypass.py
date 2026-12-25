"""The real bypass and failsafe check.

``rover-link bypass-check`` owns the stack lifecycle here: it brings the tuned
stack up, blacks out both radio egress paths for 5 s and tears everything down
again. The test only asserts the reported result and that no stack is left running.

One attempt: the check takes its times inside the containers, on the clock the
events use, so a slow machine is no reason for a command to be counted. If one
is, the times of the counted commands are printed.
"""

from __future__ import annotations

import json
import os
import subprocess
import uuid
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
EXCLUSION_NS = bypass.EXCLUSION_NS


def _read_jsonl(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    lines = path.read_text(encoding="utf-8").splitlines()
    return [json.loads(line) for line in lines if line.strip()]


def _blackout_diagnostic(io: bypass.ComposeBypassIO, payload: dict) -> str:
    """Describe the commands counted as delivered in the blackout window."""
    tx = _read_jsonl(io.run_dir / "base" / "teleop_tx.jsonl")
    rx = _read_jsonl(io.run_dir / "rover" / "teleop_rx.jsonl")
    start = int(payload["t_blackout_start_ns"])
    end = int(payload["t_blackout_end_ns"])
    sent = {
        int(record["seq"]): int(record["t_sent_ns"])
        for record in tx
        if start + EXCLUSION_NS <= int(record["t_sent_ns"]) <= end
    }
    received = {int(record["seq"]): record for record in rx}
    counted = [
        (
            seq,
            (sent_ns - start) / 1e6,
            ((int(received[seq]["t_recv_ns"]) - start) / 1e6 if seq in received else None),
        )
        for seq, sent_ns in sorted(sent.items())
        if seq in received
    ]
    lines = [
        f"counted {len(counted)} blackout deliveries (sent, recv relative to the window start)"
    ]
    for seq, sent_ms, recv in counted:
        lines.append(f"  seq {seq}: sent +{sent_ms:.1f} ms, received {recv}")
    return "\n".join(lines)


@pytest.mark.docker
def test_bypass_check_passes_on_the_tuned_stack(tmp_path):
    out = tmp_path / "bypass.json"
    # A named run directory keeps the streams available for the diagnostic.
    io = bypass.ComposeBypassIO(repo_root=REPO_ROOT, run_id=f"it-bypass-{uuid.uuid4().hex[:8]}")
    code = bypass.main(out=str(out), io=io, repo_root=REPO_ROOT)
    assert out.exists(), "no bypass.json written"
    payload = json.loads(out.read_text())
    if code != 0:
        print(_blackout_diagnostic(io, payload))
    assert code == 0, json.dumps(payload, indent=2)
    assert set(payload) == {
        "blackout_delivered",
        "failsafe_ms",
        "rearm_ms",
        "t_blackout_start_ns",
        "t_blackout_end_ns",
        "passed",
        "git_sha",
        "image_id",
        "load_avg_max",
    }
    assert "unknown" not in (payload["git_sha"], payload["image_id"])
    assert payload["load_avg_max"] is not None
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
