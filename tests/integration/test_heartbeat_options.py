"""Heartbeats at 20 Hz and sent twice, as set for one run, on the real stack.

The rover's session sees every copy, its log and its failsafe every heartbeat
once.
"""

from __future__ import annotations

import json
import os
import re
import uuid
from collections import Counter
from collections.abc import Iterator
from pathlib import Path

import pytest

pytestmark = pytest.mark.docker

REPO_ROOT = Path(__file__).resolve().parents[2]
HZ = 20.0
SETTINGS = """\
heartbeat_node:
  ros__parameters:
    heartbeat_hz: 20
    heartbeat_burst: true
"""


@pytest.fixture(scope="module", autouse=True)
def settings() -> Iterator[None]:
    """Has to be in the environment before the stack starts, hence autouse."""
    folder = f"it-heartbeat-{uuid.uuid4().hex[:8]}"
    path = REPO_ROOT / "runs" / folder / "params_override.yaml"
    path.parent.mkdir(parents=True)
    path.write_text(SETTINGS, encoding="utf-8")
    with pytest.MonkeyPatch.context() as patch:
        patch.setitem(os.environ, "RL_PARAMS_OVERRIDE", f"/runs/{folder}/params_override.yaml")
        yield


def _heartbeats(stack) -> list[dict]:
    text = (stack.run_dir / "rover" / "heartbeat_rx.jsonl").read_text(encoding="utf-8")
    return [json.loads(line) for line in text.splitlines(keepends=True) if line.endswith("\n")]


def test_copies_arrive_and_count_once(stack) -> None:
    ready = stack.exec("rover", "/opt/rl/ready.sh")
    assert ready.returncode == 0, ready.stdout + ready.stderr

    hz = stack.exec(
        "rover", "timeout", "-k", "3", "12", "ros2", "topic", "hz", "/rl/estop/heartbeat"
    )
    rates = re.findall(r"average rate: ([0-9.]+)", hz.stdout)
    assert rates, hz.stdout + hz.stderr
    assert float(rates[-1]) == pytest.approx(2 * HZ, rel=0.2)

    beats = _heartbeats(stack)
    repeated = [
        key for key, n in Counter((b["seq"], b["t_sent_ns"]) for b in beats).items() if n > 1
    ]
    assert repeated == []
    recent = beats[-100:]
    sent_s = (recent[-1]["t_sent_ns"] - recent[0]["t_sent_ns"]) / 1e9
    sent = recent[-1]["seq"] - recent[0]["seq"]
    assert sent / sent_s == pytest.approx(HZ, rel=0.1)
