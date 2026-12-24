"""One run with the loss-aware setting on: does it start, act and log no errors?"""

import json
import os
import re
import subprocess
import time
import uuid

import pytest
from conftest import COMPOSE_BASE, REPO_ROOT, Stack
from rover_link_harness.impair.netem import NetemBackend
from rover_link_harness.schemas import ConditionParams

pytestmark = pytest.mark.docker


def _rows(path):
    rows = []
    for line in path.read_text().splitlines() if path.is_file() else []:
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError:
            pass
    return rows


@pytest.fixture(scope="module")
def loss_aware():
    name = f"it-aware-{uuid.uuid4().hex[:8]}"
    run_dir = REPO_ROOT / "runs" / name
    run_dir.mkdir(parents=True)
    (run_dir / "params_override.yaml").write_text(
        "governor_node:\n  ros__parameters:\n    loss_aware: true\n"
    )
    env = dict(
        os.environ,
        COMPOSE_PROJECT_NAME="rl-aware",
        RL_PROFILE="tuned",
        RL_RUN_DIR=f"/runs/{name}",
        RL_PARAMS_OVERRIDE=f"/runs/{name}/params_override.yaml",
    )
    up = subprocess.run(COMPOSE_BASE + ["up", "-d"], env=env, capture_output=True, text=True)
    try:
        assert up.returncode == 0, up.stderr
        yield Stack(env=env, run_dir=run_dir)
    finally:
        subprocess.run(COMPOSE_BASE + ["down", "-v"], env=env, capture_output=True)


def test_loss_aware_on_the_stack(loss_aware):
    stack = loss_aware
    deadline = time.monotonic() + 120
    while stack.exec("base", "/opt/rl/ready.sh").returncode != 0:
        assert time.monotonic() < deadline, "not ready"
    for name, want in (("loss_aware", "True"), ("reliable_headroom_frac", "0.15")):
        got = stack.exec("rover", "ros2", "param", "get", "/governor_node", name)
        assert want in got.stdout, (got.stdout, got.stderr)
    refused = stack.exec("rover", "ros2", "param", "set", "/governor_node", "loss_aware", "false")
    print("set at run time:", refused.stdout.strip(), refused.stderr.strip())
    time.sleep(20)
    backend = NetemBackend(lambda side, argv: stack.exec(side, *argv))
    params = {"loss_model": "bernoulli", "jitter_ms": 0, "limit_pkts": None}
    backend.apply(ConditionParams(loss_pct=5.0, delay_ms=100, rate_kbit=800, **params))
    time.sleep(60)
    logs = stack.compose("logs", "--no-color", "rover").stdout
    targets = [r["bitrate_kbps"] for r in _rows(stack.run_dir / "rover" / "bitrate.jsonl")]
    sent = {r["seq"] for r in _rows(stack.run_dir / "rover" / "science_tx.jsonl")}
    got = {r["seq"] for r in _rows(stack.run_dir / "base" / "science_rx.jsonl")}
    print("load", os.getloadavg(), "targets", targets)
    print("science sent", len(sent), "received", len(sent & got))
    bad = [ln for ln in logs.splitlines() if re.search(r"Traceback|\[ERROR\]|process has died", ln)]
    assert "loss-aware mode on" in logs
    assert not bad, "\n".join(bad[:20])
    assert targets and max(targets) <= 1780
