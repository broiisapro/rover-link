"""Trial: error correction on capped links with the real governor. Prints, decides nothing."""

from __future__ import annotations

import json
import os
import random
import re
import statistics
import time
import uuid
from pathlib import Path

import pytest
from rover_link_harness.compose import Compose
from rover_link_harness.impair.netem import NetemBackend
from rover_link_harness.metrics import delivery_ratio, stall_stats
from rover_link_harness.schemas import ConditionParams

pytestmark = pytest.mark.docker
ROOT = Path(__file__).resolve().parents[2]
GOVERNOR = os.environ.get("TRIAL_GOVERNOR", "sees")
REP = int(os.environ.get("TRIAL_REP", "1"))
VARIANTS = {
    "sees": ["off", "fec", "aware", "fec+aware"],
    "blind": ["off", "fec", "fec+aware"],
}[GOVERNOR]
RATES = [800, 2000]
if REP % 2 == 0:
    VARIANTS, RATES = VARIANTS[::-1], RATES[::-1]


def rows(path: Path) -> list[dict]:
    lines = path.read_text(encoding="utf-8").split("\n")[:-1] if path.is_file() else []
    return [json.loads(line) for line in lines if line]


def dropped(stack: Compose) -> dict[str, tuple[int, int]]:
    """Packets sent and dropped so far, per queue on the rover."""
    interface = NetemBackend(stack.exec_in).interface("rover")
    out = stack.exec_in("rover", ["tc", "-s", "qdisc", "show", "dev", interface]).stdout
    found = re.findall(r"qdisc (\w+) .*?Sent \d+ bytes (\d+) pkt \(dropped (\d+)", out, re.S)
    return {kind: (int(sent), int(drop)) for kind, sent, drop in found}


@pytest.mark.parametrize("variant", VARIANTS)
def test_trial(variant):
    name = f"it-feccap-{uuid.uuid4().hex[:8]}"
    run = ROOT / "runs" / name
    run.mkdir(parents=True)
    override = {
        "encoder_node": {"ros__parameters": {"fec_enabled": "fec" in variant}},
        "governor_node": {"ros__parameters": {"loss_aware": "aware" in variant}},
    }
    (run / "params_override.yaml").write_text(json.dumps(override), encoding="utf-8")
    env = dict(os.environ)
    env.update(
        COMPOSE_PROJECT_NAME=f"rl-it-feccap-{random.randrange(0, 1 << 32):08x}",
        RL_RUN_DIR=f"/runs/{name}",
        RL_PARAMS_OVERRIDE=f"/runs/{name}/params_override.yaml",
        RL_RERUN_MODE="off",
    )
    stack = Compose(repo_root=ROOT, env=env)
    try:
        stack.up(profile="tuned", run_dir=env["RL_RUN_DIR"])
        backend = NetemBackend(stack.exec_in)
        deadline = time.monotonic() + 60
        while sum(r["displayable"] for r in rows(run / "base/video_rx.jsonl")) < 30:
            assert time.monotonic() < deadline, "no video"
            time.sleep(1)
        for rate in RATES:
            time.sleep(10)
            assert backend.apply(
                ConditionParams(
                    loss_pct=5, loss_model="bernoulli", delay_ms=100, jitter_ms=0, rate_kbit=rate
                )
            ).ok
            time.sleep(20)
            t0, before = time.time_ns(), dropped(stack)
            time.sleep(45)
            t1, after = time.time_ns(), dropped(stack)
            time.sleep(3)
            backend.clear()
            video = [r for r in rows(run / "base/video_rx.jsonl") if r.get("stream") != "thumbnail"]
            sent = [
                r["bytes"] for r in rows(run / "rover/video_tx.jsonl") if t0 <= r["t_sent_ns"] <= t1
            ]
            targets = [
                r["bitrate_kbps"]
                for r in rows(run / "rover/video_tx.jsonl")
                if t0 <= r["t_sent_ns"] <= t1
            ]
            stall = stall_stats(video, t0, t1)
            science = delivery_ratio(
                rows(run / "rover/science_tx.jsonl"), rows(run / "base/science_rx.jsonl"), t0, t1
            )
            rtt = [
                r["rtt_p50_ms"]
                for r in rows(run / "rover/link_quality.jsonl")
                if t0 <= r["t_ns"] <= t1
            ]
            queues = {
                k: round(
                    100 * (after[k][1] - before[k][1]) / max(1, sum(after[k]) - sum(before[k])), 1
                )
                for k in after
                if k in before
            }
            result = {
                "governor": GOVERNOR,
                "rep": REP,
                "rate": rate,
                "variant": variant,
                "stall": round(stall.pct, 1),
                "fps": round(stall.displayable_fps, 1),
                "target": round(statistics.mean(targets)) if targets else None,
                "video_kbps": round(sum(sent) * 8 / 45000),
                "science": round(science, 2),
                "rtt": round(statistics.median(rtt)) if rtt else None,
                "dropped": queues,
            }
            print("CELL", json.dumps(result), flush=True)
            for row in rows(run / "rover/governor_trace.jsonl"):
                if t0 - 20e9 <= row["t"] * 1e9 <= t1:
                    print("TRACE", rate, variant, json.dumps(row), flush=True)
    finally:
        stack.down()
