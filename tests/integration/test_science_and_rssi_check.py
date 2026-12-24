"""The science floor and the channel-model RSSI on a real stack: do they start, act and log no errors?"""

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


@pytest.fixture(params=["on"])
def run(request):
    name = f"it-floor-{request.param}-{uuid.uuid4().hex[:6]}"
    run_dir = REPO_ROOT / "runs" / name
    run_dir.mkdir(parents=True)
    source = "legacy" if request.param == "off" else "channel-model"
    floor = "false" if request.param == "off" else "true"
    (run_dir / "params_override.yaml").write_text(
        f"governor_node:\n  ros__parameters:\n    science_floor: {floor}\n"
        f"link_monitor_rover:\n  ros__parameters:\n    rssi_source: {source}\n"
        f"link_monitor_base:\n  ros__parameters:\n    rssi_source: {source}\n"
    )
    env = dict(
        os.environ,
        COMPOSE_PROJECT_NAME=f"rl-floor-{request.param}",
        RL_PROFILE="tuned",
        RL_RUN_DIR=f"/runs/{name}",
        RL_PARAMS_OVERRIDE=f"/runs/{name}/params_override.yaml",
    )
    up = subprocess.run(COMPOSE_BASE + ["up", "-d"], env=env, capture_output=True, text=True)
    try:
        assert up.returncode == 0, up.stderr
        yield request.param, Stack(env=env, run_dir=run_dir)
    finally:
        subprocess.run(COMPOSE_BASE + ["down", "-v"], env=env, capture_output=True)


def _allocation(stack):
    out = stack.exec(
        "rover", "timeout", "20", "ros2", "topic", "echo", "--once", "/rl/budget/allocation"
    ).stdout
    capacity = re.search(r"capacity_kbps: ([0-9.]+)", out)
    names = re.findall(r"^- ([a-z_]+)$", out, re.M)
    kbps = re.findall(r"^- ([0-9.]+)$", out, re.M)
    assert capacity and names, out
    return float(capacity.group(1)), dict(zip(names, map(float, kbps), strict=True))


def test_on_the_stack(run):
    mode, stack = run
    deadline = time.monotonic() + 120
    while stack.exec("base", "/opt/rl/ready.sh").returncode != 0:
        assert time.monotonic() < deadline, "not ready"
    want = {"off": ("False", "legacy"), "on": ("True", "channel-model")}[mode]
    got = stack.exec("rover", "ros2", "param", "get", "/governor_node", "science_floor")
    assert want[0] in got.stdout, (got.stdout, got.stderr)
    for side in ("rover", "base"):
        got = stack.exec(side, "ros2", "param", "get", f"/link_monitor_{side}", "rssi_source")
        assert want[1] in got.stdout, (got.stdout, got.stderr)
    time.sleep(15)
    print(mode, "load", os.getloadavg(), "clean", _allocation(stack))
    backend = NetemBackend(lambda side, argv: stack.exec(side, *argv))
    params = {"loss_model": "bernoulli", "jitter_ms": 0, "limit_pkts": None}
    for loss, rate in ((20.0, 2000), (5.0, 800)):
        t0 = time.time_ns()
        backend.apply(ConditionParams(loss_pct=loss, delay_ms=100, rate_kbit=rate, **params))
        seen = []
        for _ in range(4):
            time.sleep(12)
            seen.append(_allocation(stack))
        t1 = time.time_ns()
        sent = {r["seq"] for r in _rows(stack.run_dir / "rover/science_tx.jsonl") if t0 < r["t_sent_ns"] < t1}
        rx = {r["seq"] for r in _rows(stack.run_dir / "base/science_rx.jsonl")}
        frames = [r for r in _rows(stack.run_dir / "base/video_rx.jsonl") if t0 < r["t_recv_ns"] < t1]
        print(mode, loss, rate, "science sent", len(sent), "arrived", len(sent & rx), "frames", len(frames),
              "seconds", round((t1 - t0) / 1e9),
              "capacity/science/video", [(round(c), round(a["science"]), round(a["video"])) for c, a in seen])
        if mode == "on":
            assert all(a["science"] >= 32.0 for _, a in seen), seen
    for line in stack.compose("logs", "--no-color", "rover").stdout.splitlines():
        if "TRACE" in line:
            print(line[line.index("TRACE"):])
    tx = {r["seq"]: r["t_sent_ns"] / 1e9 for r in _rows(stack.run_dir / "rover/science_tx.jsonl")}
    rx = {r["seq"]: r["t_recv_ns"] / 1e9 for r in _rows(stack.run_dir / "base/science_rx.jsonl")}
    print("SAMPLES", [(q, round(t, 1), round(rx[q], 1) if q in rx else None) for q, t in tx.items()])
    print("BASE", [(round(r["t_ns"] / 1e9, 1), round(r["rx_kbps"])) for r in _rows(stack.run_dir / "base/link_quality.jsonl")[::2]])
    for side in ("rover", "base"):
        logs = stack.compose("logs", "--no-color", side).stdout
        bad = [ln for ln in logs.splitlines() if re.search(r"Traceback|\[ERROR\]|process has died", ln)]
        assert not bad, "\n".join(bad[:20])
        labels = {r["rssi_source"] for r in _rows(stack.run_dir / side / "link_quality.jsonl")}
        values = [r["rssi_dbm"] for r in _rows(stack.run_dir / side / "link_quality.jsonl")]
        print(mode, side, labels, [round(v, 1) for v in values[::20]])
        assert labels == {"simulated" if mode == "off" else "simulated:channel-model"}
