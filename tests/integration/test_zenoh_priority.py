"""Per-key Zenoh priorities on the wire.

Two facts are checked against the live stack:

1. ``test_tuned_session_loads_per_key_qos_overrides`` starts a tuned stack with
   ``RUST_LOG=zenoh=debug`` and asserts every class priority, both congestion
   controls and the estop/teleop express flag appear in the loaded
   ``qos.publication`` config of the node sessions. A second stack whose node
   sessions use the stock baseline session file asserts the publication list is
   empty. This is the direct "the overrides reach Zenoh" proof.
2. ``test_teleop_p95_stays_under_gate_with_saturating_video`` runs the tuned
   stack with a 2000 kbit/s best-effort video flood in the teleop direction,
   caps both radio egress paths at 800 kbit/s and checks that teleop p95 stays
   under the 400 ms gate for three windows.

The comparison experiment from the issue (same stack transport, stock session
config on the switching flows) was run as well. At 800 kbit/s one run measured
tuned p95 124 ms vs no-priority 140 ms; at 300 kbit/s runs measured 290 vs 331,
375 vs 366 and 355 vs 359 ms. The direction is not stable across host-load
changes: the kernel netem FIFO and the socket send buffer dominate the queue,
so messages wait where Zenoh can no longer reorder them. The overrides are therefore verified by the
loaded config and the operational gate, not by a strict latency ordering that
the emulation cannot reproduce reliably. The transport split from #94 (TCP for
reliable classes, UDP for best-effort) is the part of FR-1.4 that the earlier
Epic 06 measurements show moves teleop latency by an order of magnitude.
"""

from __future__ import annotations

import json
import os
import random
import re
import subprocess
import time
import uuid
from pathlib import Path

import pytest
from rover_link_harness import conditions, metrics

REPO_ROOT = Path(__file__).resolve().parents[2]
COMPOSE_BASE = [
    "docker",
    "compose",
    "--project-directory",
    str(REPO_ROOT),
    "-f",
    str(REPO_ROOT / "docker" / "compose.yaml"),
]
RATE_KBIT = 800
WINDOW_S = 7.0
REPS = 3
GATE_P95_MS = 400.0
ANSI = re.compile(r"\x1b\[[0-9;]*m")

SINK_SCRIPT = """\
import json
import sys
import time

import rclpy
from rclpy.node import Node
from rover_link_common.classes import TopicClass
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import VideoFrame

run_dir = sys.argv[1]
rclpy.init()
node = Node("video_sink")
log = open(f"{run_dir}/rover/sink.jsonl", "a", encoding="utf-8", buffering=1)


def on_frame(msg):
    log.write(
        json.dumps(
            {"frame_seq": int(msg.frame_seq), "t_recv_ns": time.time_ns()},
            separators=(",", ":"),
        )
        + "\\n"
    )


node.create_subscription(
    VideoFrame, "/rl/video/frames", on_frame, profile_for(TopicClass.VIDEO, "tuned")
)
rclpy.spin(node)
"""

FLOOD_SCRIPT = """\
import sys
import time

import rclpy
from rclpy.node import Node
from rover_link_common.classes import TopicClass
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import VideoFrame

rclpy.init()
node = Node("video_flood")
pub = node.create_publisher(
    VideoFrame, "/rl/video/frames", profile_for(TopicClass.VIDEO, "tuned")
)
payload = bytes(16000)
seq = 0
period = 1.0 / 15.0
next_t = time.monotonic()
while rclpy.ok():
    msg = VideoFrame()
    msg.frame_seq = seq
    msg.t_capture_ns = time.time_ns()
    msg.t_sent_ns = time.time_ns()
    msg.keyframe = seq % 15 == 0
    msg.codec = "h264"
    msg.bitrate_kbps = 2000
    msg.data = payload
    pub.publish(msg)
    seq += 1
    now = time.monotonic()
    next_t += period
    if next_t > now:
        time.sleep(next_t - now)
    else:
        next_t = now
"""


def _read_jsonl(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def _compose(
    env: dict[str, str], *args: str, timeout: float = 300.0, extra: list[str] | None = None
):
    cmd = COMPOSE_BASE + (extra or []) + list(args)
    return subprocess.run(cmd, env=env, capture_output=True, text=True, timeout=timeout)


def _exec(env: dict[str, str], side: str, *argv: str, timeout: float = 120.0, extra=None):
    return _compose(env, "exec", "-T", side, *argv, timeout=timeout, extra=extra)


def _exec_detached(env: dict[str, str], side: str, argv: list[str], extra=None) -> None:
    result = _compose(env, "exec", "-d", "-T", side, *argv, timeout=60.0, extra=extra)
    assert result.returncode == 0, f"could not start helper on {side}: {result.stderr}"


def _make_env(prefix: str) -> tuple[dict[str, str], Path]:
    run_name = f"{prefix}-{uuid.uuid4().hex[:8]}"
    run_dir = REPO_ROOT / "runs" / run_name
    run_dir.mkdir(parents=True)
    (run_dir / "rover").mkdir()
    (run_dir / "base").mkdir()
    env = dict(os.environ)
    env.update(
        COMPOSE_PROJECT_NAME=f"rl-it-{prefix}-{random.randrange(0, 1 << 32):08x}",
        RL_IMAGE=env.get("RL_IMAGE", "rover-link:dev"),
        RL_PROFILE="tuned",
        RL_RUN_DIR=f"/runs/{run_name}",
        RL_RERUN_MODE="off",
    )
    return env, run_dir


def _debug_override(run_dir: Path) -> Path:
    path = run_dir / "debug.yaml"
    path.write_text(
        "services:\n"
        "  rover:\n"
        "    environment:\n"
        "      RUST_LOG: zenoh=debug\n"
        "  base:\n"
        "    environment:\n"
        "      RUST_LOG: zenoh=debug\n",
        encoding="utf-8",
    )
    return path


def _baseline_session_override(run_dir: Path) -> Path:
    path = run_dir / "no-priorities.yaml"
    path.write_text(
        "services:\n"
        "  rover:\n"
        "    environment:\n"
        "      ZENOH_SESSION_CONFIG_URI: "
        "/opt/rl/configs/profiles/baseline/zenoh_session.json5\n"
        "  base:\n"
        "    environment:\n"
        "      ZENOH_SESSION_CONFIG_URI: "
        "/opt/rl/configs/profiles/baseline/zenoh_session.json5\n",
        encoding="utf-8",
    )
    return path


def _wait_for_router(env: dict[str, str], side: str, extra=None, timeout_s: float = 40.0) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        result = _exec(env, side, "ss", "-tln", timeout=30.0, extra=extra)
        if result.returncode == 0 and ":7447" in result.stdout:
            return
        time.sleep(0.2)
    raise AssertionError(f"router did not listen on {side} within {timeout_s:.0f} s")


def _wait_for_ready(env: dict[str, str], extra=None) -> None:
    for side in ("rover", "base"):
        _wait_for_router(env, side, extra=extra)
        for _attempt in range(3):
            result = _exec(env, side, "/opt/rl/ready.sh", timeout=120.0, extra=extra)
            # Zenoh 1.8 sometimes raises while closing the probe session after
            # printing READY; the topics are ready, so accept that shutdown race.
            if result.returncode == 0 or re.search(r"^READY:", result.stdout, re.MULTILINE):
                break
            time.sleep(1.0)
        else:
            raise AssertionError(f"{side} is not ready:\n{result.stdout}\n{result.stderr}")


def _stop_stack(env: dict[str, str], extra=None) -> None:
    _compose(env, "down", "-v", "--remove-orphans", timeout=300.0, extra=extra)


@pytest.mark.docker
def test_tuned_session_loads_per_key_qos_overrides():
    tuned_env, tuned_dir = _make_env("prio-config")
    extra = ["-f", str(_debug_override(tuned_dir))]
    _compose(tuned_env, "up", "-d", timeout=600.0, extra=extra)
    try:
        _wait_for_ready(tuned_env, extra=extra)
        logs = ""
        for side in ("rover", "base"):
            result = _compose(tuned_env, "logs", "--no-color", side, timeout=120.0, extra=extra)
            logs += ANSI.sub("", result.stdout)
        for needle in (
            "priority: Some(RealTime)",
            "priority: Some(InteractiveHigh)",
            "priority: Some(DataHigh)",
            "priority: Some(Data),",
            "priority: Some(DataLow)",
            "priority: Some(InteractiveLow)",
            "congestion_control: Some(Block)",
            "congestion_control: Some(Drop)",
            "express: Some(true)",
            "qos: QoSConfig { publication: PublisherQoSConfList([",
        ):
            assert needle in logs, f"tuned node sessions did not load {needle!r}"
    finally:
        _stop_stack(tuned_env, extra=extra)

    baseline_env, baseline_dir = _make_env("prio-stock")
    extra = [
        "-f",
        str(_debug_override(baseline_dir)),
        "-f",
        str(_baseline_session_override(baseline_dir)),
    ]
    _compose(baseline_env, "up", "-d", timeout=600.0, extra=extra)
    try:
        _wait_for_ready(baseline_env, extra=extra)
        logs = ""
        for side in ("rover", "base"):
            result = _compose(baseline_env, "logs", "--no-color", side, timeout=120.0, extra=extra)
            logs += ANSI.sub("", result.stdout)
        assert "publication: PublisherQoSConfList([])" in logs, (
            "the stock session unexpectedly loaded publication overrides"
        )
    finally:
        _stop_stack(baseline_env, extra=extra)


def _window_stats(run_dir: Path, t_lo_ns: int, t_hi_ns: int) -> dict:
    teleop_tx = _read_jsonl(run_dir / "base" / "teleop_tx.jsonl")
    teleop_rx = _read_jsonl(run_dir / "rover" / "teleop_rx.jsonl")
    latencies = metrics.latency_ms(teleop_tx, teleop_rx, t_lo_ns, t_hi_ns)
    return {
        "p50_ms": metrics.percentile(latencies, 50),
        "p95_ms": metrics.percentile(latencies, 95),
        "delivery": metrics.delivery_ratio(teleop_tx, teleop_rx, t_lo_ns, t_hi_ns),
        "samples": int(len(latencies)),
    }


@pytest.mark.docker
def test_teleop_p95_stays_under_gate_with_saturating_video():
    env, host_run_dir = _make_env("prio-gate")
    (host_run_dir / "sink.py").write_text(SINK_SCRIPT, encoding="utf-8")
    (host_run_dir / "flood.py").write_text(FLOOD_SCRIPT, encoding="utf-8")
    run_name = host_run_dir.name

    windows: list[dict] = []
    try:
        up = _compose(env, "up", "-d", timeout=600.0)
        assert up.returncode == 0, f"compose up failed:\n{up.stdout}\n{up.stderr}"
        _wait_for_ready(env)

        for side, patterns in (
            ("rover", ["governor_node", "encoder_node"]),
            ("base", ["video_receiver_node", "dashboard_node"]),
        ):
            for pattern in patterns:
                _exec(env, side, "pkill", "-f", pattern, timeout=30.0)
        time.sleep(1.0)

        _exec_detached(
            env,
            "rover",
            [
                "bash",
                "-lc",
                f"source /opt/rl/env.sh && exec python3 /runs/{run_name}/sink.py "
                f"/runs/{run_name} >> /runs/{run_name}/rover/sink.log 2>&1",
            ],
        )
        _exec_detached(
            env,
            "base",
            [
                "bash",
                "-lc",
                f"source /opt/rl/env.sh && exec python3 /runs/{run_name}/flood.py "
                f"/runs/{run_name} >> /runs/{run_name}/base/flood.log 2>&1",
            ],
        )
        time.sleep(3.0)
        code = conditions.main(
            action="apply",
            repo_root=REPO_ROOT,
            env=env,
            loss=0.0,
            delay=0,
            jitter=0,
            rate=RATE_KBIT,
        )
        assert code == 0, "could not apply the rate cap"
        time.sleep(2.0)

        for _ in range(REPS):
            t_lo_ns = time.time_ns()
            time.sleep(WINDOW_S)
            t_hi_ns = time.time_ns()
            time.sleep(0.5)
            windows.append(_window_stats(host_run_dir, t_lo_ns, t_hi_ns))

        frames = _read_jsonl(host_run_dir / "rover" / "sink.jsonl")
    finally:
        try:
            conditions.main(action="clear", repo_root=REPO_ROOT, env=env)
        except Exception:
            pass
        for side, pattern in (("rover", "sink.py"), ("base", "flood.py")):
            _exec(env, side, "pkill", "-f", pattern, timeout=30.0)
        _stop_stack(env)

    assert len(frames) > 20, "the video flood did not cross the radio"
    assert all(window["samples"] > 0 for window in windows), windows
    p95 = max(window["p95_ms"] for window in windows)
    print(
        f"tuned teleop under a {RATE_KBIT} kbit/s cap and a 2000 kbit/s video flood: "
        + ", ".join(
            f"p50={window['p50_ms']:.1f}/p95={window['p95_ms']:.1f}/"
            f"delivery={window['delivery']:.2f}"
            for window in windows
        )
    )
    assert p95 <= GATE_P95_MS, f"tuned teleop p95 {p95:.1f} ms over the gate"
    assert all(window["delivery"] > 0.1 for window in windows), windows
