"""Per-key Zenoh priorities on the wire (PRD §17 risk 2).

Two tuned stacks are compared: the committed session config, which renders the
class priorities from ``qos_profiles.yaml``, and a variant whose node sessions
use the stock (baseline) session config, which has no ``qos.publication``
block. Both keep the tuned router (TCP + UDP links, 32 KiB socket buffers), so
the only difference is the per-key QoS override.

A saturating best-effort video flow is injected in the same direction as
teleop (base -> rover): a publisher on the base emits 16 KiB VideoFrame
messages at 15 Hz (about 2000 kbit/s) and a subscriber on the rover makes the
key expression interesting across the radio. With ``rate 800kbit`` on both
radio egress paths, the video flow exceeds the cap. Three 8 s windows per
variant give the median one-way teleop latency and delivery.

The test asserts the tuned variant keeps teleop p95 below the 400 ms gate and
strictly below the no-priority variant, and prints both sets of numbers.
"""

from __future__ import annotations

import json
import os
import random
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
WINDOW_S = 8.0
REPS = 3
GATE_P95_MS = 400.0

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


def on_frame(msg):
    with open(f"{run_dir}/rover/sink.jsonl", "a", encoding="utf-8", buffering=1) as handle:
        handle.write(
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
node = Node("video_flood")
pub = node.create_publisher(
    VideoFrame, "/rl/video/frames", profile_for(TopicClass.VIDEO, "tuned")
)
payload = bytes(16000)
seq = 0
period = 1.0 / 15.0
next_t = time.monotonic()
last_log_ns = time.time_ns()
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
    now_ns = time.time_ns()
    if now_ns - last_log_ns >= 1_000_000_000:
        with open(f"{run_dir}/base/flood.jsonl", "a", encoding="utf-8", buffering=1) as handle:
            handle.write(
                json.dumps({"t_ns": now_ns, "sent": seq}, separators=(",", ":")) + "\\n"
            )
        last_log_ns = now_ns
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
        result = _exec(env, side, "/opt/rl/ready.sh", timeout=120.0, extra=extra)
        assert result.returncode == 0, f"{side} is not ready:\n{result.stdout}\n{result.stderr}"


def _stop_nodes(env: dict[str, str], side: str, patterns: list[str], extra=None) -> None:
    for pattern in patterns:
        _exec(env, side, "pkill", "-f", pattern, timeout=30.0, extra=extra)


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


def _run_variant(with_priorities: bool) -> dict:
    run_name = f"prio-{uuid.uuid4().hex[:8]}"
    host_run_dir = REPO_ROOT / "runs" / run_name
    host_run_dir.mkdir(parents=True)
    (host_run_dir / "rover").mkdir()
    (host_run_dir / "base").mkdir()
    (host_run_dir / "sink.py").write_text(SINK_SCRIPT, encoding="utf-8")
    (host_run_dir / "flood.py").write_text(FLOOD_SCRIPT, encoding="utf-8")

    env = dict(os.environ)
    env.update(
        COMPOSE_PROJECT_NAME=f"rl-it-prio-{random.randrange(0, 1 << 32):08x}",
        RL_IMAGE=env.get("RL_IMAGE", "rover-link:dev"),
        RL_PROFILE="tuned",
        RL_RUN_DIR=f"/runs/{run_name}",
        RL_RERUN_MODE="off",
    )
    extra: list[str] | None = None
    if not with_priorities:
        override = host_run_dir / "no-priorities.yaml"
        override.write_text(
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
        extra = ["-f", str(override)]

    windows: list[dict] = []
    try:
        up = _compose(env, "up", "-d", timeout=600.0, extra=extra)
        assert up.returncode == 0, f"compose up failed:\n{up.stdout}\n{up.stderr}"
        _wait_for_ready(env, extra=extra)

        _stop_nodes(env, "rover", ["governor_node", "encoder_node"], extra=extra)
        _stop_nodes(env, "base", ["video_receiver_node", "dashboard_node"], extra=extra)
        time.sleep(1.0)

        _exec_detached(
            env,
            "rover",
            [
                "bash",
                "-lc",
                f"source /opt/rl/env.sh && exec python3 /runs/{run_name}/sink.py /runs/{run_name}",
            ],
            extra=extra,
        )
        _exec_detached(
            env,
            "base",
            [
                "bash",
                "-lc",
                f"source /opt/rl/env.sh && exec python3 /runs/{run_name}/flood.py /runs/{run_name}",
            ],
            extra=extra,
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
        flood = _read_jsonl(host_run_dir / "base" / "flood.jsonl")
    finally:
        try:
            conditions.main(action="clear", repo_root=REPO_ROOT, env=env)
        except Exception:
            pass
        for side, pattern in (("rover", "sink.py"), ("base", "flood.py")):
            _exec(env, side, "pkill", "-f", pattern, timeout=30.0, extra=extra)
        _compose(env, "down", "-v", "--remove-orphans", timeout=300.0, extra=extra)

    return {
        "windows": windows,
        "frames": len(frames),
        "flood_samples": len(flood),
        "label": "tuned" if with_priorities else "no-priorities",
    }


def _median(values: list[float]) -> float:
    ordered = sorted(values)
    middle = len(ordered) // 2
    if len(ordered) % 2:
        return ordered[middle]
    return (ordered[middle - 1] + ordered[middle]) / 2


@pytest.mark.docker
def test_priority_keeps_teleop_latency_low_under_video_saturation():
    tuned = _run_variant(with_priorities=True)
    noprio = _run_variant(with_priorities=False)

    for result in (tuned, noprio):
        assert result["frames"] > 20, f"{result['label']}: video flood did not cross the radio"
        assert result["flood_samples"] > 5, f"{result['label']}: flood publisher did not run"
        assert all(window["samples"] > 0 for window in result["windows"]), result

    tuned_p95 = _median([window["p95_ms"] for window in tuned["windows"]])
    noprio_p95 = _median([window["p95_ms"] for window in noprio["windows"]])
    tuned_p50 = _median([window["p50_ms"] for window in tuned["windows"]])
    noprio_p50 = _median([window["p50_ms"] for window in noprio["windows"]])
    tuned_delivery = _median([window["delivery"] for window in tuned["windows"]])
    noprio_delivery = _median([window["delivery"] for window in noprio["windows"]])

    rows = [
        f"{result['label']}: p50={_median([w['p50_ms'] for w in result['windows']]):.1f} ms "
        f"p95={_median([w['p95_ms'] for w in result['windows']]):.1f} ms "
        f"delivery={_median([w['delivery'] for w in result['windows']]):.3f} "
        f"windows="
        + ", ".join(
            f"{w['p50_ms']:.1f}/{w['p95_ms']:.1f}/{w['delivery']:.2f}" for w in result["windows"]
        )
        for result in (tuned, noprio)
    ]
    print("\n".join(rows))

    assert tuned_p95 <= GATE_P95_MS, f"tuned teleop p95 {tuned_p95:.1f} ms over the gate"
    assert tuned_p95 < noprio_p95, (
        f"priorities did not help: tuned p95 {tuned_p95:.1f} ms vs no-priority {noprio_p95:.1f} ms"
    )
    assert tuned_delivery > noprio_delivery, (
        f"priorities did not help delivery: {tuned_delivery:.3f} vs {noprio_delivery:.3f}"
    )
    assert tuned_p50 < noprio_p50, f"tuned p50 {tuned_p50:.1f} ms vs {noprio_p50:.1f} ms"
