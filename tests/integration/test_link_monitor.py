"""Stack-level link monitor, budget and governor checks (Epic 03).

These tests drive the real two-container stack: the tuned profile for the
monitor and budget assertions, and a second baseline-profile stack for the
"governor stays passive" check. Every stack and every qdisc the tests create
is removed in teardown, even when an assertion fails.
"""

from __future__ import annotations

import json
import os
import re
import subprocess
import time
import uuid
from pathlib import Path

import pytest

pytestmark = pytest.mark.docker

REPO_ROOT = Path(__file__).resolve().parents[2]
COMPOSE_BASE = [
    "docker",
    "compose",
    "--project-directory",
    str(REPO_ROOT),
    "-f",
    str(REPO_ROOT / "docker" / "compose.yaml"),
]

QUALITY_TOPIC = "/rl/link/quality/{side}"
ALLOCATION_TOPIC = "/rl/budget/allocation"
REPORT_TOPIC = "/rl/video/receiver_report"
PROBE_DELAY_MS = 50.0
DELAY_TOLERANCE = 0.15
EXPECTED_QUALITY_HZ = 2.0

# The fixed-priority allocator leaves telemetry 15 kbit/s after 55 kbit/s of
# higher reserves, so only a capacity below 70 kbit/s thins the tier (K45).
# Measured on the tuned stack over three 15 s samples per cap: 70 kbit/s
# settles the capacity at 46-53 kbit/s, steps the tier to 2 Hz and delivers
# 22-23 receiver reports per 12 s; 60 kbit/s is at the edge and can carry no
# reports at all for tens of seconds under host load; 40 kbit/s and below
# black the reports out.
TIER_STEP_CAP_KBIT = 70
TIER_CAP_DEADLINE_S = 70.0
TIER_RECOVERY_DEADLINE_S = 40.0


def _read_quality(run_dir: Path, side: str) -> list[dict]:
    path = run_dir / side / "link_quality.jsonl"
    if not path.is_file():
        return []
    records: list[dict] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        try:
            records.append(json.loads(line))
        except json.JSONDecodeError:
            continue
    return records


def _wait_for_ready(stack) -> None:
    deadline = time.monotonic() + 120.0
    result = None
    while time.monotonic() < deadline:
        result = stack.exec("base", "/opt/rl/ready.sh", timeout=60.0)
        if result.returncode == 0:
            return
        time.sleep(2.0)
    detail = "" if result is None else f"\n{result.stdout}\n{result.stderr}"
    raise AssertionError(f"base not ready after 120 s{detail}")


def _peer_ip(stack, side: str, peer: str) -> str:
    result = stack.exec(side, "getent", "hosts", peer, timeout=30.0)
    assert result.returncode == 0 and result.stdout.split(), result.stderr
    return result.stdout.split()[0]


def _iface(stack, side: str, peer_ip: str) -> str:
    result = stack.exec(side, "ip", "-o", "route", "get", peer_ip, timeout=30.0)
    assert result.returncode == 0, result.stderr
    match = re.search(r"dev (\S+)", result.stdout)
    assert match, result.stdout
    return match.group(1)


@pytest.mark.docker
def test_link_quality_rate_both_sides(stack):
    _wait_for_ready(stack)

    for side in ("rover", "base"):
        topic = QUALITY_TOPIC.format(side=side)
        result = stack.exec(side, "ros2", "topic", "echo", "--once", topic, timeout=30.0)
        assert result.returncode == 0, f"{side}: {result.stderr}"
        assert f"side: {side}" in result.stdout, result.stdout

    counts: dict[str, int] = {}
    for side in ("rover", "base"):
        path = stack.run_dir / side / "link_quality.jsonl"
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline and not path.is_file():
            time.sleep(0.5)
        counts[side] = len(_read_quality(stack.run_dir, side))

    window_s = 6.0
    time.sleep(window_s)
    for side in ("rover", "base"):
        after = len(_read_quality(stack.run_dir, side))
        rate = (after - counts[side]) / window_s
        assert 0.8 * EXPECTED_QUALITY_HZ <= rate <= 1.2 * EXPECTED_QUALITY_HZ, (
            f"{side} published {rate:.2f} quality samples per second"
        )


def _latest_rtt(run_dir: Path, side: str, not_before_ns: int = 0) -> float | None:
    records = [
        record for record in _read_quality(run_dir, side) if record.get("t_ns", 0) > not_before_ns
    ]
    if not records:
        return None
    return records[-1].get("rtt_p50_ms")


@pytest.mark.docker
def test_rtt_reflects_delay_on_both_directions(stack):
    _wait_for_ready(stack)
    peers = {"rover": "base", "base": "rover"}
    ifaces = {
        side: _iface(stack, side, _peer_ip(stack, side, peer)) for side, peer in peers.items()
    }
    baseline_deadline = time.monotonic() + 30.0
    baseline_ms: float | None = None
    while time.monotonic() < baseline_deadline and baseline_ms is None:
        baseline_ms = _latest_rtt(stack.run_dir, "rover")
        time.sleep(1.0)
    assert baseline_ms is not None, "no rover quality sample before the delay was applied"
    try:
        for side, iface in ifaces.items():
            added = stack.exec(
                side,
                "tc",
                "qdisc",
                "add",
                "dev",
                iface,
                "root",
                "netem",
                "delay",
                f"{int(PROBE_DELAY_MS)}ms",
                timeout=30.0,
            )
            assert added.returncode == 0, f"{side}: {added.stderr}"

        applied_ns = time.time_ns()
        expected_ms = 2.0 * PROBE_DELAY_MS
        low = expected_ms * (1.0 - DELAY_TOLERANCE)
        high = expected_ms * (1.0 + DELAY_TOLERANCE)
        # The monitor's window is 5 s: wait until it holds only delayed
        # probes, then compare the rise with the pre-delay baseline. Under a
        # loaded host the absolute RTT carries scheduling noise that cancels
        # out this way, while a one-sided or doubled delay still fails.
        settle_ns = 5_000_000_000
        deadline = time.monotonic() + 60.0
        measured: float | None = None
        while time.monotonic() < deadline:
            measured = _latest_rtt(stack.run_dir, "rover", applied_ns + settle_ns)
            if measured is not None and low <= measured - baseline_ms <= high:
                break
            time.sleep(1.0)
        assert measured is not None, "no settled rover quality sample after the delay was applied"
        delta_ms = measured - baseline_ms
        assert low <= delta_ms <= high, (
            f"rover rtt_p50_ms rose by {delta_ms:.1f} (baseline {baseline_ms:.1f}, "
            f"delayed {measured:.1f}) outside {low:.0f}-{high:.0f} for "
            f"{PROBE_DELAY_MS:.0f} ms per direction"
        )
    finally:
        for side, iface in ifaces.items():
            stack.exec(side, "tc", "qdisc", "del", "dev", iface, "root", timeout=30.0)


def _observe_topic(env: dict, topic: str, seconds: int = 12) -> list[str]:
    blocks: list[str] = []
    for _ in range(2):
        result = subprocess.run(
            COMPOSE_BASE
            + [
                "exec",
                "-T",
                "rover",
                "env",
                "PYTHONUNBUFFERED=1",
                "timeout",
                "-s",
                "KILL",
                str(seconds),
                "ros2",
                "topic",
                "echo",
                topic,
            ],
            env=env,
            capture_output=True,
            text=True,
            timeout=60.0,
        )
        blocks = [block for block in result.stdout.split("---") if block.strip()]
        if len(blocks) >= 2:
            break
    return blocks


@pytest.mark.docker
def test_budget_allocation_on_tuned_profile(stack):
    _wait_for_ready(stack)
    result = stack.exec("rover", "ros2", "topic", "echo", "--once", ALLOCATION_TOPIC, timeout=30.0)
    assert result.returncode == 0, result.stderr
    text = result.stdout

    capacity_match = re.search(r"capacity_kbps: ([0-9.]+)", text)
    assert capacity_match, text
    capacity_kbps = float(capacity_match.group(1))

    classes = re.findall(r"^- ([a-z_]+)$", text, re.MULTILINE)
    kbps = [float(value) for value in re.findall(r"^- ([0-9.]+)$", text, re.MULTILINE)]
    assert classes == ["estop", "teleop", "telemetry", "science", "video", "link"], text
    assert len(kbps) == 6, text
    assert sum(kbps) <= capacity_kbps * (1.0 + 1e-5) + 1e-6, (classes, kbps, capacity_kbps)

    # The ABR target is republished every second, so a lost best-effort
    # command cannot leave the encoder stale.
    commands = _observe_topic(stack.env, "/rl/video/bitrate_cmd")
    assert len(commands) >= 2, commands
    for block in commands:
        value = re.search(r"bitrate_kbps: ([0-9]+)", block)
        assert value and 150 <= int(value.group(1)) <= 2500, block
        assert "reason: abr" in block, block


@pytest.fixture(scope="module")
def baseline_stack():
    image = os.environ.get("RL_IMAGE", "rover-link:dev")
    project = f"rl-it-baseline-{uuid.uuid4().hex[:8]}"
    run_name = f"it-baseline-{uuid.uuid4().hex[:8]}"
    (REPO_ROOT / "runs" / run_name).mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env.update(
        COMPOSE_PROJECT_NAME=project,
        RL_IMAGE=image,
        RL_PROFILE="baseline",
        RL_RUN_DIR=f"/runs/{run_name}",
    )
    up = subprocess.run(
        COMPOSE_BASE + ["up", "-d"], env=env, capture_output=True, text=True, timeout=600.0
    )
    if up.returncode != 0:
        subprocess.run(
            COMPOSE_BASE + ["down", "-v", "--remove-orphans"],
            env=env,
            capture_output=True,
            timeout=300.0,
        )
        pytest.fail(f"baseline compose up failed:\n{up.stdout}\n{up.stderr}")
    try:
        yield env
    finally:
        subprocess.run(
            COMPOSE_BASE + ["down", "-v", "--remove-orphans"],
            env=env,
            capture_output=True,
            timeout=300.0,
        )


@pytest.mark.docker
def test_governor_passive_on_baseline_profile(baseline_stack):
    env = baseline_stack
    deadline = time.monotonic() + 60.0
    logs = ""
    while time.monotonic() < deadline:
        logs = subprocess.run(
            COMPOSE_BASE + ["logs", "rover"],
            env=env,
            capture_output=True,
            text=True,
            timeout=60.0,
        ).stdout
        if "governor stays passive" in logs:
            break
        time.sleep(2.0)
    assert "governor stays passive" in logs, logs[-2000:]

    allocations = _observe_topic(env, ALLOCATION_TOPIC)
    assert len(allocations) >= 2, f"baseline allocation was not published: {allocations}"
    for block in allocations:
        capacity = re.search(r"capacity_kbps: ([0-9.]+)", block)
        assert capacity and float(capacity.group(1)) == 0.0, block
        kbps = [float(value) for value in re.findall(r"^- ([0-9.]+)$", block, re.MULTILINE)]
        assert len(kbps) == 6 and all(value == 0.0 for value in kbps), block

    commands = _observe_topic(env, "/rl/video/bitrate_cmd")
    assert len(commands) >= 2, f"baseline pin was not published: {commands}"
    for block in commands:
        assert "bitrate_kbps: 2000" in block, block
        assert "reason: baseline" in block, block


def _science_rate_kbps(stack) -> float:
    result = stack.exec(
        "rover", "ros2", "param", "get", "/science_node", "science_rate_kbps", timeout=60.0
    )
    assert result.returncode == 0, result.stderr
    match = re.search(r"Double value is:\s*([0-9.]+)", result.stdout)
    assert match, result.stdout
    return float(match.group(1))


def _science_sample_count(run_dir: Path) -> int:
    path = run_dir / "rover" / "science_tx.jsonl"
    if not path.is_file():
        return 0
    return len([line for line in path.read_text(encoding="utf-8").splitlines() if line.strip()])


@pytest.mark.docker
def test_science_pacing_follows_allocation_on_clean_link(stack):
    """Science paces its 32 KiB samples at the rate the governor negotiates.

    The science limiter is a byte token bucket, so one sample needs
    ``32768 * 8 / 1000`` kbit/s of allocation to run at 1 Hz. The governor
    sets ``/science_node: science_rate_kbps`` from the science allocation; this
    test reads that parameter and compares it with the observed sample rate,
    which catches a limiter that ignores the parameter as well as one that
    paces faster than its allocation allows.
    """
    _wait_for_ready(stack)
    payload_kbps = 32768 * 8 / 1000.0

    deadline = time.monotonic() + 30.0
    while time.monotonic() < deadline and _science_sample_count(stack.run_dir) < 5:
        time.sleep(0.5)
    assert _science_sample_count(stack.run_dir) >= 5, "science did not start publishing"

    # The allocation is updated once per governor tick while the parameter
    # write is asynchronous, so sample the negotiated rate across the window
    # and accept any pacing the limiter could have used in it.
    rates = [_science_rate_kbps(stack)]
    before = _science_sample_count(stack.run_dir)
    window_start_s = time.monotonic()
    for _ in range(4):
        time.sleep(3.0)
        rates.append(_science_rate_kbps(stack))
    after = _science_sample_count(stack.run_dir)
    window_s = max(0.001, time.monotonic() - window_start_s)
    measured = after - before
    measured_hz = measured / window_s

    expected_low = min(rates) / payload_kbps * window_s
    expected_high = min(1.0, max(rates) / payload_kbps) * window_s
    # The science node publishes from a timer and the token bucket holds only
    # one sample, so a publish delayed by host load loses that slot instead of
    # banking it. Use the same 20 % margin as the rate assertion below; a
    # limiter that ignores the negotiated rate still misses by a wide margin.
    tolerance = max(2.0, 0.2 * max(expected_high, 1.0))
    assert max(0.0, expected_low - tolerance) <= measured <= expected_high + tolerance, (
        f"science sent {measured} samples in {window_s:.0f} s while the negotiated rate was "
        f"{min(rates):.1f}-{max(rates):.1f} kbit/s "
        f"(expected {expected_low:.1f}-{expected_high:.1f})"
    )
    if min(rates) >= payload_kbps:
        assert 0.8 <= measured_hz <= 1.2, (
            f"science rate {measured_hz:.2f} Hz is not about 1 Hz on a clean link"
        )


def _read_jsonl(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    records: list[dict] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        try:
            records.append(json.loads(line))
        except json.JSONDecodeError:
            continue
    return records


def _latest_telemetry_tier(run_dir: Path, not_before_ns: int = 0) -> float | None:
    records = [
        record
        for record in _read_jsonl(run_dir / "rover" / "telemetry_tx.jsonl")
        if record.get("t_sent_ns", 0) > not_before_ns
    ]
    if not records:
        return None
    return float(records[-1]["tier_hz"])


def _count_topic_messages(env: dict, topic: str, seconds: int = 8) -> int:
    result = subprocess.run(
        COMPOSE_BASE
        + [
            "exec",
            "-T",
            "rover",
            "env",
            "PYTHONUNBUFFERED=1",
            "timeout",
            "-s",
            "KILL",
            str(seconds),
            "ros2",
            "topic",
            "echo",
            topic,
            "--csv",
        ],
        env=env,
        capture_output=True,
        text=True,
        timeout=seconds + 30.0,
    )
    return len([line for line in result.stdout.splitlines() if line[:1].isdigit()])


@pytest.mark.docker
def test_telemetry_tier_steps_down_and_recovers_under_low_cap(stack):
    """A low cap starves telemetry, steps the tier down, and recovery restores it.

    The cap is above the blackout point on purpose: the tier step has to come
    from the governor starving the telemetry allocation while receiver reports
    still arrive, not from a link where every report is lost, and the test
    checks both halves. The applied qdisc is removed in ``finally`` so the
    science-pacing test's clean-link assumption survives a failure here.
    """
    _wait_for_ready(stack)
    peers = {"rover": "base", "base": "rover"}
    ifaces = {
        side: _iface(stack, side, _peer_ip(stack, side, peer)) for side, peer in peers.items()
    }

    deadline = time.monotonic() + 30.0
    while time.monotonic() < deadline and _latest_telemetry_tier(stack.run_dir) != 10.0:
        time.sleep(1.0)
    assert _latest_telemetry_tier(stack.run_dir) == 10.0, "telemetry did not start at 10 Hz"

    try:
        for side, iface in ifaces.items():
            applied = stack.exec(
                side,
                "tc",
                "qdisc",
                "replace",
                "dev",
                iface,
                "root",
                "netem",
                "rate",
                f"{TIER_STEP_CAP_KBIT}kbit",
                "limit",
                "30",
                timeout=30.0,
            )
            assert applied.returncode == 0, f"{side}: {applied.stderr}"
        capped_ns = time.time_ns()

        tier: float | None = None
        deadline = time.monotonic() + TIER_CAP_DEADLINE_S
        while time.monotonic() < deadline:
            tier = _latest_telemetry_tier(stack.run_dir, capped_ns)
            if tier is not None and tier < 10.0:
                break
            time.sleep(1.0)
        assert tier is not None and tier < 10.0, (
            f"telemetry tier stayed at {tier} Hz for {TIER_CAP_DEADLINE_S:.0f} s at a "
            f"{TIER_STEP_CAP_KBIT} kbit/s cap"
        )

        # The tier step must come from a live, starved link, not from a
        # blackout: while reports arrive the capacity estimate holds at the
        # delivered floor (measured 46-53 kbit/s at this cap), and a link
        # whose reports stopped decays to the 10 kbit/s minimum within
        # seconds (K44). Wait out that decay, then read the estimate the
        # governor is publishing. The report count is printed for the record;
        # it is not asserted because a fresh ros2 CLI subscription needs
        # discovery time a loaded host does not always grant.
        time.sleep(10.0)
        allocation = stack.exec(
            "rover", "ros2", "topic", "echo", "--once", ALLOCATION_TOPIC, timeout=30.0
        )
        assert allocation.returncode == 0, allocation.stderr
        capacity = re.search(r"capacity_kbps: ([0-9.]+)", allocation.stdout)
        assert capacity, allocation.stdout
        capacity_kbps = float(capacity.group(1))
        assert capacity_kbps > 20.0, (
            f"capacity estimate {capacity_kbps:.1f} kbit/s at the {TIER_STEP_CAP_KBIT} kbit/s "
            "cap is at the blackout minimum, so the tier step cannot be attributed to a live link"
        )
        print(
            f"capped link: capacity {capacity_kbps:.1f} kbit/s, "
            f"{_count_topic_messages(stack.env, REPORT_TOPIC, seconds=8)} receiver reports in 8 s"
        )
    finally:
        for side, iface in ifaces.items():
            stack.exec(side, "tc", "qdisc", "del", "dev", iface, "root", timeout=30.0)

    cleared_ns = time.time_ns()
    recovered: float | None = None
    deadline = time.monotonic() + TIER_RECOVERY_DEADLINE_S
    while time.monotonic() < deadline:
        recovered = _latest_telemetry_tier(stack.run_dir, cleared_ns)
        if recovered == 10.0:
            break
        time.sleep(1.0)
    assert recovered == 10.0, (
        f"telemetry tier stayed at {recovered} Hz for {TIER_RECOVERY_DEADLINE_S:.0f} s "
        "after the cap was removed"
    )
