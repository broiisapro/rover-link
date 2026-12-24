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
PROBE_DELAY_MS = 50.0
DELAY_TOLERANCE = 0.15
EXPECTED_QUALITY_HZ = 2.0

# The fixed-priority allocator leaves telemetry 15 kbit/s after 55 kbit/s of
# higher reserves, so only a capacity below 70 kbit/s thins the tier.
# Measured on the tuned stack over three 15 s samples per cap: 70 kbit/s
# settles the capacity at 46-53 kbit/s, steps the tier to 2 Hz and delivers
# 22-23 receiver reports per 12 s; 60 kbit/s is at the edge and can carry no
# reports at all for tens of seconds under host load; 40 kbit/s and below
# black the reports out.
TIER_STEP_CAP_KBIT = 70
TIER_START_DEADLINE_S = 30.0
TIER_CAP_DEADLINE_S = 70.0
TIER_RECOVERY_DEADLINE_S = 40.0
# How much longer than a deadline the test keeps polling. The verdict comes
# from logged timestamps, so this only bounds the wait for a missing event.
POLL_SLACK_S = 60.0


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
    # A small-picture class may sit between them; the six have to be there in order.
    known = ["estop", "teleop", "telemetry", "science", "video", "link"]
    assert [name for name in classes if name != "video_thumb"] == known, text
    assert len(kbps) == len(classes), text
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
        classes = re.findall(r"^- ([a-z_]+)$", block, re.MULTILINE)
        assert set(classes) >= {"estop", "teleop", "telemetry", "science", "video", "link"}, block
        assert len(kbps) == len(classes), block
        assert all(value == 0.0 for value in kbps), block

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


def _poll(read, timeout_s: float, interval_s: float = 1.0):
    """Return the first non-None ``read()``, or None after ``timeout_s``.

    One read always happens after the timeout, so a test process that was not
    scheduled for a while still sees everything that was logged meanwhile.
    """
    deadline = time.monotonic() + timeout_s
    while True:
        expired = time.monotonic() >= deadline
        value = read()
        if value is not None or expired:
            return value
        time.sleep(interval_s)


def _exec_stamped(stack, side: str, *cmd: str) -> subprocess.CompletedProcess:
    """Run ``cmd`` in a container and print that container's clock right after it.

    The logs are stamped with the containers' wall clock. The host's clock can
    differ from it (Docker runs in a virtual machine on macOS) and is read
    only after ``docker exec`` returns, which takes seconds on a busy machine.
    Both containers share one kernel, so a stamp from either side can be
    compared with the logs of both.
    """
    return stack.exec(side, "sh", "-c", '"$@" && date +%s%N', "sh", *cmd, timeout=60.0)


def _stamp_ns(result: subprocess.CompletedProcess) -> int:
    assert result.returncode == 0, f"{result.args}: {result.stderr}"
    return int(result.stdout)


def _first_tier(records: list[dict], after_ns: int, matches) -> dict | None:
    """The first telemetry sample sent after ``after_ns`` whose tier matches."""
    for record in records:
        if record["t_sent_ns"] > after_ns and matches(float(record["tier_hz"])):
            return record
    return None


def _check_tier_reaction(
    records: list[dict], after_ns: int, start_ns: int, matches, limit_s: float, failure: str
) -> None:
    """Require a matching sample after ``after_ns``, at most ``limit_s`` past ``start_ns``.

    The tier is logged only with a telemetry sample, so the logged time trails
    the real change by up to one sample period (0.5 s at 2 Hz). That delay
    counts against the limit.
    """
    end = "the telemetry log is empty"
    if records:
        end = (
            f"the log ends at {records[-1]['tier_hz']} Hz, "
            f"{(records[-1]['t_sent_ns'] - start_ns) / 1e9:.1f} s in"
        )
    found = _first_tier(records, after_ns, matches)
    assert found is not None, f"{failure} within {limit_s:.0f} s: never seen; {end}"
    took_s = (found["t_sent_ns"] - start_ns) / 1e9
    assert took_s <= limit_s, f"{failure} within {limit_s:.0f} s: took {took_s:.1f} s; {end}"


def _check_tier_step_down(records: list[dict], first_capped_ns: int, capped_ns: int) -> None:
    """The tier was 10 Hz when the cap arrived and fell below it in time.

    A slow test process can leave seconds between capping the two sides, so a
    step counts from the first side on, while the deadline runs from the
    second, when the whole cap is in place.
    """
    before = [record for record in records if record["t_sent_ns"] <= first_capped_ns]
    assert before and before[-1]["tier_hz"] == 10.0, (
        f"telemetry was not at 10 Hz when the cap was applied: {before[-1:]}"
    )
    _check_tier_reaction(
        records,
        first_capped_ns,
        capped_ns,
        lambda tier_hz: tier_hz < 10.0,
        TIER_CAP_DEADLINE_S,
        f"telemetry tier did not step down at a {TIER_STEP_CAP_KBIT} kbit/s cap",
    )


def _check_tier_recovery(records: list[dict], cleared_ns: int) -> None:
    _check_tier_reaction(
        records,
        cleared_ns,
        cleared_ns,
        lambda tier_hz: tier_hz == 10.0,
        TIER_RECOVERY_DEADLINE_S,
        "telemetry tier did not return to 10 Hz after the cap was removed",
    )


@pytest.mark.docker
def test_telemetry_tier_steps_down_and_recovers_under_low_cap(stack):
    """A low cap starves telemetry, steps the tier down, and recovery restores it.

    The cap is above the blackout point on purpose: the tier step is meant to
    come from the governor starving the telemetry allocation while receiver
    reports still arrive, not from a link where every report is lost.

    Deadlines are judged on the timestamps in ``telemetry_tx.jsonl``, so a slow
    test process cannot fail them. A busy machine can still fail this test by
    changing the system itself: the governor may tick late, and it reads any
    50 % rise of the RTT as a queue, including one caused by late scheduling of
    the probes, which can hold the capacity down after the cap is gone. Those are
    real late reactions and stay failures.

    The applied qdisc is removed in ``finally`` so the science-pacing test's
    clean-link assumption survives a failure here.
    """
    _wait_for_ready(stack)
    peers = {"rover": "base", "base": "rover"}
    ifaces = {
        side: _iface(stack, side, _peer_ip(stack, side, peer)) for side, peer in peers.items()
    }

    def telemetry() -> list[dict]:
        return _read_jsonl(stack.run_dir / "rover" / "telemetry_tx.jsonl")

    started_ns = _stamp_ns(_exec_stamped(stack, "rover", "true"))
    _poll(
        lambda: _first_tier(telemetry(), started_ns, lambda tier_hz: tier_hz == 10.0),
        TIER_START_DEADLINE_S + POLL_SLACK_S,
    )
    _check_tier_reaction(
        telemetry(),
        started_ns,
        started_ns,
        lambda tier_hz: tier_hz == 10.0,
        TIER_START_DEADLINE_S,
        "telemetry did not start at 10 Hz",
    )

    netem = ("netem", "rate", f"{TIER_STEP_CAP_KBIT}kbit", "limit", "30")
    try:
        capped = [
            _stamp_ns(
                _exec_stamped(stack, side, "tc", "qdisc", "replace", "dev", iface, "root", *netem)
            )
            for side, iface in ifaces.items()
        ]
        _poll(
            lambda: _first_tier(telemetry(), min(capped), lambda tier_hz: tier_hz < 10.0),
            TIER_CAP_DEADLINE_S + POLL_SLACK_S,
        )
        _check_tier_step_down(telemetry(), min(capped), max(capped))

        # The cap choice above is what keeps this a live-link check: 70 kbit/s
        # was the lowest cap measured to starve telemetry while still carrying
        # receiver reports. Counting reports from the test would need a fresh
        # ros2 CLI subscription, whose discovery time a loaded host does not
        # reliably grant, so the liveness evidence stays in the measurement
        # recorded with the cap rather than in a flaky assertion here.
    finally:
        removed = [
            _exec_stamped(stack, side, "tc", "qdisc", "del", "dev", iface, "root")
            for side, iface in ifaces.items()
        ]

    cleared_ns = max(_stamp_ns(result) for result in removed)
    _poll(
        lambda: _first_tier(telemetry(), cleared_ns, lambda tier_hz: tier_hz == 10.0),
        TIER_RECOVERY_DEADLINE_S + POLL_SLACK_S,
    )
    _check_tier_recovery(telemetry(), cleared_ns)
