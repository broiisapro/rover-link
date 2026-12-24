"""Real netem application on the running stack (gate G2's classic bug).

The integration stack is impaired through the harness itself
(``rover-link apply`` / ``clear``) and probed with ICMP between the two
containers. This is where the classic "impairment applied to one direction
only" bug shows up: delay 100 means 100 ms on each side's egress, so ping RTT
must be about 200 ms, not 100 or 400.

The measurements are chosen so that host load cannot change the verdict:

- delay is read from the *minimum* RTT of a 20-packet sample. Queueing on a
  loaded machine inflates the average but cannot lower the minimum, so min
  stays a direct measurement of the configured delay.
- loss uses 1200 packets at 50 per second. With 20 % independently per
  direction the round-trip survival probability is 0.8 x 0.8 = 0.64, so the
  expected loss is 36 %; 1200 samples put one standard deviation at 1.4
  percentage points, and the assertion band of 30 to 42 % is 4.3 of them on
  each side, so chance alone practically never fails it (with 300 packets it
  did, about once in 40 runs). One-sided application (20 %) and double
  application (1 - 0.8^4 = 59 %) are both far outside the band.
- every ``docker compose exec`` retries a few times: a transient
  ``No such exec instance`` after the Docker daemon restarts is an
  infrastructure failure, not a netem result.
"""

from __future__ import annotations

import json
import re
import time
from pathlib import Path
from typing import NamedTuple

import pytest
from rover_link_harness import conditions
from rover_link_harness.impair.netem import parse_readback, readback_matches
from rover_link_harness.schemas import ConditionParams

REPO_ROOT = Path(__file__).resolve().parents[2]

RTT_RE = re.compile(r"rtt min/avg/max/mdev = ([\d.]+)/([\d.]+)/([\d.]+)/([\d.]+) ms")
LOSS_RE = re.compile(r"([\d.]+)% packet loss")

DELAY_MS_PER_SIDE = 100
DELAY_LOW_MS = 170.0
DELAY_HIGH_MS = 230.0

LOSS_SAMPLES = 1200
LOSS_INTERVAL_S = 0.02
LOSS_LOW_PCT = 30.0
LOSS_HIGH_PCT = 42.0

EXEC_ATTEMPTS = 3
EXEC_RETRY_S = 1.0
TRANSIENT_EXEC_MARKERS = (
    "no such exec instance",
    "is not running",
    "cannot exec",
    "cannot connect to the docker daemon",
    "error during connect",
    "connection refused",
)


class PingStats(NamedTuple):
    min_ms: float
    avg_ms: float
    max_ms: float
    loss_pct: float
    sent: int


@pytest.fixture(autouse=True)
def clean_impairment(stack):
    clear_condition(stack)
    yield
    clear_condition(stack)


def _is_transient(result) -> bool:
    if result.returncode in (125, 126):
        return True
    text = f"{result.stderr}\n{result.stdout}".lower()
    return any(marker in text for marker in TRANSIENT_EXEC_MARKERS)


def _exec(stack, side: str, *cmd: str, timeout: float = 90.0):
    """Run one command in a container, retrying transient exec failures."""
    result = stack.exec(side, *cmd, timeout=timeout)
    for _attempt in range(EXEC_ATTEMPTS - 1):
        if not _is_transient(result):
            return result
        time.sleep(EXEC_RETRY_S)
        result = stack.exec(side, *cmd, timeout=timeout)
    return result


def apply_condition(stack, **options) -> ConditionParams:
    options.setdefault("loss", 0.0)
    options.setdefault("delay", 0)
    code = conditions.main(action="apply", repo_root=REPO_ROOT, env=stack.env, **options)
    assert code == 0
    return conditions.params_from_options(options)


def clear_condition(stack) -> None:
    conditions.main(action="clear", repo_root=REPO_ROOT, env=stack.env)


def resolve_peer(stack, side: str, peer: str) -> str:
    result = _exec(stack, side, "getent", "hosts", peer, timeout=30.0)
    assert result.returncode == 0, result.stderr
    return result.stdout.split()[0]


def ping(stack, *, count: int = 10, interval: float = 0.3, wait: int = 2) -> PingStats:
    peer_ip = resolve_peer(stack, "rover", "base")
    result = _exec(
        stack,
        "rover",
        "ping",
        "-c",
        str(count),
        "-i",
        str(interval),
        "-W",
        str(wait),
        peer_ip,
        timeout=60.0 + count * interval,
    )
    rtt = RTT_RE.search(result.stdout)
    loss = LOSS_RE.search(result.stdout)
    assert rtt is not None and loss is not None, result.stdout + result.stderr
    return PingStats(
        min_ms=float(rtt.group(1)),
        avg_ms=float(rtt.group(2)),
        max_ms=float(rtt.group(3)),
        loss_pct=float(loss.group(1)),
        sent=int(re.search(r"(\d+) packets transmitted", result.stdout).group(1)),
    )


def readback(stack, side: str) -> list:
    result = _exec(stack, side, "tc", "-j", "qdisc", "show", timeout=30.0)
    assert result.returncode == 0, result.stderr
    return json.loads(result.stdout)


@pytest.mark.docker
def test_delay_is_applied_to_both_directions(stack):
    apply_condition(stack, delay=DELAY_MS_PER_SIDE)
    stats = ping(stack, count=20, interval=0.1)
    print(
        f"delay {DELAY_MS_PER_SIDE} ms/side: min {stats.min_ms:.1f} ms, avg {stats.avg_ms:.1f} ms"
    )
    assert stats.loss_pct == 0.0, stats
    assert DELAY_LOW_MS <= stats.min_ms <= DELAY_HIGH_MS, stats


@pytest.mark.docker
def test_loss_is_applied(stack):
    apply_condition(stack, loss=20.0)
    stats = ping(stack, count=LOSS_SAMPLES, interval=LOSS_INTERVAL_S)
    print(
        f"loss 20 %/side: {stats.loss_pct:.1f} % over {stats.sent} round trips "
        f"(expected 36 %, band {LOSS_LOW_PCT:.0f}-{LOSS_HIGH_PCT:.0f} %)"
    )
    # Shown when the test fails: which side dropped too much or too little?
    for side in ("rover", "base"):
        print(f"{side}: {_exec(stack, side, 'tc', '-s', 'qdisc', 'show', timeout=30.0).stdout}")
    assert stats.sent == LOSS_SAMPLES, stats
    assert LOSS_LOW_PCT <= stats.loss_pct <= LOSS_HIGH_PCT, stats


@pytest.mark.docker
def test_rate_readback_is_500_kbit(stack):
    cond = apply_condition(stack, rate=500)
    for side in ("rover", "base"):
        raw = readback(stack, side)
        parsed = parse_readback(raw)
        assert parsed["rate_kbit"] == pytest.approx(500.0, abs=0.5), raw
        assert readback_matches(cond, raw), raw


@pytest.mark.docker
def test_readback_matches_delay_loss_and_rate(stack):
    cond = apply_condition(stack, delay=100, loss=5.0, rate=2000)
    for side in ("rover", "base"):
        raw = readback(stack, side)
        assert readback_matches(cond, raw), raw


@pytest.mark.docker
def test_bursty_loss_reads_back(stack):
    # tc takes loss probabilities as percentages. Sent as fractions they are
    # applied 100 times too small, which only a real tc shows.
    cond = apply_condition(
        stack,
        delay=100,
        loss=10.1,
        rate=2000,
        loss_model="gemodel",
        ge_p=0.0278,
        ge_r=0.25,
        ge_h=0.0,
        ge_k=0.999,
    )
    for side in ("rover", "base"):
        raw = readback(stack, side)
        assert readback_matches(cond, raw), raw


@pytest.mark.docker
def test_clear_restores_clean_rtt(stack):
    apply_condition(stack, delay=DELAY_MS_PER_SIDE)
    clear_condition(stack)
    stats = ping(stack, count=20, interval=0.05)
    print(f"after clear: min {stats.min_ms:.2f} ms, avg {stats.avg_ms:.2f} ms")
    # A 100 ms delay on each side cannot produce a sub-millisecond minimum, so
    # the minimum is the load-independent proof that the qdisc is gone.
    assert stats.min_ms < 1.0, stats
    for side in ("rover", "base"):
        assert parse_readback(readback(stack, side))["present"] is False
