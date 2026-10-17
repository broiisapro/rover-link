"""Real netem application on the running stack (gate G2's classic bug).

The integration stack is impaired through the harness itself
(``rover-link apply`` / ``clear``) and probed with ICMP between the two
containers. This is where the classic "impairment applied to one direction
only" bug shows up: delay 100 means 100 ms on each side's egress, so ping RTT
must be about 200 ms, not 100 or 400.
"""

from __future__ import annotations

import json
import re
from pathlib import Path
from typing import NamedTuple

import pytest
from rover_link_harness import conditions
from rover_link_harness.impair.netem import parse_readback, readback_matches
from rover_link_harness.schemas import ConditionParams

REPO_ROOT = Path(__file__).resolve().parents[2]

RTT_RE = re.compile(r"rtt min/avg/max/mdev = ([\d.]+)/([\d.]+)/([\d.]+)/([\d.]+) ms")
LOSS_RE = re.compile(r"([\d.]+)% packet loss")


class PingStats(NamedTuple):
    min_ms: float
    avg_ms: float
    max_ms: float
    loss_pct: float


@pytest.fixture(autouse=True)
def clean_impairment(stack):
    clear_condition(stack)
    yield
    clear_condition(stack)


def apply_condition(stack, **options) -> ConditionParams:
    options.setdefault("loss", 0.0)
    options.setdefault("delay", 0)
    code = conditions.main(action="apply", repo_root=REPO_ROOT, env=stack.env, **options)
    assert code == 0
    return conditions.params_from_options(options)


def clear_condition(stack) -> None:
    conditions.main(action="clear", repo_root=REPO_ROOT, env=stack.env)


def resolve_peer(stack, side: str, peer: str) -> str:
    result = stack.exec(side, "getent", "hosts", peer, timeout=30.0)
    assert result.returncode == 0, result.stderr
    return result.stdout.split()[0]


def ping(stack, *, count: int = 10, interval: float = 0.3, wait: int = 2) -> PingStats:
    peer_ip = resolve_peer(stack, "rover", "base")
    result = stack.exec(
        "rover",
        "ping",
        "-c",
        str(count),
        "-i",
        str(interval),
        "-W",
        str(wait),
        peer_ip,
        timeout=90.0,
    )
    rtt = RTT_RE.search(result.stdout)
    loss = LOSS_RE.search(result.stdout)
    assert rtt is not None and loss is not None, result.stdout + result.stderr
    return PingStats(
        min_ms=float(rtt.group(1)),
        avg_ms=float(rtt.group(2)),
        max_ms=float(rtt.group(3)),
        loss_pct=float(loss.group(1)),
    )


def readback(stack, side: str) -> list:
    result = stack.exec(side, "tc", "-j", "qdisc", "show", timeout=30.0)
    assert result.returncode == 0, result.stderr
    return json.loads(result.stdout)


@pytest.mark.docker
def test_delay_is_applied_to_both_directions(stack):
    apply_condition(stack, delay=100)
    stats = ping(stack)
    assert stats.loss_pct == 0.0, stats
    assert 170.0 <= stats.avg_ms <= 230.0, stats


@pytest.mark.docker
def test_loss_is_applied(stack):
    apply_condition(stack, loss=20.0)
    stats = ping(stack, count=20, interval=0.5, wait=2)
    # 20% independently per direction leaves about 64% of round trips intact.
    assert 15.0 <= stats.loss_pct <= 65.0, stats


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
def test_clear_restores_clean_rtt(stack):
    apply_condition(stack, delay=100)
    clear_condition(stack)
    stats = ping(stack)
    assert stats.min_ms < 1.0, stats
    assert stats.avg_ms < 5.0, stats
    for side in ("rover", "base"):
        assert parse_readback(readback(stack, side))["present"] is False
