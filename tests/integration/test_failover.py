"""Losing the video radio for a few seconds on a running stack.

``radio24`` goes dark on both sides. Small pictures have to arrive over
``radio900`` meanwhile, driving must not notice, and full video has to come back
by itself. ``radio900`` is as slow as in its budget all along: on a fast one,
pictures could never get in the way of driving. The limits are loose: this shows
that failover works, and the failover sweep measures how fast it is.

Everything is judged by the time stamps in the event logs, against stamps taken
in a container. How fast this test polls does not matter.
"""

from __future__ import annotations

import itertools
import json
import os
import random
import time
import uuid
from collections.abc import Callable
from pathlib import Path

import pytest
from rover_link_harness.compose import Compose
from rover_link_harness.impair.base import ConditionParams
from rover_link_harness.impair.netem import build_queue_args

pytestmark = pytest.mark.docker

REPO_ROOT = Path(__file__).resolve().parents[2]
OUTAGE_S = 5.0
THUMBNAIL_WITHIN_S = 2.5
FULL_WITHIN_S = 3.5
# What radio900 can carry, as in configs/profiles/tuned-dual/budget.yaml.
CONTROL_RADIO = ConditionParams(
    loss_pct=0, loss_model="bernoulli", delay_ms=0, jitter_ms=0, rate_kbit=250
)
# The rover stops by itself when it hears nothing for this long.
FAILSAFE_S = 0.5
# Frames sent before the governor knows about the outage. Down after 600 ms
# without an answer, a report every 200 ms, and the way to the encoder.
LAST_FULL_FRAME_S = 1.5


class Logs:
    """The event logs of a run that is still going on."""

    def __init__(self, run_dir: Path) -> None:
        self.run_dir = run_dir

    def rows(self, name: str) -> list[dict]:
        path = self.run_dir / name
        rows = []
        for line in path.read_text(encoding="utf-8").splitlines() if path.is_file() else []:
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError:
                continue  # the line being written
        return rows

    def pictures(self, stream: str, since_ns: int) -> list[int]:
        """When frames of this stream arrived that could be shown."""
        return [
            row["t_recv_ns"]
            for row in self.rows("base/video_rx.jsonl")
            if row.get("stream", "full") == stream
            and row["displayable"]
            and row["t_recv_ns"] >= since_ns
        ]


def _wait(what: str, found: Callable[[], bool], timeout_s: float) -> None:
    deadline = time.monotonic() + timeout_s
    while not found():
        assert time.monotonic() < deadline, f"no {what} in {timeout_s:.0f} s"
        time.sleep(0.2)


@pytest.fixture(scope="module")
def dual():
    run_name = f"it-failover-{uuid.uuid4().hex[:8]}"
    run_dir = REPO_ROOT / "runs" / run_name
    run_dir.mkdir(parents=True)
    env = dict(os.environ)
    env.update(
        COMPOSE_PROJECT_NAME=f"rl-it-failover-{random.randrange(0, 1 << 32):08x}",
        RL_RUN_DIR=f"/runs/{run_name}",
        RL_RERUN_MODE="off",
    )
    stack = Compose(repo_root=REPO_ROOT, env=env)
    try:
        stack.up(profile="tuned-dual", run_dir=env["RL_RUN_DIR"])
        yield stack, Logs(run_dir)
    finally:
        stack.down()


def _now_ns(stack: Compose) -> int:
    done = stack.exec_in("rover", ["date", "+%s%N"])
    assert done.returncode == 0, done.stderr
    return int(done.stdout)


def _tc_on_both_sides(stack: Compose, interfaces: dict[str, str], action: str, *rest: str) -> int:
    """Change the queue of one radio and return the time right before."""
    stamps = []
    for side, interface in interfaces.items():
        tc = " ".join(["tc", "qdisc", action, "dev", interface, "root", *rest])
        done = stack.exec_in(side, ["sh", "-c", f"date +%s%N && {tc}"])
        assert done.returncode == 0, done.stderr
        stamps.append(int(done.stdout.split()[0]))
    return stamps[0]


def test_video_radio_lost_for_five_seconds(dual):
    stack, logs = dual
    by_side = {side: stack.radio_interfaces(side) for side in ("rover", "base")}
    interfaces = {side: radios["radio24"] for side, radios in by_side.items()}
    slow = build_queue_args(CONTROL_RADIO)
    _tc_on_both_sides(stack, {s: r["radio900"] for s, r in by_side.items()}, "add", *slow)
    # Both radios answer and full video runs, so there is something to lose.
    now_ns = _now_ns(stack)
    _wait("full video", lambda: len(logs.pictures("full", now_ns)) > 30, 60.0)
    for radio in ("radio900", "radio24"):
        _wait(
            f"answer on {radio}",
            lambda radio=radio: any(
                row["radio"] == radio and row["up"] for row in logs.rows("rover/radio_health.jsonl")
            ),
            30.0,
        )

    dark_ns = _tc_on_both_sides(stack, interfaces, "add", "netem", "loss", "100%")
    time.sleep(OUTAGE_S)
    light_ns = _tc_on_both_sides(stack, interfaces, "del")
    _wait("full video after the outage", lambda: bool(logs.pictures("full", light_ns)), 30.0)
    full_ns = min(logs.pictures("full", light_ns))
    time.sleep(2.0)  # driving goes on after the switch back, too
    end_ns = _now_ns(stack)

    thumbnails = [t for t in logs.pictures("thumbnail", dark_ns) if t < light_ns]
    # The rover ignores a command that arrives too late, so it is no driving.
    driving = [
        row["t_recv_ns"]
        for row in logs.rows("rover/teleop_rx.jsonl")
        if dark_ns <= row["t_recv_ns"] <= end_ns and not row["stale"]
    ]
    gap_s = max(b - a for a, b in itertools.pairwise([dark_ns, *sorted(driving), end_ns])) / 1e9
    first_s = (min(thumbnails) - dark_ns) / 1e9 if thumbnails else None
    back_s = (full_ns - light_ns) / 1e9
    print(
        f"first small picture after {first_s} s, {len(thumbnails)} in the outage; "
        f"full video {back_s:.2f} s after it; longest gap in driving {gap_s * 1000:.0f} ms"
    )

    assert first_s is not None, "no small picture arrived during the outage"
    assert first_s <= THUMBNAIL_WITHIN_S
    assert back_s <= FULL_WITHIN_S
    assert gap_s < FAILSAFE_S, "driving stopped"
    stops = [
        row
        for row in logs.rows("rover/estop_events.jsonl")
        if row["event"] == "failsafe_engaged" and dark_ns <= row["t_ns"] <= end_ns
    ]
    assert not stops, "the rover stopped by itself"

    # Full video would fill the small control radio if it were sent anyway.
    full_sent = [
        row["t_sent_ns"]
        for row in logs.rows("rover/video_tx.jsonl")
        if row.get("stream", "full") == "full"
        and dark_ns + LAST_FULL_FRAME_S * 1e9 < row["t_sent_ns"] < light_ns
    ]
    assert not full_sent, f"{len(full_sent)} full frames were sent during the outage"
    # Once there and once back: the switch must not make it flap.
    modes = [
        row["mode"]
        for row in logs.rows("rover/video_mode.jsonl")
        if dark_ns <= row["t_ns"] <= end_ns
    ]
    assert modes == ["thumbnail", "full"]
