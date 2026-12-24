"""Router session stability on a loaded lossy link (Epic 06, issue #141).

The tuned profile splits the radio link into a reliable TCP link and a
best-effort UDP link. Both share the netem queue, so a saturating video flow
can hold a reliable science sample in the Zenoh link queue for longer than
the transport's ``wait_before_close`` budget. The stock router value of 5 s
then closed the transport, and every class lost data until the reconnect
finished. This test guards against that: with the real video source, 20 % loss
and a 2000 kbit/s cap for 60 s, neither router may report ``session_lost``,
telemetry has to keep at least 75 % of its samples, and every heartbeat
failsafe engagement up to the end of the window has to recover within the
gate's 3 s re-arm bound, with none left open.

The impaired stack keeps running for one re-arm bound past the window, so an
engagement in the last moments of the window has as long to recover as any
other. An engagement inside those extra seconds cannot be given the full bound
(the stack stops first), so it is counted in the summary but not judged.
"""

from __future__ import annotations

import json
import os
import random
import re
import subprocess
import time
import uuid
from dataclasses import dataclass
from pathlib import Path

import pytest
from rover_link_harness import conditions, metrics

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

LOSS_PCT = 20.0
DELAY_MS = 100
RATE_KBIT = 2000
WARMUP_S = 5.0
WINDOW_S = 60.0
# A sample counts as delivered only if it arrives this soon after the window.
# The stack runs longer than this, and that must not make the limit easier.
GRACE_S = 2.0 + 2.0 * DELAY_MS / 1000.0
TELEMETRY_MIN = 0.75
MIN_VIDEO_FRAMES = 30
# Gate G9's re-arm bound. The heartbeat is best-effort, so a single heartbeat
# gap above the 500 ms watchdog threshold is normal at 20 % loss with a video
# burst in the FIFO; what must hold is that the watchdog re-arms the link and
# never stays engaged.
REARM_LIMIT_NS = 3_000_000_000
# How long the impaired stack runs past the window: one full re-arm bound for
# an engagement at the very end of it.
READ_PAST_S = REARM_LIMIT_NS / 1e9


def _read_jsonl(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    records: list[dict] = []
    with path.open(encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            try:
                records.append(json.loads(line))
            except json.JSONDecodeError:
                continue
    return records


def _compose(env: dict[str, str], *args: str, timeout: float = 300.0):
    return subprocess.run(
        COMPOSE_BASE + list(args),
        env=env,
        capture_output=True,
        text=True,
        timeout=timeout,
    )


def _exec(env: dict[str, str], side: str, *argv: str, timeout: float = 120.0):
    return _compose(env, "exec", "-T", side, *argv, timeout=timeout)


def _make_env() -> tuple[dict[str, str], Path]:
    run_name = f"it-session-{uuid.uuid4().hex[:8]}"
    run_dir = REPO_ROOT / "runs" / run_name
    run_dir.mkdir(parents=True)
    (run_dir / "rover").mkdir()
    (run_dir / "base").mkdir()
    env = dict(os.environ)
    env.update(
        COMPOSE_PROJECT_NAME=f"rl-it-session-{random.randrange(0, 1 << 32):08x}",
        RL_IMAGE=env.get("RL_IMAGE", "rover-link:dev"),
        RL_PROFILE="tuned",
        RL_RUN_DIR=f"/runs/{run_name}",
        RL_RERUN_MODE="off",
    )
    return env, run_dir


def _wait_for_ready(env: dict[str, str], timeout_s: float = 120.0) -> None:
    for side in ("rover", "base"):
        deadline = time.monotonic() + timeout_s
        result = None
        while time.monotonic() < deadline:
            result = _exec(env, side, "/opt/rl/ready.sh", timeout=60.0)
            # Zenoh 1.8 occasionally raises while closing the probe session
            # after printing READY; the topics are ready, so accept that race.
            if result.returncode == 0 or re.search(r"^READY:", result.stdout, re.MULTILINE):
                break
            time.sleep(1.0)
        else:
            detail = "" if result is None else f"\n{result.stdout}\n{result.stderr}"
            raise AssertionError(f"{side} not ready after {timeout_s:.0f} s{detail}")


def _window(records: list[dict], t_lo_ns: int, t_hi_ns: int, key: str = "t_sent_ns") -> list[dict]:
    return [record for record in records if t_lo_ns <= int(record[key]) <= t_hi_ns]


def _session_losses(run_dir: Path) -> list[dict]:
    losses: list[dict] = []
    for side in ("rover", "base"):
        for record in _read_jsonl(run_dir / side / "zenoh_events.jsonl"):
            if record.get("event") == "session_lost":
                losses.append({"side": side, **record})
    return losses


@dataclass(frozen=True)
class FailsafeReport:
    judged: list[int]
    stuck: list[int]
    slow: list[tuple[int, int]]
    late: list[int]


def _judge_failsafes(
    events: list[dict], t_from_ns: int, t_hi_ns: int, t_stop_ns: int
) -> FailsafeReport:
    """Sort failsafe engagements by whether they re-armed within the bound.

    Engagements in ``[t_from_ns, t_hi_ns]`` are judged: ``stuck`` never
    re-armed, ``slow`` holds ``(engaged_ns, took_ns)`` for a re-arm after
    ``REARM_LIMIT_NS``. Engagements in ``(t_hi_ns, t_stop_ns]`` are ``late``:
    they had less than the bound, so an open one proves nothing. After
    ``t_stop_ns`` the stack is being torn down and a silent heartbeat is
    expected, so those are left out.
    """
    engaged = [r["t_ns"] for r in events if r["event"] == "failsafe_engaged"]
    rearmed = [r["t_ns"] for r in events if r["event"] == "failsafe_rearmed"]
    judged = [t_ns for t_ns in engaged if t_from_ns <= t_ns <= t_hi_ns]
    stuck: list[int] = []
    slow: list[tuple[int, int]] = []
    for t_ns in judged:
        took_ns = min((r - t_ns for r in rearmed if r >= t_ns), default=None)
        if took_ns is None:
            stuck.append(t_ns)
        elif took_ns > REARM_LIMIT_NS:
            slow.append((t_ns, took_ns))
    late = [t_ns for t_ns in engaged if t_hi_ns < t_ns <= t_stop_ns]
    return FailsafeReport(judged, stuck, slow, late)


def test_failsafes_are_judged_up_to_the_end_of_the_window():
    s = 1_000_000_000

    def report(*events: tuple[str, float]) -> FailsafeReport:
        records = [{"event": f"failsafe_{name}", "t_ns": int(t * s)} for name, t in events]
        return _judge_failsafes(records, 0, 60 * s, 63 * s)

    at_the_end = report(("engaged", 60), ("rearmed", 63))
    assert (at_the_end.judged, at_the_end.stuck, at_the_end.slow) == ([60 * s], [], [])
    assert report(("engaged", 60)).stuck == [60 * s]
    assert report(("engaged", 10), ("rearmed", 14)).slow == [(10 * s, 4 * s)]
    after_the_end = report(("engaged", 61), ("engaged", 64))
    assert (after_the_end.judged, after_the_end.stuck) == ([], [])
    assert after_the_end.late == [61 * s]


def _delivery_by_second(
    tx: list[dict], rx: list[dict], t_lo_ns: int, t_hi_ns: int, t_grace_ns: int
) -> str:
    """Describe telemetry delivery for each second of the window, by send time.

    Each second reads ``delivered/sent@worst delay in seconds``. A stall is a
    run of seconds with nothing delivered; a slow drain keeps delivering while
    the delay climbs, or delivers after ``t_grace_ns``, too late to count.
    """
    first_recv: dict[int, int] = {}
    for record in rx:
        seq, t_recv_ns = record["seq"], record["t_recv_ns"]
        first_recv[seq] = min(t_recv_ns, first_recv.get(seq, t_recv_ns))
    seconds = max(1, (t_hi_ns - t_lo_ns) // 1_000_000_000)
    sent = [0] * seconds
    delays: list[list[float]] = [[] for _ in range(seconds)]
    too_late = 0
    for record in _window(tx, t_lo_ns, t_hi_ns):
        # The sleep overshoots by a few ms; those sends join the last second.
        second = min((record["t_sent_ns"] - t_lo_ns) // 1_000_000_000, seconds - 1)
        sent[second] += 1
        t_recv_ns = first_recv.get(record["seq"])
        if t_recv_ns is None:
            continue
        if t_recv_ns > t_grace_ns:
            too_late += 1
        else:
            delays[second].append((t_recv_ns - record["t_sent_ns"]) / 1e9)

    longest = run = 0
    for count, arrived in zip(sent, delays, strict=True):
        run = run + 1 if count and not arrived else 0
        longest = max(longest, run)
    worst = max((max(arrived) for arrived in delays if arrived), default=float("nan"))
    cells = [
        f"{len(arrived)}/{count}@{max(arrived):.1f}" if arrived else f"0/{count}@-"
        for count, arrived in zip(sent, delays, strict=True)
    ]
    rows = [
        f"  {start:2d} s: " + " ".join(cells[start : start + 10]) for start in range(0, seconds, 10)
    ]
    header = (
        "telemetry by second sent (delivered/sent@worst delay in s): longest run "
        f"with nothing delivered {longest} s, worst delay {worst:.1f} s, "
        f"{too_late} arrived too late to count"
    )
    return "\n".join([header, *rows])


def test_delivery_by_second_tells_a_stall_from_a_slow_drain():
    s = 1_000_000_000
    tx = [{"seq": i, "t_sent_ns": i * s // 2} for i in range(8)]

    def describe(delays: dict[int, float]) -> str:
        rx = [{"seq": i, "t_recv_ns": tx[i]["t_sent_ns"] + int(d * s)} for i, d in delays.items()]
        return _delivery_by_second(tx, rx, 0, 4 * s, 5 * s)

    stalled = describe({0: 0.1, 1: 0.1, 6: 0.1})
    assert "nothing delivered 2 s, worst delay 0.1 s, 0 arrived" in stalled
    assert stalled.endswith("2/2@0.1 0/2@- 0/2@- 1/2@0.1")
    draining = describe({i: 0.5 * i for i in range(8)})
    assert "nothing delivered 1 s, worst delay 2.5 s, 2 arrived" in draining
    assert draining.endswith("2/2@0.5 2/2@1.5 2/2@2.5 0/2@-")


@pytest.mark.docker
def test_tuned_session_survives_loaded_lossy_link():
    env, host_run_dir = _make_env()
    losses: list[dict] = []
    t_apply_ns = t_lo_ns = t_hi_ns = t_stop_ns = 0
    try:
        up = _compose(env, "up", "-d", timeout=600.0)
        assert up.returncode == 0, f"compose up failed:\n{up.stdout}\n{up.stderr}"
        _wait_for_ready(env)

        t_apply_ns = time.time_ns()
        code = conditions.main(
            action="apply",
            repo_root=REPO_ROOT,
            env=env,
            loss=LOSS_PCT,
            delay=DELAY_MS,
            jitter=0,
            rate=RATE_KBIT,
        )
        assert code == 0, "could not apply the lossy capped condition"

        time.sleep(WARMUP_S)
        t_lo_ns = time.time_ns()
        time.sleep(WINDOW_S)
        t_hi_ns = time.time_ns()
        time.sleep(READ_PAST_S)
        t_stop_ns = time.time_ns()
        losses = _session_losses(host_run_dir)
    finally:
        try:
            conditions.main(action="clear", repo_root=REPO_ROOT, env=env)
        except Exception:
            pass
        _compose(env, "down", "-v", "--remove-orphans", timeout=300.0)

    telemetry_tx = _read_jsonl(host_run_dir / "rover" / "telemetry_tx.jsonl")
    telemetry_rx = _read_jsonl(host_run_dir / "base" / "telemetry_rx.jsonl")
    video_rx = _window(
        _read_jsonl(host_run_dir / "base" / "video_rx.jsonl"), t_lo_ns, t_hi_ns, "t_recv_ns"
    )
    estop = _read_jsonl(host_run_dir / "rover" / "estop_events.jsonl")

    sent = _window(telemetry_tx, t_lo_ns, t_hi_ns)
    t_grace_ns = t_hi_ns + int(GRACE_S * 1e9)
    on_time = [record for record in telemetry_rx if record["t_recv_ns"] <= t_grace_ns]
    delivered = metrics.delivery_ratio(telemetry_tx, on_time, t_lo_ns, t_hi_ns)
    by_second = _delivery_by_second(telemetry_tx, telemetry_rx, t_lo_ns, t_hi_ns, t_grace_ns)
    # Science shares the TCP link with the e-stop. A stalled TCP link shows here
    # and nowhere else, so it is reported, though this test sets no limit on it.
    science = metrics.delivery_ratio(
        _read_jsonl(host_run_dir / "rover" / "science_tx.jsonl"),
        _read_jsonl(host_run_dir / "base" / "science_rx.jsonl"),
        t_lo_ns,
        t_hi_ns,
    )
    failsafes = _judge_failsafes(estop, t_apply_ns, t_hi_ns, t_stop_ns)
    in_window_losses = [record for record in losses if record["t_ns"] >= t_apply_ns]

    print(
        f"session stability: telemetry {len(sent)} sent, delivery {delivered:.3f}, "
        f"science delivery {science:.3f}, "
        f"video frames {len(video_rx)}, session_lost {len(losses)}, "
        f"failsafe engagements {len(failsafes.judged)} "
        f"(+{len(failsafes.late)} after the window, not judged)\n"
        f"{by_second}"
    )

    assert not in_window_losses, (
        "the tuned router dropped its session under "
        f"{LOSS_PCT:.0f} % loss and {RATE_KBIT} kbit/s: {in_window_losses}"
    )
    assert len(video_rx) >= MIN_VIDEO_FRAMES, (
        f"only {len(video_rx)} video frames crossed the radio in {WINDOW_S:.0f} s; "
        "the session was not under the intended video load"
    )
    assert len(sent) > 0, "the rover published no telemetry during the window"
    assert delivered >= TELEMETRY_MIN, (
        f"telemetry delivery {delivered:.3f} is below {TELEMETRY_MIN} over {WINDOW_S:.0f} s\n"
        f"{by_second}"
    )
    assert not failsafes.stuck, (
        f"the heartbeat watchdog engaged and never re-armed: {failsafes.stuck}"
    )
    assert not failsafes.slow, (
        f"the heartbeat watchdog took longer than {REARM_LIMIT_NS / 1e9:.0f} s "
        f"to re-arm: {failsafes.slow}"
    )
