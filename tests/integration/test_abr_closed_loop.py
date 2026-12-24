"""Closed-loop adaptive bitrate under a rate cap (Epic 03, issue #99).

The test drives the real two-container stack through the whole loop: a rate
cap makes the receiver report loss or RTT growth, the governor estimates
capacity, allocates the budget and commands a lower encoder bitrate; removing
the cap lets the controller climb again. A second baseline stack under the
same cap keeps its 2000 kbit/s pin and accumulates a higher video stall rate,
which is the comparison the tuned profile has to win.

Every deadline and window is judged on the timestamps in the run's event logs,
measured from the moment the cap was applied or removed. That moment is read
from the container's clock in the same command that runs ``tc``: the logs are
stamped with the containers' wall clock, the host's clock can differ from it
(Docker runs in a virtual machine on macOS), and ``docker exec`` returns
seconds late on a busy machine. The two containers of a stack share one kernel,
so stamps from either side can be compared with the logs of both.
"""

from __future__ import annotations

import json
import os
import subprocess
import time
import uuid
from dataclasses import dataclass
from pathlib import Path

import pytest
from rover_link_harness.impair.netem import NetemBackend
from rover_link_harness.metrics import stall_stats
from rover_link_harness.schemas import ConditionParams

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

CAP_KBIT = 800
CAP_DEADLINE_S = 20.0
RECOVERY_DEADLINE_S = 40.0
RECOVERY_TARGET_KBPS = 1500
MIN_DISPLAYABLE_FPS = 12.0
VIDEO_WINDOW_S = 8.0
VIDEO_WINDOW_STEP_S = 2.0
BASELINE_SETTLE_S = 12.0
# How long each stream is measured for the comparison of their stalls. In 8 s the
# baseline's share varied between 28 and 88 % from run to run, because a few lost
# keyframes decide it; that is too close to the tuned stream's worst 8 s.
COMPARISON_WINDOW_S = 24.0
# The controller overshoots on the way down: while the queue is congested the
# receiver reports are lost with the video, the stale-evidence rule
# decays the estimate to the floor, and the target recovers only once the
# queue drains. The viewer keeps 12 fps within a few seconds of the target
# bottoming out, so the cap phase allows this adaptation before measuring.
CAPPED_FPS_DEADLINE_S = 30.0
# Queue depth for the cap. The harness derives 10 packets (about 100 ms of
# full-size packets) for 800 kbit/s, which is too small for an H.264 keyframe
# burst: every keyframe after the first was lost and the receiver stayed
# non-displayable for the whole cap. 30 packets still keeps the RTT signal
# bounded (netem's own default is 1000 packets, which buffered seconds of
# video). The rate itself is the issue's 800 kbit/s.
CAP_LIMIT_PKTS = 30
# How much longer than a deadline the test keeps polling. The verdict comes
# from logged timestamps, so this only bounds the wait for a missing event.
POLL_SLACK_S = 60.0


@dataclass
class BaselineStack:
    env: dict[str, str]
    run_dir: Path


def _read_jsonl(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    records: list[dict] = []
    with path.open(encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if line:
                try:
                    records.append(json.loads(line))
                except json.JSONDecodeError:
                    continue
    return records


def _wait_for_ready(env: dict[str, str], timeout_s: float = 120.0) -> None:
    deadline = time.monotonic() + timeout_s
    result = None
    while time.monotonic() < deadline:
        result = subprocess.run(
            COMPOSE_BASE + ["exec", "-T", "base", "/opt/rl/ready.sh"],
            env=env,
            capture_output=True,
            text=True,
            timeout=60.0,
        )
        if result.returncode == 0:
            return
        time.sleep(2.0)
    detail = "" if result is None else f"\n{result.stdout}\n{result.stderr}"
    raise AssertionError(f"base not ready after {timeout_s:.0f} s{detail}")


def _exec(env: dict[str, str], service: str, *cmd: str, timeout: float = 60.0):
    return subprocess.run(
        COMPOSE_BASE + ["exec", "-T", service, *cmd],
        env=env,
        capture_output=True,
        text=True,
        timeout=timeout,
    )


class _StampedTc:
    """Container exec that notes when each side's qdisc was added or removed.

    ``date`` runs in the same container command as ``tc``, so the stamp does
    not include the time ``docker exec`` needs to return.
    """

    def __init__(self, exec_in) -> None:
        self._exec_in = exec_in
        self._stamps_ns: dict[str, dict[str, int]] = {"add": {}, "del": {}}

    def __call__(self, side: str, argv) -> subprocess.CompletedProcess:
        argv = list(argv)
        if argv[:2] != ["tc", "qdisc"] or argv[2] not in self._stamps_ns:
            return self._exec_in(side, argv)
        result = self._exec_in(side, ["sh", "-c", '"$@" && date +%s%N', "sh", *argv])
        if result.returncode == 0:
            self._stamps_ns[argv[2]][side] = int(result.stdout)
        return result

    def span_ns(self, action: str) -> tuple[int, int]:
        """When the first and the last side's qdisc was added or removed."""
        stamps = self._stamps_ns[action]
        assert set(stamps) == {"rover", "base"}, f"tc qdisc {action} ran only on {sorted(stamps)}"
        return min(stamps.values()), max(stamps.values())


def _apply_rate_cap(exec_in) -> NetemBackend:
    """Apply the issue's rate cap through the harness netem builder.

    The rate is the issue's 800 kbit/s on both sides. The queue limit is set
    explicitly: the harness-derived 10 packets drops every keyframe burst,
    and netem's default 1000-packet queue buffers seconds of video, so the
    ABR sees either a dead stream or an 8 s RTT instead of the rate cap.
    """
    backend = NetemBackend(exec_in)
    backend.apply(
        ConditionParams(
            loss_pct=0.0,
            loss_model="bernoulli",
            delay_ms=0,
            jitter_ms=0,
            rate_kbit=CAP_KBIT,
            limit_pkts=CAP_LIMIT_PKTS,
        )
    )
    return backend


def _poll(read, timeout_s: float, interval_s: float = 0.5):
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


def _target_at(bitrate: list[dict], t_ns: int) -> dict | None:
    """The record holding the target in force at ``t_ns`` (only changes are logged)."""
    before = [record for record in bitrate if record["t_ns"] <= t_ns]
    return before[-1] if before else None


def _first_target(bitrate: list[dict], after_ns: int, matches) -> dict | None:
    """The first record at or after ``after_ns`` with a matching target in force."""
    current = _target_at(bitrate, after_ns)
    later = [record for record in bitrate if record["t_ns"] > after_ns]
    for record in ([current] if current else []) + later:
        if matches(record["bitrate_kbps"]):
            return record
    return None


def _check_target_drop(bitrate: list[dict], first_capped_ns: int, capped_ns: int) -> dict:
    """The target was at or above the cap, then fell below it in time.

    A slow test process can leave seconds between capping the two sides, so a
    drop counts from the first side on, while the deadline runs from the
    second, when the whole cap is in place. A target that was already below
    the cap would say nothing about the reaction to it.
    """
    before = _target_at(bitrate, first_capped_ns)
    assert before is not None and before["bitrate_kbps"] >= CAP_KBIT, (
        f"target was not above the {CAP_KBIT} kbit/s cap when it was applied: {before}"
    )
    dropped = _first_target(bitrate, first_capped_ns, lambda kbps: kbps < CAP_KBIT)
    failure = (
        f"bitrate target did not drop below the {CAP_KBIT} kbit/s cap within {CAP_DEADLINE_S:.0f} s"
    )
    assert dropped is not None, f"{failure}: never seen; last record {bitrate[-1]}"
    took_s = (dropped["t_ns"] - capped_ns) / 1e9
    assert took_s <= CAP_DEADLINE_S, f"{failure}: took {took_s:.1f} s"
    # A keyframe request logs the unchanged target under its own reason, so the
    # first record with a lower target is always the command that lowered it.
    assert dropped["reason"] == "abr", dropped
    return dropped


def _check_target_recovery(bitrate: list[dict], first_cleared_ns: int, cleared_ns: int) -> None:
    # A target that ignores the cap would "recover" before the cap is even gone.
    capped = _target_at(bitrate, first_cleared_ns)
    assert capped is not None and capped["bitrate_kbps"] <= RECOVERY_TARGET_KBPS, (
        f"target was not held down until the cap was removed: {capped}"
    )
    found = _first_target(bitrate, cleared_ns, lambda kbps: kbps > RECOVERY_TARGET_KBPS)
    failure = (
        f"bitrate target did not climb above {RECOVERY_TARGET_KBPS} kbit/s within "
        f"{RECOVERY_DEADLINE_S:.0f} s after the cap was removed"
    )
    assert found is not None, f"{failure}: never seen; last record {bitrate[-1:]}"
    took_s = (found["t_ns"] - cleared_ns) / 1e9
    assert took_s <= RECOVERY_DEADLINE_S, f"{failure}: took {took_s:.1f} s"


def _frame_rate(frames: list[dict], key: str, end_ns: int) -> float:
    """Unique frames per second in the video window ending at ``end_ns``."""
    start_ns = end_ns - int(VIDEO_WINDOW_S * 1e9)
    seqs = {frame["frame_seq"] for frame in frames if start_ns <= frame[key] <= end_ns}
    return len(seqs) / VIDEO_WINDOW_S


def _stall_pct(video_rx: list[dict], end_ns: int) -> float:
    """Stalled share of the comparison window ending at ``end_ns``, edges included.

    ``stall_stats`` sees only gaps between two displayable frames: a freeze
    that runs over the edge of the window is missed, and a window without any
    displayable frame gives NaN, which would make a completely frozen stream
    lose a "stalls more" comparison. A marker frame at each edge makes the same
    rule count those gaps too.
    """
    start_ns = end_ns - int(COMPARISON_WINDOW_S * 1e9)
    edges = [
        {"frame_seq": -1, "t_recv_ns": start_ns, "displayable": True},
        {"frame_seq": -2, "t_recv_ns": end_ns, "displayable": True},
    ]
    return stall_stats(video_rx + edges, start_ns, end_ns).pct


def _window_ends(capped_ns: int, dropped_ns: int) -> list[int]:
    """Ends of the windows in which the capped stream may prove itself.

    One window every 2 s for 30 s after the target dropped, or after the cap
    was complete if a slow test process capped the second side later than that.
    Windows that start before the cap are left out, because their frames did
    not cross it.
    """
    steps = int(CAPPED_FPS_DEADLINE_S / VIDEO_WINDOW_STEP_S) + 1
    origin_ns = max(capped_ns, dropped_ns)
    ends = [origin_ns + int(step * VIDEO_WINDOW_STEP_S * 1e9) for step in range(steps)]
    return [end_ns for end_ns in ends if end_ns - int(VIDEO_WINDOW_S * 1e9) >= capped_ns]


def _watchable_window(video_rx: list[dict], capped_ns: int, dropped_ns: int) -> int | None:
    """End of the first window that reached the displayable frame rate.

    Only windows the receive log has already passed are judged, so a verdict
    does not depend on how early the log was read.
    """
    log_end_ns = max((record["t_recv_ns"] for record in video_rx), default=0)
    displayable = [record for record in video_rx if record["displayable"]]
    for end_ns in _window_ends(capped_ns, dropped_ns):
        if end_ns > log_end_ns:
            break
        if _frame_rate(displayable, "t_recv_ns", end_ns) >= MIN_DISPLAYABLE_FPS:
            return end_ns
    return None


def _check_watchable(
    video_rx: list[dict], video_tx: list[dict], capped_ns: int, dropped_ns: int
) -> int:
    """The capped stream became watchable in time; returns the end of that window.

    A machine that is too busy to encode or decode 12 frames per second fails
    here without any fault of the link. That cannot be judged away, because the
    viewer really does not get the frames, but the two assertions and the
    receive rate tell a starved encoder, a lossy link and a starved decoder
    apart.
    """
    end_ns = _watchable_window(video_rx, capped_ns, dropped_ns)
    if end_ns is None:
        ends = _window_ends(capped_ns, dropped_ns)
        displayable = [record for record in video_rx if record["displayable"]]
        sent = max(_frame_rate(video_tx, "t_sent_ns", end) for end in ends)
        received = max(_frame_rate(video_rx, "t_recv_ns", end) for end in ends)
        shown = max(_frame_rate(displayable, "t_recv_ns", end) for end in ends)
        assert sent >= MIN_DISPLAYABLE_FPS, (
            f"the encoder itself produced at most {sent:.1f} fps, so {MIN_DISPLAYABLE_FPS} "
            "displayable fps was out of reach whatever the link did"
        )
        log_end_ns = max((record["t_recv_ns"] for record in video_rx), default=capped_ns)
        raise AssertionError(
            f"displayable fps at most {shown:.1f} (sent {sent:.1f}, received {received:.1f}), "
            f"below {MIN_DISPLAYABLE_FPS} for {CAPPED_FPS_DEADLINE_S:.0f} s after the target "
            f"dropped below the cap; the receive log ends {(log_end_ns - capped_ns) / 1e9:.1f} s "
            "into the cap and later windows do not count"
        )
    return end_ns


def _spread(name, rx, start_ns):
    out = []
    for w in (8, 16, 24):
        end = start_ns + w * 10**9
        edges = [{"frame_seq": -1, "t_recv_ns": start_ns, "displayable": True}, {"frame_seq": -2, "t_recv_ns": end, "displayable": True}]
        out.append(f"{stall_stats(rx + edges, start_ns, end).pct:.1f}")
    print("SPREAD", name, *out, flush=True)


def _settled_end_ns(watchable_end_ns: int) -> int:
    """End of the window in which the adapted stream is compared with the baseline.

    It starts where the first watchable window ends. That window itself cannot
    be used: being the first one that is good enough, it nearly always still
    holds the end of the freeze from the way down, and the comparison would set
    a stream that is adapting against a baseline that has long settled.
    """
    return watchable_end_ns + int(COMPARISON_WINDOW_S * 1e9)


def _check_baseline_stalls_more(
    bitrate: list[dict],
    video_rx: list[dict],
    video_tx: list[dict],
    end_ns: int,
    tuned_stall_pct: float,
) -> None:
    """Under its unchanged pin the baseline stalls more than the tuned stream.

    Gaps the baseline encoder left by itself are subtracted: with a second
    stack on the machine they can come from CPU contention, and they must not
    win the comparison for the tuned profile.
    """
    start_ns = end_ns - int(COMPARISON_WINDOW_S * 1e9)
    pinned = _target_at(bitrate, start_ns)
    assert pinned is not None, "no baseline target in force under the cap"
    targets = [pinned] + [record for record in bitrate if start_ns < record["t_ns"] <= end_ns]
    assert all(record["bitrate_kbps"] == 2000 for record in targets), (
        f"baseline target changed: {targets}"
    )

    assert max((record["t_recv_ns"] for record in video_rx), default=0) >= end_ns, (
        "the baseline receiver logged no frame after the measured window, so an empty "
        "window may mean a dead receiver instead of a stalled stream"
    )
    received_pct = _stall_pct(video_rx, end_ns)
    sent = [
        {**record, "t_recv_ns": record["t_sent_ns"], "displayable": True} for record in video_tx
    ]
    encoder_pct = _stall_pct(sent, end_ns)
    _spread("baseline", video_rx, start_ns)
    assert received_pct - encoder_pct > tuned_stall_pct, (
        f"baseline stall {received_pct:.1f} % less its encoder's own {encoder_pct:.1f} % is not "
        f"above the tuned {tuned_stall_pct:.1f} % under the same cap"
    )


@pytest.fixture(scope="module")
def baseline_stack() -> BaselineStack:
    image = os.environ.get("RL_IMAGE", "rover-link:dev")
    present = subprocess.run(["docker", "image", "inspect", image], capture_output=True, text=True)
    if present.returncode != 0:
        pytest.fail(f"image {image!r} not found; build it first (make image) or set RL_IMAGE")

    project = f"rl-it-abr-baseline-{uuid.uuid4().hex[:8]}"
    run_name = f"it-abr-baseline-{uuid.uuid4().hex[:8]}"
    run_dir = REPO_ROOT / "runs" / run_name
    run_dir.mkdir(parents=True, exist_ok=True)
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
        yield BaselineStack(env=env, run_dir=run_dir)
    finally:
        subprocess.run(
            COMPOSE_BASE + ["down", "-v", "--remove-orphans"],
            env=env,
            capture_output=True,
            timeout=300.0,
        )


@pytest.mark.docker
def test_abr_closed_loop_under_rate_cap(stack, request):
    """Tuned adapts to an 800 kbit/s cap and recovers; baseline does not.

    The baseline stack is created only after the tuned recovery check has
    passed. Two stacks each run a video encoder and decoder, and starting the
    second one during the tuned measurement adds enough CPU contention to
    stall the encoder, which the ABR correctly reads as loss and backs off;
    the comparison does not need the two stacks to run concurrently.
    """
    _wait_for_ready(stack.env)

    def bitrate() -> list[dict]:
        return _read_jsonl(stack.run_dir / "rover" / "bitrate.jsonl")

    def video_rx() -> list[dict]:
        return _read_jsonl(stack.run_dir / "base" / "video_rx.jsonl")

    def above_cap() -> dict | None:
        latest = bitrate()[-1:]
        return latest[0] if latest and latest[0]["bitrate_kbps"] >= CAP_KBIT else None

    # The tuned stream starts below the cap, where a later "target below the
    # cap" would be true without any reaction. Let it climb over the cap first.
    climbed = _poll(above_cap, 120.0)
    assert climbed, f"target never climbed to {CAP_KBIT} kbit/s before the cap: {bitrate()[-1:]}"

    tc = _StampedTc(lambda side, argv: stack.exec(side, *argv))
    cap_backend = _apply_rate_cap(tc)
    try:
        first_capped_ns, capped_ns = tc.span_ns("add")
        _poll(
            lambda: _first_target(bitrate(), first_capped_ns, lambda kbps: kbps < CAP_KBIT),
            CAP_DEADLINE_S + POLL_SLACK_S,
        )
        dropped_ns = _check_target_drop(bitrate(), first_capped_ns, capped_ns)["t_ns"]

        # The viewer gets a watchable stream again on the new target. The test
        # fails if that never happens.
        _poll(
            lambda: _watchable_window(video_rx(), capped_ns, dropped_ns),
            CAPPED_FPS_DEADLINE_S + POLL_SLACK_S,
        )
        watchable_end_ns = _check_watchable(
            video_rx(),
            _read_jsonl(stack.run_dir / "rover" / "video_tx.jsonl"),
            capped_ns,
            dropped_ns,
        )

        # Then measure what the viewer sees from there on, still under the cap.
        # A stream that freezes again logs no frame here; the wait then runs
        # out and the freeze counts in full.
        settled_end_ns = _settled_end_ns(watchable_end_ns)
        _poll(
            lambda: next((f for f in video_rx() if f["t_recv_ns"] >= settled_end_ns), None),
            COMPARISON_WINDOW_S + POLL_SLACK_S,
        )
        tuned_stall_pct = _stall_pct(video_rx(), settled_end_ns)
        _spread("tuned", video_rx(), watchable_end_ns)
    finally:
        cap_backend.clear()

    first_cleared_ns, cleared_ns = tc.span_ns("del")
    assert settled_end_ns <= first_cleared_ns, "the cap was removed before the tuned window ended"
    _poll(
        lambda: _first_target(bitrate(), cleared_ns, lambda kbps: kbps > RECOVERY_TARGET_KBPS),
        RECOVERY_DEADLINE_S + POLL_SLACK_S,
    )
    _check_target_recovery(bitrate(), first_cleared_ns, cleared_ns)

    baseline_stack = request.getfixturevalue("baseline_stack")
    _wait_for_ready(baseline_stack.env)
    baseline_tc = _StampedTc(lambda side, argv: _exec(baseline_stack.env, side, *argv))
    baseline_backend = _apply_rate_cap(baseline_tc)
    try:
        _, baseline_capped_ns = baseline_tc.span_ns("add")
        time.sleep(BASELINE_SETTLE_S + COMPARISON_WINDOW_S)
        # bitrate.jsonl records applied changes only; read the live command to
        # prove the governor is still pinning 2000 with the baseline reason.
        # The long timeout covers a slow start of the ros2 command line.
        command = _exec(
            baseline_stack.env,
            "rover",
            "ros2",
            "topic",
            "echo",
            "--once",
            "/rl/video/bitrate_cmd",
            timeout=120.0,
        )
        assert "bitrate_kbps: 2000" in command.stdout, command.stdout
        assert "reason: baseline" in command.stdout, command.stdout
    finally:
        baseline_backend.clear()

    # The measured window ends 36 s into the cap. Frames arrive again once the
    # cap is gone, so waiting for one tells a frozen stream from a dead receiver.
    end_ns = baseline_capped_ns + int((BASELINE_SETTLE_S + COMPARISON_WINDOW_S) * 1e9)
    baseline_cleared_ns, _ = baseline_tc.span_ns("del")
    assert end_ns <= baseline_cleared_ns, "the cap was removed before the baseline window ended"
    run_dir = baseline_stack.run_dir

    def frame_after_window() -> dict | None:
        frames = _read_jsonl(run_dir / "base" / "video_rx.jsonl")
        return next((frame for frame in frames if frame["t_recv_ns"] >= end_ns), None)

    _poll(frame_after_window, POLL_SLACK_S)
    _check_baseline_stalls_more(
        _read_jsonl(run_dir / "rover" / "bitrate.jsonl"),
        _read_jsonl(run_dir / "base" / "video_rx.jsonl"),
        _read_jsonl(run_dir / "rover" / "video_tx.jsonl"),
        end_ns,
        tuned_stall_pct,
    )
