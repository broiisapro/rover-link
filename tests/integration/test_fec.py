"""Error correction for video on a link that loses packets.

Two loss rates on one stack. At 10 % the parity has to bring frames back. At
40 % it can't keep up, so whole frames go missing, and none of the pictures
that depend on them may count as shown.
"""

from __future__ import annotations

import re
import time
from collections import Counter

import pytest
from rover_link_harness.impair.netem import NetemBackend
from rover_link_harness.schemas import ConditionParams
from test_video_options import OptionStack, option_stack

pytestmark = pytest.mark.docker

SETTLE_S = 5.0
MEASURE_S = 25.0


def reported_packet_loss(stack: OptionStack) -> float:
    """``packet_loss_pct`` from one of the reports that the governor gets."""
    topic = "/rl/video/receiver_report"
    echo = ("ros2", "topic", "echo", "--once", "--field", "packet_loss_pct", topic)
    result = stack.compose("exec", "-T", "base", *echo, timeout=60.0)
    value = re.search(r"^\.?(nan|\d+(\.\d+)?)$", result.stdout, re.MULTILINE)
    assert value, result.stdout + result.stderr
    return float(value.group(1))


def frames_under_loss(
    stack: OptionStack, backend: NetemBackend, loss_pct: float
) -> tuple[list[dict], float]:
    """The frames that arrived while the link lost ``loss_pct`` %, and the loss reported."""
    condition = ConditionParams(loss_pct=loss_pct, loss_model="bernoulli", delay_ms=0, jitter_ms=0)
    backend.apply(condition)
    try:
        time.sleep(SETTLE_S)
        start_ns = time.time_ns()
        time.sleep(MEASURE_S)
        end_ns = time.time_ns()
        reported_pct = reported_packet_loss(stack)
        # Records are written in order, so a later one means these are complete.
        stack.wait_for("base", "video_rx.jsonl", lambda r: r["t_recv_ns"] > end_ns, 1, 30.0)
    finally:
        backend.clear()
    records = [r for r in stack.records("base", "video_rx.jsonl") if r["stream"] == "full"]
    return [r for r in records if start_ns <= r["t_recv_ns"] <= end_ns], reported_pct


def wrongly_shown(records: list[dict]) -> list[int]:
    """Frames that counted as shown without a complete, decoded run back to a keyframe."""
    wrong = []
    complete = False
    previous = None
    for record in records:
        if previous is None or record["frame_seq"] != previous + 1:
            complete = False
        complete = record["decode_ok"] and (record["keyframe"] or complete)
        if record["displayable"] and not complete:
            wrong.append(record["frame_seq"])
        previous = record["frame_seq"]
    return wrong


def missing_frames(records: list[dict]) -> int:
    return records[-1]["frame_seq"] - records[0]["frame_seq"] + 1 - len(records)


def from_first_keyframe(records: list[dict]) -> list[dict]:
    """The measured span may open in the middle of a run whose keyframe is older."""
    first = next(index for index, record in enumerate(records) if record["keyframe"])
    return records[first:]


def test_wrongly_shown_finds_a_picture_built_on_a_lost_frame() -> None:
    def record(seq: int, keyframe: bool = False, ok: bool = True, shown: bool = True) -> dict:
        return {"frame_seq": seq, "keyframe": keyframe, "decode_ok": ok, "displayable": shown}

    assert wrongly_shown([record(1, keyframe=True), record(2), record(3)]) == []
    assert wrongly_shown([record(1, keyframe=True), record(3), record(4, keyframe=True)]) == [3]
    assert wrongly_shown([record(1, keyframe=True), record(2, ok=False), record(3)]) == [2, 3]
    assert wrongly_shown([record(1, keyframe=True), record(3, shown=False)]) == []


def test_lost_shards_are_repaired_and_lost_frames_never_shown() -> None:
    with option_stack({"fec_enabled": True}) as stack:
        # No whole frames are sent now, and sweeps don't start before this passes.
        ready = stack.compose("exec", "-T", "base", "/opt/rl/ready.sh", "--timeout", "60")
        assert re.search(r"^READY:", ready.stdout, re.MULTILINE), ready.stdout + ready.stderr

        backend = NetemBackend(lambda side, argv: stack.compose("exec", "-T", side, *argv))

        records, reported_pct = frames_under_loss(stack, backend, 10.0)
        light = from_first_keyframe(records)
        repaired = [r for r in light if r["shards_rx"] < r["fec_k"] + r["fec_m"]]
        lost = Counter(r["fec_k"] + r["fec_m"] - r["shards_rx"] for r in light)
        shown = [r for r in repaired if r["decode_ok"] and r["displayable"]]
        print(
            f"10 % loss: {len(light)} frames arrived, {missing_frames(light)} missing, "
            f"{len(repaired)} had lost shards, {len(shown)} of those were shown; "
            f"shards lost per frame: {sorted(lost.items())}; {reported_pct:.1f} % reported"
        )
        # Two seconds of video are few shards, so the number is coarse.
        assert 0.0 < reported_pct < 30.0
        assert all(r["shards_rx"] >= r["fec_k"] for r in light), "rebuilt from too few shards"
        assert shown
        # Shards that travel in one packet are lost together. Then hardly any
        # frame loses only a part of them, and parity is useless.
        assert len(repaired) > missing_frames(light)
        assert wrongly_shown(light) == []

        records, reported_pct = frames_under_loss(stack, backend, 40.0)
        heavy = from_first_keyframe(records)
        print(
            f"40 % loss: {len(heavy)} frames arrived, {missing_frames(heavy)} missing, "
            f"{reported_pct:.1f} % reported"
        )
        assert reported_pct > 15.0
        assert missing_frames(heavy) > 0, "without a missing frame this shows nothing"
        assert all(r["shards_rx"] >= r["fec_k"] for r in heavy), "rebuilt from too few shards"
        assert wrongly_shown(heavy) == []
