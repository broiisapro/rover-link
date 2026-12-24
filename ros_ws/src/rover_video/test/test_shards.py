"""Frames rebuilt from shards: order, deadline, copies and strays."""

from __future__ import annotations

import math
import os
import random
import sys
from itertools import pairwise
from pathlib import Path
from types import SimpleNamespace

import pytest
from rover_video import fec
from rover_video.shards import (
    DEADLINE_NS,
    FIRST_REPORTS_NS,
    INITIAL_RATIO,
    MAX_DATA_SHARDS,
    QUEUE_DEPTH,
    SHARD_BYTES,
    AdaptiveParity,
    ProtectedEncoder,
    ShardAssembler,
    ShardLoss,
    ShardPacer,
    ratio_for_loss,
    split_frame,
)

# The receiving tests use one shape, whatever the sender would choose.
DATA_SHARDS = 8
M = 2
MS = 1_000_000


def _frame(seq: int) -> bytes:
    return random.Random(seq).randbytes(1000 + seq)


def _shards(
    seq: int, data: bytes | None = None, m: int = M, t_sent_ns: int = 0
) -> list[SimpleNamespace]:
    data = _frame(seq) if data is None else data
    return [
        SimpleNamespace(
            frame_seq=seq,
            codec="h264",
            t_sent_ns=t_sent_ns,
            shard_index=index,
            k=DATA_SHARDS,
            m=m,
            frame_bytes=len(data),
            data=shard,
        )
        for index, shard in enumerate(fec.encode(data, DATA_SHARDS, m))
    ]


def _feed(assembler: ShardAssembler, shards, t_ns: int = 0) -> list[int]:
    released = []
    for shard in shards:
        for frame in assembler.on_shard(shard, t_ns):
            assert frame.data == _frame(frame.frame_seq)
            released.append(frame.frame_seq)
    return released


def test_a_frame_comes_back_as_soon_as_enough_shards_arrived() -> None:
    assembler = ShardAssembler()
    shards = _shards(1)
    assert len(shards) == DATA_SHARDS + M
    assert _feed(assembler, shards[: DATA_SHARDS - 1]) == []
    assert _feed(assembler, shards[DATA_SHARDS - 1 : DATA_SHARDS]) == [1]
    assert _feed(assembler, shards[DATA_SHARDS:]) == [], "never a second time"


@pytest.mark.parametrize("m", range(5))
def test_any_m_shards_may_be_missing_in_any_order(m: int) -> None:
    rng = random.Random(m)
    assembler = ShardAssembler()
    for seq in range(1, 40):
        shards = _shards(seq, m=m)
        arrived = rng.sample(shards, DATA_SHARDS)
        assert _feed(assembler, arrived, seq * 66 * MS) == [seq]


def test_copies_of_a_shard_do_not_count_twice() -> None:
    assembler = ShardAssembler()
    shards = _shards(1)
    assert _feed(assembler, shards[:4] * 3) == []
    assert _feed(assembler, shards[4:DATA_SHARDS]) == [1]


def test_a_frame_with_too_few_shards_is_given_up_at_the_deadline() -> None:
    assembler = ShardAssembler()
    shards = _shards(1)
    assert _feed(assembler, shards[: DATA_SHARDS - 1]) == []
    assert assembler.poll(DEADLINE_NS) == []
    # What was missing arrives too late, with and without a poll before it.
    assert _feed(assembler, shards[DATA_SHARDS - 1 :], DEADLINE_NS + 1) == []

    assembler = ShardAssembler()
    assert _feed(assembler, shards[: DATA_SHARDS - 1]) == []
    assert _feed(assembler, shards[DATA_SHARDS - 1 :], DEADLINE_NS) == []


def test_the_last_moment_before_the_deadline_still_counts() -> None:
    assembler = ShardAssembler()
    shards = _shards(1)
    assert _feed(assembler, shards[: DATA_SHARDS - 1]) == []
    assert _feed(assembler, shards[DATA_SHARDS - 1 :], DEADLINE_NS - 1) == [1]


def test_frames_leave_in_order_when_their_shards_overtake_each_other() -> None:
    assembler = ShardAssembler()
    first, second = _shards(1), _shards(2)
    assert _feed(assembler, first[:5]) == []
    assert _feed(assembler, second) == [], "frame 1 can still be completed"
    assert _feed(assembler, first[5:], 10 * MS) == [1, 2]


def test_a_newer_frame_waits_no_longer_than_the_older_ones_deadline() -> None:
    assembler = ShardAssembler()
    assert _feed(assembler, _shards(1)[:3]) == []
    assert _feed(assembler, _shards(2), 66 * MS) == []
    assert assembler.poll(DEADLINE_NS - 1) == []
    assert [frame.frame_seq for frame in assembler.poll(DEADLINE_NS)] == [2]


def test_a_frame_of_which_nothing_arrived_holds_nothing_back() -> None:
    assembler = ShardAssembler()
    assert _feed(assembler, _shards(1)) == [1]
    assert _feed(assembler, _shards(3)) == [3]
    assert _feed(assembler, _shards(2)) == [], "too late: 3 is already out"


def test_the_shard_count_keeps_growing_after_the_frame_left() -> None:
    assembler = ShardAssembler()
    shards = _shards(1)
    (frame,) = [f for s in shards[:DATA_SHARDS] for f in assembler.on_shard(s, 0)]
    assert (frame.shards_rx, frame.settled(0)) == (DATA_SHARDS, False)
    _feed(assembler, [shards[-1], shards[-1]], 5 * MS)
    assert (frame.shards_rx, frame.settled(5 * MS)) == (DATA_SHARDS + 1, False)
    assert frame.settled(DEADLINE_NS) is True
    _feed(assembler, [shards[-2]], DEADLINE_NS)
    assert frame.shards_rx == DATA_SHARDS + 1, "after the deadline nothing counts"


def test_a_damaged_frame_never_comes_out() -> None:
    assembler = ShardAssembler()
    shards = _shards(1)
    shards[2].data = bytes(len(shards[2].data))
    assert _feed(assembler, shards) == []
    assert assembler.poll(DEADLINE_NS) == []
    assert _feed(assembler, _shards(2), DEADLINE_NS) == [2]


def test_shards_that_do_not_belong_together_are_not_mixed() -> None:
    assembler = ShardAssembler()
    old = _shards(1, data=bytes(500))
    assert _feed(assembler, old[:6]) == []
    assert _feed(assembler, _shards(1)) == [1]
    assert _feed(assembler, old[6:]) == []


def test_a_restarted_encoder_starts_again_from_one() -> None:
    assembler = ShardAssembler()
    assert _feed(assembler, _shards(500)) == [500]
    assert _feed(assembler, _shards(501)[:3]) == []
    assert _feed(assembler, _shards(1), 10 * MS) == [1]
    assert _feed(assembler, _shards(2), 20 * MS) == [2]


def test_a_restart_after_a_few_frames_is_noticed_too() -> None:
    assembler = ShardAssembler()
    for seq in range(1, 6):
        assert _feed(assembler, _shards(seq)) == [seq]
    assert _feed(assembler, _shards(3, t_sent_ns=33 * MS)) == [], "a copy"
    assert _feed(assembler, _shards(2, t_sent_ns=2000 * MS), 2000 * MS) == [2]
    assert _feed(assembler, _shards(3, t_sent_ns=2066 * MS), 2066 * MS) == [3]


class FakeEncoder:
    codec = "h264"

    def __init__(self) -> None:
        self.bitrate_kbps = 900
        self.forced = 0

    def set_bitrate(self, bitrate_kbps: int) -> None:
        self.bitrate_kbps = bitrate_kbps

    def drain(self) -> list[str]:
        return ["unit"]

    def force_keyframe(self) -> bool:
        self.forced += 1
        return True


@pytest.mark.parametrize(
    ("frame_bytes", "k"),
    [(1, 1), (1196, 1), (1197, 2), (2500, 3), (9500, 8), (38396, 32), (38397, 32), (90000, 32)],
)
def test_a_frame_gets_as_many_data_shards_as_it_would_need_packets(
    frame_bytes: int, k: int
) -> None:
    data = random.Random(frame_bytes).randbytes(frame_bytes)
    shards = split_frame(data, 0.5)
    assert {(s["k"], s["m"]) for s in shards} == {(k, -(-k // 2))}
    assert len(shards) == k + -(-k // 2)
    assert k == MAX_DATA_SHARDS or len(shards[0]["data"]) <= SHARD_BYTES
    arrived = {s["shard_index"]: s["data"] for s in shards[-k:]}
    assert fec.decode(arrived, k, shards[0]["m"], frame_bytes) == data


def test_without_parity_a_split_frame_costs_no_extra_packets() -> None:
    packet_bytes = 1472
    for frame_bytes in range(200, 30000, 700):
        shards = split_frame(bytes(frame_bytes), 0.0)
        assert len(shards) <= -(-frame_bytes // packet_bytes) * 1.25 + 1


def test_the_queue_holds_two_of_the_largest_frames() -> None:
    assert 2 * len(split_frame(bytes(90000), 0.5)) == QUEUE_DEPTH


def test_a_copy_of_a_frame_is_split_like_the_original() -> None:
    protected = ProtectedEncoder(FakeEncoder(), ratio=0.5)
    data = _frame(1)
    first = protected.split(1, data)
    protected.set_ratio(0.0)
    assert protected.split(1, data) == first
    assert protected.split(2, data)[0]["m"] == 0


def test_parity_is_paid_for_out_of_the_video_bitrate() -> None:
    encoder = FakeEncoder()
    protected = ProtectedEncoder(encoder, ratio=0.25)
    # An average frame has 5 data shards and 2 for parity.
    assert (protected.bitrate_kbps, encoder.bitrate_kbps) == (900, 642)
    # One and one: parity can't be less than a whole shard.
    protected.set_bitrate(150)
    assert (protected.bitrate_kbps, encoder.bitrate_kbps) == (150, 75)
    protected.set_bitrate(1)
    assert encoder.bitrate_kbps == 1


def _sent_kbps(data_kbps: int, ratio: float) -> float:
    """What an average frame costs, padding aside, by really splitting it."""
    first = split_frame(bytes(max(1, data_kbps * 1000 // 8 // 15)), ratio)[0]
    return data_kbps * (first["k"] + first["m"]) / first["k"]


@pytest.mark.parametrize("ratio", [0.0, 0.125, 0.25, 0.5])
def test_the_encoder_gets_the_most_that_keeps_the_target(ratio: float) -> None:
    encoder = FakeEncoder()
    protected = ProtectedEncoder(encoder, ratio=ratio)
    for target_kbps in (150, 200, 215, 250, 290, 300, 450, 750, 1300, 2000, 2500):
        protected.set_bitrate(target_kbps)
        fits = [b for b in range(1, target_kbps + 1) if _sent_kbps(b, ratio) <= target_kbps]
        assert encoder.bitrate_kbps == pytest.approx(max(fits), abs=1), target_kbps
        assert _sent_kbps(encoder.bitrate_kbps, ratio) <= target_kbps


@pytest.mark.parametrize("count", [1, 2, 12, 48])
def test_shards_leave_one_at_a_time_and_before_the_next_frame(count: int) -> None:
    sent: list[tuple[int, int]] = []
    now = 0
    pacer = ShardPacer(lambda shard: sent.append((shard, now)))
    pacer.add(list(range(count)), now)
    assert sent == [(0, 0)], "the first one doesn't wait"
    for now in range(0, 66 * MS, MS // 4):  # noqa: B007
        pacer.send_due(now)
    assert pacer.idle
    assert [shard for shard, _ in sent] == list(range(count))
    # At least half the spacing, also when the timer was late before.
    gaps = [after - before for (_, before), (_, after) in pairwise(sent)]
    assert all(gap >= min(4 * MS, 45 * MS // count) // 2 for gap in gaps)


@pytest.mark.parametrize("count", range(1, QUEUE_DEPTH // 2 + 1))
def test_a_coarse_timer_delays_the_last_shard_by_no_more_than_3_ms(count: int) -> None:
    pacer = ShardPacer(lambda _: None)
    pacer.add(list(range(count)), 0)
    now = 0
    while not pacer.idle:
        now += MS
        pacer.send_due(now)
    assert now <= 48 * MS


def test_a_late_timer_does_not_send_shards_together() -> None:
    sent: list[int] = []
    pacer = ShardPacer(sent.append)
    pacer.add([1, 2, 3], 0)
    pacer.send_due(40 * MS)
    assert sent == [1, 2]
    pacer.send_due(41 * MS)
    assert sent == [1, 2], "the spacing counts from the late one"
    pacer.add([4], 44 * MS)
    assert sent == [1, 2, 3], "a new frame waits behind the last one"


def test_the_spacing_is_whole_again_after_a_break() -> None:
    sent: list[int] = []
    pacer = ShardPacer(sent.append)
    pacer.add([1], 0)
    pacer.add([2, 3], 1000 * MS)
    pacer.send_due(1003 * MS)
    assert sent == [1, 2]
    pacer.send_due(1004 * MS)
    assert sent == [1, 2, 3]


def test_a_protected_encoder_still_acts_like_one() -> None:
    encoder = FakeEncoder()
    protected = ProtectedEncoder(encoder)
    assert protected.codec == "h264"
    assert protected.drain() == ["unit"]
    assert protected.force_keyframe() is True
    assert encoder.forced == 1


@pytest.mark.parametrize(
    ("loss_pct", "eighths"),
    [(0.0, 0), (0.1, 1), (6.25, 1), (6.3, 2), (12.5, 2), (18.7, 3), (19.0, 4), (25.0, 4)]
    + [(25.1, 4), (60.0, 4), (100.0, 4)],
)
def test_parity_is_twice_the_loss_and_at_most_half_the_data(loss_pct: float, eighths: int) -> None:
    assert ratio_for_loss(loss_pct) == eighths / 8


def _measured(protected: ProtectedEncoder, loss_pct: float = 100 * INITIAL_RATIO / 2):
    """Parity after the first reports, which are ignored, and at time 0."""
    parity = AdaptiveParity(protected)
    parity.on_loss(loss_pct, -FIRST_REPORTS_NS)
    return parity


def _changes(protected: ProtectedEncoder, parity: AdaptiveParity, losses) -> list[int]:
    """When the parity changed, with two measurements a second."""
    changes = []
    for step, loss_pct in enumerate(losses):
        before = protected.ratio
        parity.on_loss(loss_pct, step * 500 * MS)
        if protected.ratio != before:
            changes.append(step * 500 * MS)
    return changes


def test_parity_rises_at_most_once_a_second() -> None:
    protected = ProtectedEncoder(FakeEncoder(), ratio=0.0)
    parity = _measured(protected, 0.0)
    changes = _changes(protected, parity, [0.0, 5.0, 10.0, 15.0, 25.0, 25.0, 25.0, 25.0])
    assert changes == [500 * MS, 1500 * MS, 2500 * MS][: len(changes)]
    assert protected.ratio == 0.5


def test_parity_falls_only_after_ten_quiet_seconds_and_to_the_most_needed_since() -> None:
    protected = ProtectedEncoder(FakeEncoder(), ratio=0.5)
    parity = _measured(protected, 25.0)
    losses = [25.0] + [0.0] * 10 + [6.0] + [0.0] * 8
    assert _changes(protected, parity, losses) == []
    parity.on_loss(0.0, 10_500 * MS)
    assert protected.ratio == 0.125


def test_single_lost_probes_do_not_make_the_parity_jump() -> None:
    """At 1 % loss each way one probe of about 30 is missing now and then."""
    rng = random.Random(1)
    lost = [rng.random() < 0.02 for _ in range(6000 + 30)]  # ten a second
    losses = [100 * sum(lost[i : i + 30]) / 30 for i in range(0, 6000, 5)]
    protected = ProtectedEncoder(FakeEncoder(), ratio=0.125)
    changes = _changes(protected, _measured(protected, 5.0), losses)
    print(f"{len(changes)} changes in ten minutes")
    assert len(changes) <= 40


def test_a_held_back_change_uses_the_newest_measurement() -> None:
    protected = ProtectedEncoder(FakeEncoder())
    parity = _measured(protected)
    parity.on_loss(15.0, 0)
    parity.on_loss(25.0, 400 * MS)
    parity.on_loss(18.0, 900 * MS)
    assert protected.ratio == 0.375
    parity.on_loss(25.0, 1000 * MS)
    assert protected.ratio == 0.5


def test_parity_stays_as_it_is_until_something_is_measured() -> None:
    protected = ProtectedEncoder(FakeEncoder())
    parity = _measured(protected)
    for nonsense in (float("nan"), -1.0, float("inf")):
        parity.on_loss(nonsense, 0)
    assert protected.ratio == INITIAL_RATIO


def test_the_first_reports_are_not_taken_for_a_link_without_loss() -> None:
    protected = ProtectedEncoder(FakeEncoder())
    parity = AdaptiveParity(protected)
    # The monitor says 0 until its first probes are old enough to be missed.
    for t_ns in range(0, FIRST_REPORTS_NS, 500 * MS):
        parity.on_loss(0.0, t_ns)
        assert protected.ratio == INITIAL_RATIO
    parity.on_loss(0.0, FIRST_REPORTS_NS)
    assert protected.ratio == 0.0


def test_the_encoder_gets_what_the_parity_leaves() -> None:
    encoder = FakeEncoder()
    protected = ProtectedEncoder(encoder, ratio=0.0)
    assert encoder.bitrate_kbps == 900
    protected.set_ratio(0.5)
    assert (protected.bitrate_kbps, encoder.bitrate_kbps) == (900, 575)


def test_only_error_correction_needs_the_library(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setitem(sys.modules, "reed_solomon_leopard", None)
    shards = {s["shard_index"]: s["data"] for s in split_frame(b"frame", 0.0)}
    assert fec.decode(shards, len(shards), 0, 5) == b"frame"
    with pytest.raises(ImportError):
        split_frame(b"frame", 0.5)


def _note(loss: ShardLoss, seq: int, lost: set[int] = frozenset(), t_ns: int | None = None) -> None:
    t_ns = seq * 66 * MS if t_ns is None else t_ns
    for shard in _shards(seq, t_sent_ns=t_ns):
        if shard.shard_index not in lost:
            loss.note(shard, t_ns)


def test_packet_loss_counts_shards_that_parity_made_up_for() -> None:
    loss = ShardLoss()
    for seq in range(1, 11):
        _note(loss, seq, lost={0, 9} if seq % 2 else set())
    assert loss.percent(10 * 66 * MS + DEADLINE_NS) == pytest.approx(10.0)


def test_packet_loss_is_unknown_until_a_frame_is_through() -> None:
    loss = ShardLoss()
    assert math.isnan(loss.percent(0))
    _note(loss, 1, lost={0, 1, 2}, t_ns=0)
    assert math.isnan(loss.percent(DEADLINE_NS - 1)), "the rest may still be on the way"
    assert loss.percent(DEADLINE_NS) == pytest.approx(30.0)


def test_shards_still_on_the_way_are_not_lost() -> None:
    loss = ShardLoss()
    _note(loss, 1)
    _note(loss, 2, lost=set(range(4, 10)))
    assert loss.percent(2 * 66 * MS) == 0.0
    _note(loss, 3)
    assert loss.percent(3 * 66 * MS) == 0.0, "nor is frame 2 taken for one that never came"


def test_frames_of_which_nothing_arrived_count_with_their_shards() -> None:
    loss = ShardLoss()
    for seq in (1, 2, 5):
        _note(loss, seq)
    assert loss.percent(5 * 66 * MS) == pytest.approx(40.0)


def test_a_copy_does_not_hide_what_the_original_lost() -> None:
    loss = ShardLoss()
    _note(loss, 1, lost={0, 1}, t_ns=0)
    _note(loss, 1, t_ns=33 * MS)
    assert loss.percent(33 * MS + DEADLINE_NS) == pytest.approx(10.0)


def test_a_repeated_or_impossible_shard_does_not_count() -> None:
    loss = ShardLoss()
    shards = _shards(1)
    for shard in [*shards[:5], *shards[:5]]:
        loss.note(shard, 0)
    shards[9].shard_index = 10
    loss.note(shards[9], 0)
    assert loss.percent(DEADLINE_NS) == pytest.approx(50.0)


def test_packet_loss_covers_the_window_of_the_report() -> None:
    loss = ShardLoss()
    _note(loss, 1, lost={0, 1, 2, 3, 4}, t_ns=0)
    _note(loss, 2, t_ns=1000 * MS)
    assert loss.percent(2000 * MS) == pytest.approx(25.0)
    assert loss.percent(2000 * MS + 1) == 0.0


def test_silence_is_total_loss_unless_the_stream_is_paused() -> None:
    loss = ShardLoss()
    _note(loss, 1, t_ns=0)
    assert loss.percent(2001 * MS) == 100.0
    assert math.isnan(loss.percent(2001 * MS, paused=True))


def test_whole_frames_make_packet_loss_unknown() -> None:
    loss = ShardLoss()
    _note(loss, 1, t_ns=0)
    loss.clear()
    assert math.isnan(loss.percent(2001 * MS))


def test_a_restarted_encoder_is_not_a_gap() -> None:
    loss = ShardLoss()
    _note(loss, 500, t_ns=0)
    _note(loss, 1, t_ns=700 * MS)
    _note(loss, 2, t_ns=766 * MS)
    assert loss.percent(766 * MS) == 0.0


def test_the_encoder_side_has_no_ground_truth() -> None:
    """Parity may follow what the link monitor measured, never the emulator."""
    for key in os.environ:
        assert not key.startswith("RL_COND_"), f"ground truth env {key}"
        assert "NETEM" not in key.upper(), f"ground truth env {key}"
    package = Path(__file__).resolve().parents[1] / "rover_video"
    sources = sorted(package.rglob("*.py"))
    assert sources
    for path in sources:
        text = path.read_text(encoding="utf-8")
        for token in ("RL_COND", "NETEM", "condition.json"):
            assert token not in text, f"{path.name} mentions {token}"
