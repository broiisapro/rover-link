"""Frames rebuilt from shards: order, deadline, copies and strays."""

from __future__ import annotations

import random
from types import SimpleNamespace

import pytest
from rover_video.shards import (
    DATA_SHARDS,
    DEADLINE_NS,
    ProtectedEncoder,
    ShardAssembler,
    split_frame,
)

M = 2
MS = 1_000_000


def _frame(seq: int) -> bytes:
    return random.Random(seq).randbytes(1000 + seq)


def _shards(seq: int, data: bytes | None = None, m: int = M) -> list[SimpleNamespace]:
    data = _frame(seq) if data is None else data
    return [
        SimpleNamespace(frame_seq=seq, codec="h264", **fields) for fields in split_frame(data, m)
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


def test_parity_is_paid_for_out_of_the_video_bitrate() -> None:
    encoder = FakeEncoder()
    protected = ProtectedEncoder(encoder, m=2)
    assert (protected.bitrate_kbps, encoder.bitrate_kbps) == (900, 720)
    protected.set_bitrate(300)
    assert (protected.bitrate_kbps, encoder.bitrate_kbps) == (300, 240)
    protected.set_bitrate(1)
    assert encoder.bitrate_kbps == 1


def test_a_protected_encoder_still_acts_like_one() -> None:
    encoder = FakeEncoder()
    protected = ProtectedEncoder(encoder, m=2)
    assert protected.codec == "h264"
    assert protected.drain() == ["unit"]
    assert protected.force_keyframe() is True
    assert encoder.forced == 1
