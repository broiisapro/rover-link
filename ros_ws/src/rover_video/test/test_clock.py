"""A clock that is set back must not stop anything for the time it lost."""

from __future__ import annotations

from types import SimpleNamespace

import pytest
from rover_video.clock import elapsed, was_set_back
from rover_video.duplicate import DuplicateCopy, FrameDuplicator
from rover_video.keyframe import ForceKeyframeLimiter, KeyframeRequester
from rover_video.receiver import ReceiverStats
from rover_video.sender import ByteRateLimit
from rover_video.shards import (
    AdaptiveParity,
    ProtectedEncoder,
    ShardAssembler,
    ShardLoss,
    ShardPacer,
    split_frame,
)
from rover_video.stall import StallTracker

MS = 1_000_000
S = 1000 * MS
T0 = 1000 * S
BACK = T0 - 60 * S
FRAME_NS = S // 15


def _shards(seq: int, t_sent_ns: int, ratio: float = 0.25) -> list[SimpleNamespace]:
    shards = split_frame(bytes([seq % 256]) * 3000, ratio)
    return [SimpleNamespace(frame_seq=seq, codec="h264", t_sent_ns=t_sent_ns, **s) for s in shards]


def test_elapsed() -> None:
    assert not elapsed(T0 + 9, T0, 10)
    assert elapsed(T0 + 10, T0, 10)
    assert elapsed(BACK, T0, 10)
    assert not elapsed(T0 - 9, T0, 10), "a tiny step back only waits a little longer"
    assert was_set_back(BACK, T0)
    assert not was_set_back(T0 - MS, T0)
    assert not was_set_back(T0 + 60 * S, T0)


def test_requested_keyframes_go_on() -> None:
    limiter = ForceKeyframeLimiter()
    assert limiter.allow(T0)
    assert limiter.allow(BACK)
    assert not limiter.allow(BACK + 100 * MS)

    requester = KeyframeRequester()
    requester.on_frame(1, True, T0)
    assert requester.on_frame(3, False, T0) is not None
    assert requester.poll(BACK) is not None
    assert requester.poll(BACK + 100 * MS) is None


def test_thumbnails_and_second_copies_go_on() -> None:
    limit = ByteRateLimit(8)
    assert limit.allow(1000, T0)
    assert not limit.allow(1000, T0 + 1)
    assert limit.allow(1000, BACK)
    assert not limit.allow(1000, BACK + 1)

    duplicator = FrameDuplicator(300)
    duplicator.schedule(DuplicateCopy(None, 1, "h264", 200), T0)
    assert len(duplicator.due(BACK)) == 1


def test_shards_are_still_sent() -> None:
    sent: list[int] = []
    pacer = ShardPacer(sent.append)
    pacer.add([1, 2, 3], T0)
    for step in range(12):
        pacer.send_due(BACK + step * MS)
    assert sent == [1, 2, 3]


def test_parity_still_follows_the_loss() -> None:
    encoder = SimpleNamespace(bitrate_kbps=900, set_bitrate=lambda _: None)
    protected = ProtectedEncoder(encoder)
    parity = AdaptiveParity(protected)
    parity.on_loss(5.0, T0 - 10 * S)
    parity.on_loss(5.0, T0)
    parity.on_loss(25.0, BACK)
    assert protected.ratio == 0.5


def test_frames_still_come_out_and_loss_is_still_counted() -> None:
    assembler, loss = ShardAssembler(), ShardLoss()
    unfinished = _shards(1, T0)[0]
    assembler.on_shard(unfinished, T0)
    loss.note(unfinished, T0)
    out = []
    for seq in range(2, 152):
        t_ns = BACK + seq * FRAME_NS
        for shard in _shards(seq, t_ns):
            out += [frame.frame_seq for frame in assembler.on_shard(shard, t_ns)]
            loss.note(shard, t_ns)
    assert out == list(range(2, 152))
    assert loss.percent(BACK + 152 * FRAME_NS) == 0.0


@pytest.mark.parametrize("whole", [True, False])
def test_the_receive_rate_stays_right(whole: bool) -> None:
    stats = ReceiverStats()
    seq = 0
    for start in (T0, BACK):
        for index in range(150):
            seq += 1
            t_ns = start + index * FRAME_NS
            if not whole:
                stats.note_bytes(t_ns, 5000)
            stats.note_frame(seq, t_ns, 5000 if whole else 0)
    report = stats.report(t_ns + MS)
    assert report.video_rx_kbps == pytest.approx(600, rel=0.05)
    assert report.frame_loss_pct == 0.0
    assert report.max_gap_ms < 100


def test_a_stall_is_still_seen() -> None:
    tracker = StallTracker()
    for index in range(30):
        tracker.add_frame(T0 + index * FRAME_NS, True)
    # Nothing that could be shown arrives any more.
    assert not tracker.stats(BACK).stall_active
    assert tracker.stats(BACK + S).stall_active
    for index in range(30):
        tracker.add_frame(BACK + S + index * FRAME_NS, True)
    assert not tracker.stats(BACK + S + 30 * FRAME_NS).stall_active
