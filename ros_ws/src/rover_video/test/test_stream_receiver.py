"""The receive path on recorded frames, with a stand-in decoder.

The stand-in returns a picture for every access unit it is given, which is the
worst case for honest counting: a decoder that conceals a missing reference
reports success, so only the frame numbers and the data can expose it.
"""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest
from recorded import CODECS, load, load_intra_refresh
from rover_video import fec
from rover_video.shards import DEADLINE_NS
from rover_video.stream_receiver import (
    PAUSE_WINDOW_NS,
    PENDING_TIMEOUT_NS,
    THUMBNAIL_TIMEOUT_NS,
    StreamReceiver,
    is_paused,
    newest_picture,
)

T_NS = 1_000_000_000 // 15
START_NS = 1_700_000_000_000_000_000


class ConcealingDecoder:
    """Decodes everything cleanly unless told to skip or complain."""

    def __init__(self, codec: str) -> None:
        self.codec = codec
        self.pushed: list[bytes] = []
        self.skip: set[int] = set()
        self.message_count = 0
        self.stopped = False
        self.failed = False
        self.push_fails = False
        self._ready: list[SimpleNamespace] = []

    def push(self, data: bytes, pts_index: int, keyframe: bool) -> None:
        if self.push_fails:
            raise RuntimeError("push failed")
        self.pushed.append(data)
        if pts_index in self.skip:
            return
        self._ready.append(
            SimpleNamespace(
                pts_index=pts_index,
                t_decoded_ns=START_NS + pts_index,
                message_count=self.message_count,
            )
        )

    def drain(self) -> list[SimpleNamespace]:
        ready, self._ready = self._ready, []
        return ready

    def stop(self) -> None:
        self.stopped = True


class Harness:
    def __init__(
        self,
        stream: str = "full",
        records: list[dict] | None = None,
        pending_timeout_ns: int = PENDING_TIMEOUT_NS,
    ) -> None:
        self.decoders: list[ConcealingDecoder] = []
        self.records: list[dict] = [] if records is None else records
        self.requests: list = []
        self.warnings: list[str] = []
        self.receiver = StreamReceiver(
            make_decoder=self._make_decoder,
            write_record=self.records.append,
            send_request=self.requests.append if stream == "full" else None,
            log_info=lambda _: None,
            log_warning=self.warnings.append,
            stream=stream,
            pending_timeout_ns=pending_timeout_ns,
        )

    def _make_decoder(self, codec: str) -> ConcealingDecoder:
        self.decoders.append(ConcealingDecoder(codec))
        return self.decoders[-1]

    def receive(
        self, seq: int, data: bytes, codec: str, claimed_keyframe: bool, t_ns: int | None = None
    ) -> None:
        if t_ns is None:
            t_ns = START_NS + seq * T_NS
        msg = SimpleNamespace(
            frame_seq=seq, codec=codec, data=data, keyframe=claimed_keyframe, t_sent_ns=t_ns
        )
        self.receiver.on_frame(msg, t_ns)
        self.receiver.drain(t_ns)

    def displayable(self) -> dict[int, bool]:
        return {record["frame_seq"]: record["displayable"] for record in self.records}


@pytest.mark.parametrize("codec", CODECS)
def test_one_lost_frame_costs_one_interval_when_every_frame_is_a_keyframe(codec: str) -> None:
    """The sender's flag says "no keyframe" throughout; the data decides."""
    harness = Harness()
    for seq, frame in enumerate(load(codec, 1), start=1):
        if seq != 4:
            harness.receive(seq, frame.data, codec, claimed_keyframe=False)

    assert harness.displayable() == {seq: True for seq in (1, 2, 3, 5, 6, 7, 8, 9)}
    assert all(record["keyframe"] for record in harness.records)
    times = [record["t_recv_ns"] for record in harness.records if record["displayable"]]
    gaps = [after - before for before, after in zip(times, times[1:], strict=False)]
    assert max(gaps) == 2 * T_NS
    assert harness.receiver.stall_stats(START_NS + 9 * T_NS).stall_pct_10s == 0.0
    assert [request.reason for request in harness.requests] == ["startup"]


@pytest.mark.parametrize("codec", CODECS)
def test_a_wrong_keyframe_flag_cannot_make_concealed_frames_displayable(codec: str) -> None:
    """At interval 3 the frames after a loss wait for a real keyframe."""
    harness = Harness()
    for seq, frame in enumerate(load(codec, 3), start=1):
        if seq != 4:  # the keyframe itself is lost
            harness.receive(seq, frame.data, codec, claimed_keyframe=True)

    assert harness.displayable() == {
        1: True,
        2: True,
        3: True,
        5: False,
        6: False,
        7: True,
        8: True,
        9: True,
    }
    assert [record["keyframe"] for record in harness.records] == [
        True,
        False,
        False,
        False,
        False,
        True,
        False,
        False,
    ]
    assert [request.reason for request in harness.requests] == ["startup", "gap"]


def test_a_second_copy_counts_as_bytes_but_is_not_decoded_again() -> None:
    harness = Harness()
    frames = load("h264", 1)
    harness.receive(1, frames[0].data, "h264", True)
    harness.receive(1, frames[0].data, "h264", True)
    harness.receive(2, frames[1].data, "h264", True)
    assert [record["frame_seq"] for record in harness.records] == [1, 2]
    assert len(harness.decoders[0].pushed) == 2
    report = harness.receiver.report(START_NS + 3 * T_NS)
    sent = 2 * len(frames[0].data) + len(frames[1].data)
    assert report.video_rx_kbps == pytest.approx(sent * 8 / 1000 / report.window_s)


def test_a_frame_that_never_decodes_is_reported_as_failed() -> None:
    harness = Harness()
    frames = load("h264", 1)
    harness.receive(1, frames[0].data, "h264", True)
    harness.decoders[0].skip = {1, 2}
    harness.receive(2, frames[1].data, "h264", True)
    assert harness.displayable() == {1: True}, "still waiting for the decoder"
    harness.receive(3, frames[2].data, "h264", True)
    harness.receiver.drain(START_NS + 3 * T_NS + PENDING_TIMEOUT_NS + 1)
    assert harness.displayable() == {1: True, 2: False, 3: False}
    assert all(record["t_decoded_ns"] is None for record in harness.records[1:])


def test_a_decoder_warning_makes_the_frame_not_displayable() -> None:
    harness = Harness()
    frames = load("h264", 1)
    harness.receive(1, frames[0].data, "h264", True)
    picture = harness.receiver.latest_picture
    harness.decoders[0].message_count = 1
    harness.receive(2, frames[1].data, "h264", True)
    harness.receive(3, frames[2].data, "h264", True)
    assert harness.displayable() == {1: True, 2: False, 3: True}
    assert picture.pts_index == 0
    assert harness.receiver.latest_picture.pts_index == 2


def test_a_codec_change_rebuilds_the_decoder_and_starts_a_clean_count() -> None:
    harness = Harness()
    harness.receive(1, load("h264", 1)[0].data, "h264", True)
    harness.decoders[0].message_count = 3
    harness.receive(2, load("h264", 1)[1].data, "h264", True)
    harness.receive(3, load("h265", 1)[0].data, "h265", True)
    assert harness.decoders[0].stopped
    assert [decoder.codec for decoder in harness.decoders] == ["h264", "h265"]
    assert harness.displayable() == {1: True, 2: False, 3: True}


def _two_streams() -> tuple[Harness, Harness, list[dict]]:
    records: list[dict] = []
    return Harness("full", records), Harness("thumbnail", records), records


def test_a_loss_on_one_stream_does_not_touch_the_other() -> None:
    full, thumbnails, records = _two_streams()
    frames = load("h264", 3)
    full.receive(1, frames[0].data, "h264", True)
    full.receive(3, frames[2].data, "h264", False)  # 2 was lost
    # Thumbnail 1 would end the suppression if the state were shared, and its
    # number would be dropped as an old copy.
    thumbnails.receive(1, frames[0].data, "h264", True)
    full.receive(5, frames[4].data, "h264", False)
    thumbnails.receive(2, frames[3].data, "h264", True)
    assert [(r["stream"], r["frame_seq"], r["displayable"]) for r in records] == [
        ("full", 1, True),
        ("full", 3, False),
        ("thumbnail", 1, True),
        ("full", 5, False),
        ("thumbnail", 2, True),
    ]
    assert len(full.requests) == 3, "startup and one per gap"
    assert thumbnails.requests == []


def test_no_frame_is_counted_twice_across_streams() -> None:
    full, thumbnails, records = _two_streams()
    frames = load("h264", 1)
    for seq in range(1, 6):
        for harness in (full, thumbnails):
            harness.receive(seq, frames[seq - 1].data, "h264", True)
            harness.receive(seq, frames[seq - 1].data, "h264", True)
    counted = [(record["stream"], record["frame_seq"]) for record in records]
    assert len(counted) == len(set(counted)) == 10
    end = START_NS + 6 * T_NS
    # Only full frames are in the full stream's rate: five in five intervals.
    assert full.receiver.stall_stats(end).fps_displayable == pytest.approx(15.0, rel=1e-3)


def test_thumbnails_do_not_hide_a_stall_of_the_full_stream() -> None:
    full, thumbnails, _ = _two_streams()
    frame = load("h264", 1)[0].data
    full.receive(1, frame, "h264", True)
    for seq in range(2, 30):
        thumbnails.receive(seq, frame, "h264", True)
    stats = full.receiver.stall_stats(START_NS + 30 * T_NS)
    assert stats.stall_active is True
    assert stats.stall_pct_10s > 90.0


def test_the_dashboard_picture_follows_the_live_stream() -> None:
    full, thumbnails, _ = _two_streams()
    assert newest_picture(full.receiver, thumbnails.receiver) is None
    full.receiver.latest_picture = SimpleNamespace(t_decoded_ns=10)
    assert newest_picture(full.receiver, thumbnails.receiver).t_decoded_ns == 10
    thumbnails.receiver.latest_picture = SimpleNamespace(t_decoded_ns=20)
    assert newest_picture(full.receiver, thumbnails.receiver).t_decoded_ns == 20
    full.receiver.latest_picture = SimpleNamespace(t_decoded_ns=30)
    assert newest_picture(full.receiver, thumbnails.receiver).t_decoded_ns == 30


def test_an_encoder_restart_is_a_new_stream_not_a_run_of_old_copies() -> None:
    harness = Harness()
    frames = load("h264", 3)
    harness.receive(500, frames[0].data, "h264", True)
    harness.receive(501, frames[1].data, "h264", False)

    # The restarted encoder counts from 1 again. Its first frame was lost, so
    # nothing may be shown until its next keyframe.
    t_ns = START_NS + 502 * T_NS
    for seq, frame in ((2, frames[1]), (3, frames[2]), (4, frames[3]), (5, frames[4])):
        harness.receive(seq, frame.data, "h264", False, t_ns + seq * T_NS)

    assert harness.displayable() == {500: True, 501: True, 2: False, 3: False, 4: True, 5: True}
    assert [request.reason for request in harness.requests] == ["startup", "startup"]
    assert harness.receiver.report(t_ns + 6 * T_NS).frame_loss_pct == 0.0


def test_a_late_old_frame_is_not_taken_for_a_restart() -> None:
    harness = Harness()
    frames = load("h264", 1)
    harness.receive(40, frames[0].data, "h264", True)
    harness.receive(10, frames[1].data, "h264", True)
    harness.receive(41, frames[2].data, "h264", True)
    assert harness.displayable() == {40: True, 41: True}


def test_a_restart_soon_after_the_start_is_noticed_too() -> None:
    """The new numbers are only a few lower, or even the same."""
    frames = load("h264", 3)
    for last_seq, first_seq in ((6, 2), (3, 3)):
        harness = Harness()
        for seq in range(1, last_seq + 1):
            harness.receive(seq, frames[seq - 1].data, "h264", False)
        harness.records.clear()
        t_ns = START_NS + last_seq * T_NS + 1_000_000_000
        for seq in range(first_seq, 7):
            harness.receive(seq, frames[seq - 1].data, "h264", False, t_ns + seq * T_NS)
        # Keyframes are 1, 4 and 7. Nothing before one may be shown.
        assert harness.displayable() == {seq: seq >= 4 for seq in range(first_seq, 7)}
        assert [request.reason for request in harness.requests] == ["startup", "startup"]


def test_frames_still_in_the_decoder_at_a_restart_have_failed() -> None:
    harness = Harness()
    frames = load("h264", 1)
    harness.receive(1, frames[0].data, "h264", True)
    harness.decoders[0].skip = {1}
    harness.receive(2, frames[1].data, "h264", True)
    t_ns = START_NS + 1_000_000_000
    harness.receive(1, frames[2].data, "h264", True, t_ns)
    harness.receive(2, frames[3].data, "h264", True, t_ns + T_NS)
    outcome = [(r["frame_seq"], r["decode_ok"], r["displayable"]) for r in harness.records]
    assert outcome == [(1, True, True), (2, False, False), (1, True, True), (2, True, True)]


def test_a_paused_stream_is_neither_lost_nor_asked_for_keyframes() -> None:
    full, thumbnails, _ = _two_streams()
    frames = load("h264", 3)
    full.receive(1, frames[0].data, "h264", True)
    full.receive(3, frames[2].data, "h264", False)  # 2 was lost, so a keyframe is due
    asked = len(full.requests)

    def tick(t_ns: int) -> float:
        paused = is_paused(full.receiver, thumbnails.receiver, t_ns)
        full.receiver.poll_keyframe_request(t_ns, paused)
        return full.receiver.report(t_ns, paused).frame_loss_pct

    paused_ns = START_NS + 1_000_000_000
    for index in range(1, 20):
        t_ns = paused_ns + index * 500_000_000
        thumbnails.receive(index, frames[0].data, "h264", True, t_ns)
        tick(t_ns)
    assert len(full.requests) == asked
    assert tick(t_ns) == 0.0

    # Nothing at all arrives any more: that is a lost link, not a pause.
    assert tick(t_ns + PAUSE_WINDOW_NS + 1) == 100.0
    assert len(full.requests) == asked + 1

    # The full stream is back; it still waits for its keyframe.
    full.receive(5, frames[4].data, "h264", False, t_ns + 3_000_000_000)
    assert not is_paused(full.receiver, thumbnails.receiver, t_ns + 3_000_000_000)

    # Also when the last thumbnail is only a moment old.
    thumbnails.receive(20, frames[0].data, "h264", True, t_ns + 3_100_000_000)
    assert is_paused(full.receiver, thumbnails.receiver, t_ns + 3_200_000_000)
    full.receive(6, frames[5].data, "h264", False, t_ns + 3_200_000_000)
    assert not is_paused(full.receiver, thumbnails.receiver, t_ns + 3_200_000_000)
    # And when the clock is set back, whichever stream was last before.
    back_ns = t_ns - 60_000_000_000
    full.receive(7, frames[6].data, "h264", False, back_ns)
    assert not is_paused(full.receiver, thumbnails.receiver, back_ns)


def test_thumbnails_survive_a_decoder_that_holds_one_back() -> None:
    harness = Harness("thumbnail", pending_timeout_ns=THUMBNAIL_TIMEOUT_NS)
    frame = load("h264", 1)[0].data
    held: list[SimpleNamespace] = []
    for seq in range(1, 11):
        t_ns = START_NS + seq * 1_100_000_000
        msg = SimpleNamespace(frame_seq=seq, codec="h264", data=frame, t_sent_ns=t_ns)
        harness.receiver.drain(t_ns - 1)  # the node looks 60 times a second
        harness.receiver.on_frame(msg, t_ns)
        # Each picture comes out only when the next one goes in.
        newest = harness.decoders[0].drain()
        harness.decoders[0]._ready = held
        harness.receiver.drain(t_ns)
        held = newest
    shown = [record["frame_seq"] for record in harness.records if record["displayable"]]
    assert shown == list(range(1, 10)), "all but the one the decoder still has"


def test_an_incomplete_frame_is_given_up_without_a_new_shard() -> None:
    """Only the timer notices that a deadline passed when nothing else arrives."""
    harness = Harness()
    frames = load("h264", 1)
    _send_as_shards(harness, 1, frames[0].data, lost={0, 1, 2})
    _send_as_shards(harness, 2, frames[1].data)
    assert harness.decoders == []
    harness.receiver.drain(START_NS + T_NS + DEADLINE_NS)
    assert harness.decoders[0].pushed == [frames[1].data]


def _shown_after_losing(*lost: int, first: int = 0) -> list[int]:
    """Play the intra-refresh recording; number the frames like it does, from 0.

    Its cycles start at 10, 20 and 30 and each one completes nine frames later.
    """
    harness = Harness()
    for index, frame in enumerate(load_intra_refresh()):
        if index >= first and index not in lost:
            harness.receive(index, frame.data, "h264", claimed_keyframe=frame.keyframe)
    assert [r["frame_seq"] for r in harness.records if r["keyframe"]] == ([0] if first == 0 else [])
    assert set(harness.records[0]) == {
        "frame_seq",
        "t_recv_ns",
        "t_decoded_ns",
        "decode_ok",
        "displayable",
        "keyframe",
        "stream",
    }
    return [seq for seq, shown in harness.displayable().items() if shown]


def test_intra_refresh_shows_nothing_until_a_whole_cycle_after_a_loss() -> None:
    assert _shown_after_losing() == list(range(35))
    assert _shown_after_losing(4) == [*range(4), *range(19, 35)]


def test_intra_refresh_ignores_the_cycle_that_was_running_at_the_loss() -> None:
    assert _shown_after_losing(12) == [*range(12), *range(29, 35)]
    assert _shown_after_losing(10) == [*range(10), *range(29, 35)], "the start itself was lost"


def test_intra_refresh_starts_over_at_a_second_loss() -> None:
    assert _shown_after_losing(4, 15) == [*range(4), *range(29, 35)]
    assert _shown_after_losing(4, 19) == [*range(4), *range(29, 35)], "the last frame of the cycle"


def test_intra_refresh_joined_late_waits_for_a_whole_cycle() -> None:
    assert _shown_after_losing(first=3) == list(range(19, 35))


def test_requests_repeat_until_a_cycle_starts_and_then_stop() -> None:
    harness = Harness()
    asked: list[tuple[int, str]] = []
    for index, frame in enumerate(load_intra_refresh()):
        if index in (4, 15):
            continue
        before = len(harness.requests)
        harness.receive(index, frame.data, "h264", frame.keyframe)
        harness.receiver.poll_keyframe_request(START_NS + index * T_NS)
        asked += [(index, request.reason) for request in harness.requests[before:]]
    # A repeat is due after 150 ms, so with every third frame. The cycles that
    # start at 10 and 20 end the asking, although the one from 10 is cut short.
    assert asked == [(0, "startup"), (5, "gap"), (8, "retry"), (16, "gap"), (19, "retry")]


def _send_as_shards(
    harness: Harness, seq: int, data: bytes, lost: set[int] = frozenset(), m: int = 2
) -> int:
    """Send one frame as shards; return the bytes that arrived."""
    t_ns = START_NS + seq * T_NS
    received = 0
    for index, shard in enumerate(fec.encode(data, 8, m)):
        if index not in lost:
            received += len(shard)
            msg = SimpleNamespace(
                frame_seq=seq,
                codec="h264",
                t_sent_ns=t_ns,
                shard_index=index,
                k=8,
                m=m,
                frame_bytes=len(data),
                data=shard,
            )
            harness.receiver.on_shard(msg, t_ns)
    harness.receiver.drain(t_ns)
    return received


def test_frames_sent_as_shards_are_decoded_exactly_as_sent() -> None:
    harness = Harness()
    frames = load("h264", 3)
    losses = [set(), {0}, {3, 9}, {8, 9}, {6, 7}]
    for seq, lost in enumerate(losses, start=1):
        _send_as_shards(harness, seq, frames[seq - 1].data, lost)
    harness.receiver.drain(START_NS + 5 * T_NS + DEADLINE_NS)

    assert harness.decoders[0].pushed == [frame.data for frame in frames[:5]]
    assert harness.displayable() == dict.fromkeys(range(1, 6), True)
    assert [record["shards_rx"] for record in harness.records] == [10, 9, 8, 8, 8]
    assert {(record["fec_k"], record["fec_m"]) for record in harness.records} == {(8, 2)}
    now_ns = START_NS + 5 * T_NS + DEADLINE_NS
    assert harness.receiver.report(now_ns).frame_loss_pct == 0.0
    # 7 of 50 shards were lost, and the report says so although all came back.
    assert harness.receiver.packet_loss_pct(now_ns) == pytest.approx(14.0)


def test_packet_loss_is_unknown_with_whole_frames() -> None:
    harness = Harness()
    frames = load("h264", 1)
    harness.receive(1, frames[0].data, "h264", claimed_keyframe=True)
    assert math.isnan(harness.receiver.packet_loss_pct(START_NS + 2 * T_NS))
    # An encoder that starts again without error correction.
    _send_as_shards(harness, 2, frames[1].data)
    assert harness.receiver.packet_loss_pct(START_NS + 3 * T_NS) == 0.0
    harness.receive(1, frames[0].data, "h264", True, START_NS + 20 * T_NS)
    assert math.isnan(harness.receiver.packet_loss_pct(START_NS + 60 * T_NS))


def test_a_frame_that_cannot_be_rebuilt_is_a_lost_frame() -> None:
    """Whatever came after it stays hidden until the next keyframe."""
    harness = Harness()
    frames = load("h264", 3)
    for seq in range(1, 9):
        _send_as_shards(harness, seq, frames[seq - 1].data, {0, 1, 2} if seq == 5 else set())
    assert len(harness.decoders[0].pushed) == 7, "no part of frame 5 is decoded"
    assert harness.displayable() == {
        1: True,
        2: True,
        3: True,
        4: True,
        6: False,
        7: True,
        8: True,
    }
    assert [request.reason for request in harness.requests] == ["startup", "gap"]
    assert harness.receiver.report(START_NS + 9 * T_NS).frame_loss_pct == pytest.approx(12.5)


def test_every_received_shard_byte_is_reported() -> None:
    harness = Harness()
    frames = load("h264", 1)
    received = _send_as_shards(harness, 1, frames[0].data)
    received += _send_as_shards(harness, 1, frames[0].data)  # a copy of each
    received += _send_as_shards(harness, 2, frames[1].data, lost={0, 1, 2, 3})  # lost
    report = harness.receiver.report(START_NS + 3 * T_NS)
    assert received > 2 * len(frames[0].data)
    assert report.video_rx_kbps == pytest.approx(received * 8 / 1000 / report.window_s)
    assert report.total_rx_kbps == report.video_rx_kbps
    assert len(harness.decoders[0].pushed) == 1


def test_shards_without_one_whole_frame_are_load_and_loss() -> None:
    harness = Harness()
    received = _send_as_shards(harness, 1, load("h264", 1)[0].data, lost={0, 1, 2})
    report = harness.receiver.report(START_NS + 5 * T_NS)
    assert report.video_rx_kbps == pytest.approx(received * 8 / 1000 / report.window_s)
    assert report.frame_loss_pct == 100.0


def test_a_shard_with_impossible_numbers_is_only_load() -> None:
    """``ros2 topic pub`` with nothing filled in sends one of these."""
    harness = Harness()
    empty = SimpleNamespace(
        frame_seq=0, codec="", t_sent_ns=0, shard_index=0, k=0, m=0, frame_bytes=0, data=b""
    )
    harness.receiver.on_shard(empty, START_NS)
    assert math.isnan(harness.receiver.packet_loss_pct(START_NS + DEADLINE_NS))
    _send_as_shards(harness, 1, load("h264", 1)[0].data)
    harness.receiver.on_shard(empty, START_NS + 2 * T_NS)
    assert harness.receiver.packet_loss_pct(START_NS + 2 * T_NS) == 0.0
    assert harness.receiver.report(START_NS + 2 * T_NS).frame_loss_pct == 0.0


def test_records_wait_for_their_shard_count_but_keep_their_order() -> None:
    harness = Harness()
    frames = load("h264", 1)
    _send_as_shards(harness, 1, frames[0].data, lost={9})
    assert harness.records == [], "shard 9 may still come"
    assert harness.receiver.stall_stats(START_NS + 2 * T_NS).stall_active is False
    harness.receive(2, frames[1].data, "h264", True)
    assert harness.records == []
    harness.receiver.stop()
    assert [record["frame_seq"] for record in harness.records] == [1, 2]
    assert harness.records[0]["shards_rx"] == 9
    assert "shards_rx" not in harness.records[1]


def _keyframe_and_next() -> tuple[bytes, bytes]:
    """A keyframe and a frame built on it."""
    first, second = load("h264", 3)[:2]
    return first.data, second.data


@pytest.mark.parametrize("fault", ["push_fails", "failed"])
def test_a_broken_decoder_is_replaced_and_a_keyframe_asked_for(fault: str) -> None:
    keyframe, delta = _keyframe_and_next()
    harness = Harness()
    harness.receive(1, keyframe, "h264", True)
    setattr(harness.decoders[0], fault, True)
    harness.requests.clear()

    # Nothing built on the frames the old decoder had may count as shown.
    for seq in range(2, 40):
        harness.receive(seq, delta, "h264", False)
    assert harness.decoders[0].stopped
    assert len(harness.decoders) == 2
    assert harness.requests
    assert [seq for seq, shown in harness.displayable().items() if shown and seq > 2] == []

    harness.receive(40, keyframe, "h264", True)
    harness.receive(41, delta, "h264", False)
    assert harness.displayable()[40] and harness.displayable()[41]


def test_a_decoder_that_keeps_failing_is_replaced_once_a_second() -> None:
    keyframe, _ = _keyframe_and_next()
    harness = Harness()
    make_decoder = harness.receiver._make_decoder

    def make_broken(codec: str) -> ConcealingDecoder:
        decoder = make_decoder(codec)
        decoder.push_fails = True
        return decoder

    harness.receiver._make_decoder = make_broken
    for seq in range(1, 76):
        harness.receive(seq, keyframe, "h264", True)
    assert len(harness.decoders) == 5
    assert len(harness.warnings) == 5
    assert not any(harness.displayable().values())
    assert len(harness.records) == 75


def test_a_decoder_that_cannot_start_is_tried_once_a_second() -> None:
    keyframe, _ = _keyframe_and_next()
    harness = Harness()
    tries: list[str] = []
    harness.receiver._make_decoder = tries.append  # returns None
    for seq in range(1, 31):
        harness.receive(seq, keyframe, "h264", True)
    assert len(tries) == 2
    assert not any(harness.displayable().values())


def test_a_restart_that_continues_the_numbers_waits_for_a_keyframe() -> None:
    """The old encoder's last number was 1; the new one's frame 1 was lost."""
    keyframe, delta = _keyframe_and_next()
    harness = Harness()
    harness.receive(1, keyframe, "h264", True)
    harness.requests.clear()
    later_ns = START_NS + 5_000_000_000
    harness.receive(2, delta, "h264", False, later_ns)
    harness.receive(3, delta, "h264", False, later_ns + T_NS)
    harness.receive(4, keyframe, "h264", True, later_ns + 2 * T_NS)
    assert harness.displayable() == {1: True, 2: False, 3: False, 4: True}
    assert len(harness.requests) == 1


def test_a_short_hiccup_of_the_encoder_hides_nothing() -> None:
    keyframe, delta = _keyframe_and_next()
    harness = Harness()
    harness.receive(1, keyframe, "h264", True)
    harness.receive(2, delta, "h264", False, START_NS + 600_000_000)
    assert harness.displayable() == {1: True, 2: True}


def test_a_frame_with_an_unknown_codec_is_dropped_with_one_warning() -> None:
    keyframe, delta = _keyframe_and_next()
    harness = Harness()
    harness.receive(1, keyframe, "h264", True)
    for seq in (900, 901):
        harness.receive(seq, keyframe, "vp9", True, START_NS + T_NS)
    harness.receive(2, delta, "h264", False)
    assert harness.displayable() == {1: True, 2: True}
    assert len(harness.warnings) == 1 and "vp9" in harness.warnings[0]
    assert harness.receiver.unknown_codec_count == 2


def test_a_shard_with_an_unknown_codec_is_dropped_with_one_warning() -> None:
    harness = Harness()
    for index in range(2):
        shard = SimpleNamespace(
            t_sent_ns=START_NS,
            frame_seq=1,
            keyframe=True,
            codec="vp9",
            shard_index=index,
            k=2,
            m=0,
            frame_bytes=100,
            data=bytes(52),
        )
        harness.receiver.on_shard(shard, START_NS)
    harness.receiver.drain(START_NS + 1_000_000_000)
    assert harness.records == []
    assert len(harness.warnings) == 1
    assert harness.receiver.unknown_codec_count == 2
    assert harness.receiver.report(START_NS + 1_000_000_000).video_rx_kbps > 0


def test_a_frame_that_fails_to_decode_hides_the_rest_and_asks_for_a_keyframe() -> None:
    keyframe, delta = _keyframe_and_next()
    harness = Harness()
    harness.receive(1, keyframe, "h264", True)
    harness.requests.clear()
    harness.decoders[0].skip = {1}  # the second frame
    for seq in range(2, 6):
        harness.receive(seq, delta, "h264", False)
    assert len(harness.requests) == 1
    harness.receive(6, keyframe, "h264", True)
    harness.receive(7, delta, "h264", False)
    assert harness.displayable() == {seq: seq in (1, 6, 7) for seq in range(1, 8)}
    assert len(harness.requests) == 1


def test_a_failure_from_before_a_newer_keyframe_asks_for_nothing() -> None:
    keyframe, delta = _keyframe_and_next()
    harness = Harness()
    harness.receive(1, keyframe, "h264", True)
    harness.requests.clear()
    harness.decoders[0].skip = {1}
    harness.receive(2, delta, "h264", False)
    harness.receive(3, keyframe, "h264", True)
    assert harness.displayable() == {1: True, 2: False, 3: True}
    assert harness.requests == []
