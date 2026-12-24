"""The receive path on recorded frames, with a stand-in decoder.

The stand-in returns a picture for every access unit it is given, which is the
worst case for honest counting: a decoder that conceals a missing reference
reports success, so only the frame numbers and the data can expose it.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest
from recorded import CODECS, load
from rover_video.stream_receiver import PENDING_TIMEOUT_NS, StreamReceiver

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
        self._ready: list[SimpleNamespace] = []

    def push(self, data: bytes, pts_index: int, keyframe: bool) -> None:
        self.pushed.append(data)
        if pts_index in self.skip:
            return
        self._ready.append(
            SimpleNamespace(
                pts_index=pts_index, t_decoded_ns=START_NS, message_count=self.message_count
            )
        )

    def drain(self) -> list[SimpleNamespace]:
        ready, self._ready = self._ready, []
        return ready

    def stop(self) -> None:
        self.stopped = True


class Harness:
    def __init__(self) -> None:
        self.decoders: list[ConcealingDecoder] = []
        self.records: list[dict] = []
        self.requests: list = []
        self.receiver = StreamReceiver(
            make_decoder=self._make_decoder,
            write_record=self.records.append,
            send_request=self.requests.append,
            log_info=lambda _: None,
            log_warning=lambda _: None,
        )

    def _make_decoder(self, codec: str) -> ConcealingDecoder:
        self.decoders.append(ConcealingDecoder(codec))
        return self.decoders[-1]

    def receive(self, seq: int, data: bytes, codec: str, claimed_keyframe: bool) -> None:
        t_ns = START_NS + seq * T_NS
        msg = SimpleNamespace(frame_seq=seq, codec=codec, data=data, keyframe=claimed_keyframe)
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


def test_an_encoder_restart_is_a_new_stream_not_a_run_of_old_copies() -> None:
    harness = Harness()
    frames = load("h264", 3)
    harness.receive(500, frames[0].data, "h264", True)
    harness.receive(501, frames[1].data, "h264", False)

    # The restarted encoder counts from 1 again. Its first frame was lost, so
    # nothing may be shown until its next keyframe.
    t_ns = START_NS + 502 * T_NS
    for seq, frame in ((2, frames[1]), (3, frames[2]), (4, frames[3]), (5, frames[4])):
        msg = SimpleNamespace(frame_seq=seq, codec="h264", data=frame.data)
        harness.receiver.on_frame(msg, t_ns + seq * T_NS)
        harness.receiver.drain(t_ns + seq * T_NS)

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
