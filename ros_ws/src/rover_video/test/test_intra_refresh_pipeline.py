"""Intra refresh on the real encoder and decoder."""

from __future__ import annotations

import time
from types import SimpleNamespace

import pytest
from rover_video.decoder import VideoDecoder
from rover_video.low_rate import LowRateInterval
from rover_video.nal import is_keyframe, recovery_frame_cnt
from rover_video.pipeline import AccessUnit, EncoderPipeline
from rover_video.stream_receiver import StreamReceiver

KEY_INT = 10
T_NS = 1_000_000_000 // 15
START_NS = 1_700_000_000_000_000_000
MEDIA_TIMEOUT_S = 30.0


def _collect(pipeline: EncoderPipeline, count: int) -> list[AccessUnit]:
    units: list[AccessUnit] = []
    deadline = time.monotonic() + MEDIA_TIMEOUT_S
    while len(units) < count and time.monotonic() < deadline:
        unit = pipeline.get_au(timeout=0.5)
        if unit is not None:
            units.append(unit)
    assert len(units) == count, pipeline.last_error
    return units


def _record(count: int, **settings) -> list[AccessUnit]:
    pipeline = EncoderPipeline("h264", 300, key_int_max=KEY_INT, intra_refresh=True, **settings)
    pipeline.start()
    try:
        return _collect(pipeline, count)
    finally:
        pipeline.stop()


def _starts(units: list[AccessUnit]) -> dict[int, int]:
    counts = [recovery_frame_cnt("h264", unit.data) for unit in units]
    return {index: count for index, count in enumerate(counts) if count is not None}


def _play(units: list[AccessUnit], lost: set[int]) -> tuple[dict[int, dict], dict[int, bytes]]:
    """Receive and decode all but the lost frames; return records and pictures."""
    records: dict[int, dict] = {}
    pictures: dict[int, bytes] = {}
    kept = [index for index in range(len(units)) if index not in lost]

    class KeepingDecoder(VideoDecoder):
        def drain(self):
            frames = super().drain()
            pictures.update({kept[frame.pts_index]: frame.data for frame in frames})
            return frames

    def make_decoder(codec: str) -> VideoDecoder:
        decoder = KeepingDecoder(codec)
        decoder.start()
        return decoder

    receiver = StreamReceiver(
        make_decoder=make_decoder,
        write_record=lambda record: records.update({record["frame_seq"]: record}),
        send_request=None,
        log_info=lambda _: None,
        log_warning=lambda _: None,
    )
    try:
        for index in kept:
            t_ns = START_NS + index * T_NS
            msg = SimpleNamespace(
                frame_seq=index, codec="h264", data=units[index].data, t_sent_ns=t_ns
            )
            receiver.on_frame(msg, t_ns)
        # The parser may hold the last access unit until another arrives.
        deadline = time.monotonic() + 20.0
        while len(records) < len(kept) - 1 and time.monotonic() < deadline:
            time.sleep(0.02)
            receiver.drain(START_NS)
    finally:
        receiver.stop()
    assert len(records) >= len(kept) - 1
    return records, pictures


def _shown(records: dict[int, dict], sent: int) -> list[int]:
    """The displayable frames, without the last one sent, which may not come out."""
    return sorted(seq for seq in records if records[seq]["displayable"] and seq < sent - 1)


def test_only_the_first_frame_is_an_idr() -> None:
    units = _record(35)
    assert [i for i, unit in enumerate(units) if is_keyframe("h264", unit.data)] == [0]
    assert [i for i, unit in enumerate(units) if unit.keyframe] == [0]
    assert _starts(units) == {10: 9, 20: 9, 30: 9}


def test_low_rate_interval_is_ignored() -> None:
    units = _record(25, low_rate=LowRateInterval(3, 300))
    assert _starts(units) == {10: 9, 20: 9}


def test_requests_in_a_running_cycle_do_not_restart_it() -> None:
    pipeline = EncoderPipeline("h264", 300, key_int_max=KEY_INT, intra_refresh=True)
    pipeline.start()
    units: list[AccessUnit] = []
    try:
        for _ in range(12):
            units += _collect(pipeline, 3)
            assert pipeline.force_keyframe() is True
    finally:
        pipeline.stop()
    assert [i for i, unit in enumerate(units) if unit.keyframe] == [0]
    # No cycle runs right after the keyframe, so the first request starts one
    # early. From then on each cycle takes its full length, whatever is asked.
    starts = _starts(units)
    first = min(starts)
    assert 0 < first < KEY_INT
    assert starts == dict.fromkeys(range(first, len(units), KEY_INT), KEY_INT - 1)


# At 40 px a frame to the left, x264's early skip decision carries damage past
# the refresh unless the pipeline turns it off.
@pytest.mark.parametrize("speed", [16, 40, -40])
def test_displayable_pictures_equal_the_undamaged_ones(speed: int) -> None:
    units = _record(45, horizontal_speed=speed)
    _, intact = _play(units, lost=set())
    records, pictures = _play(units, lost={12, 24})

    shown = _shown(records, len(units))
    # The cycle from 20 is broken by the second loss, the one from 30 is whole.
    assert shown == [*range(12), *range(39, 44)]
    assert [seq for seq in shown if pictures[seq] != intact[seq]] == []
    assert any(pictures[seq] != intact[seq] for seq in range(13, 39) if seq in pictures), (
        "the losses did no damage, so this run proves nothing"
    )


def test_a_stream_joined_without_an_idr_is_shown_in_the_end() -> None:
    """The decoder holds back the first cycle, so the second one counts."""
    units = _record(50)
    _, intact = _play(units, lost=set())
    records, pictures = _play(units, lost=set(range(5)))
    shown = _shown(records, len(units))
    assert shown and min(shown) in (19, 29)
    assert all(pictures[seq] == intact[seq] for seq in shown)
