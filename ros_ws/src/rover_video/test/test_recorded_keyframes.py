"""The byte-level keyframe check against the real encoder and decoder."""

from __future__ import annotations

import time
from types import SimpleNamespace

import pytest
from recorded import CODECS, KEY_INTERVALS, load
from rover_video.decoder import VideoDecoder
from rover_video.nal import is_keyframe
from rover_video.pipeline import EncoderPipeline
from rover_video.stream_receiver import StreamReceiver

T_NS = 1_000_000_000 // 15
START_NS = 1_700_000_000_000_000_000


@pytest.mark.parametrize("codec", CODECS)
@pytest.mark.parametrize("key_int", KEY_INTERVALS)
def test_live_encoder_frames_agree_with_its_own_keyframe_flag(codec: str, key_int: int) -> None:
    pipeline = EncoderPipeline(codec, 300, key_int_max=key_int)
    pipeline.start()
    units = []
    try:
        deadline = time.monotonic() + 30.0
        while len(units) < 10 and time.monotonic() < deadline:
            unit = pipeline.get_au(timeout=0.5)
            if unit is not None:
                units.append(unit)
    finally:
        pipeline.stop()
    assert len(units) == 10, pipeline.last_error
    detected = [is_keyframe(codec, unit.data) for unit in units]
    assert detected == [unit.keyframe for unit in units]
    # The interval is a maximum, so at least every key_int-th frame is one.
    # Counted from the first keyframe: about one x265 start in a hundred opens
    # with an ordinary picture (type 0), which is rightly not called a keyframe.
    pattern = "".join("K" if keyframe else "." for keyframe in detected)
    assert pattern.find("K") in ((0,) if codec == "h264" else (0, 1)), pattern
    assert max(len(run) for run in pattern.lstrip(".").split("K")) < key_int, pattern


@pytest.mark.parametrize("codec", CODECS)
def test_real_decoder_recovers_on_the_next_frame_after_one_loss(codec: str) -> None:
    records: list[dict] = []
    decoders: list[VideoDecoder] = []

    def make_decoder(name: str) -> VideoDecoder:
        decoder = VideoDecoder(name)
        decoder.start()
        decoders.append(decoder)
        return decoder

    receiver = StreamReceiver(
        make_decoder=make_decoder,
        write_record=records.append,
        send_request=lambda _: None,
        log_info=lambda _: None,
        log_warning=lambda _: None,
    )
    try:
        for seq, frame in enumerate(load(codec, 1), start=1):
            if seq == 4:
                continue
            t_ns = START_NS + seq * T_NS
            msg = SimpleNamespace(frame_seq=seq, codec=codec, data=frame.data, t_sent_ns=t_ns)
            receiver.on_frame(msg, t_ns)
        # The parser may hold the last access unit until another arrives.
        deadline = time.monotonic() + 20.0
        while len(records) < 7 and time.monotonic() < deadline:
            time.sleep(0.02)
            receiver.drain(START_NS)
    finally:
        receiver.stop()
    displayable = {record["frame_seq"]: record["displayable"] for record in records}
    assert {seq: displayable.get(seq) for seq in (1, 2, 3, 5, 6, 7, 8)} == dict.fromkeys(
        (1, 2, 3, 5, 6, 7, 8), True
    )
