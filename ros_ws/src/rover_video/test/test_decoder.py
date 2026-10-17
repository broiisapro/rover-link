"""Decode-pipeline tests: real access units from the encoder, decoded back.

Each test stays within a few seconds of media: the encoder runs at 15 fps and
the decoder is pushed at the same pace.
"""

from __future__ import annotations

import time

import pytest
from rover_video.decoder import THUMB_HEIGHT, THUMB_WIDTH, VideoDecoder, build_decode_description
from rover_video.pipeline import EncoderPipeline

CODECS = ("h264", "h265")


def test_decode_description_for_both_codecs() -> None:
    h264 = build_decode_description("h264")
    assert "appsrc name=src" in h264
    assert "h264parse ! avdec_h264" in h264
    assert f"width={THUMB_WIDTH},height={THUMB_HEIGHT},format=RGB" in h264
    assert "appsink name=sink" in h264

    h265 = build_decode_description("h265")
    assert "h265parse ! avdec_h265" in h265
    with pytest.raises(ValueError):
        build_decode_description("h266")


@pytest.mark.parametrize("codec", CODECS)
def test_roundtrip_decodes_every_access_unit(codec: str) -> None:
    encoder = EncoderPipeline(codec, 2000, pattern="smpte")
    decoder = VideoDecoder(codec)
    encoder.start()
    decoder.start()
    try:
        units = []
        deadline = time.monotonic() + 20.0
        while len(units) < 30 and time.monotonic() < deadline:
            unit = encoder.get_au(timeout=0.5)
            if unit is not None:
                units.append(unit)
        assert len(units) == 30, f"encoder produced only {len(units)} access units"

        for index, unit in enumerate(units, start=1):
            decoder.push(unit.data, index, unit.keyframe)

        time.sleep(0.5)
        decoded = decoder.drain()
    finally:
        encoder.stop()
        decoder.stop()

    # The parser holds the last access unit until another one arrives.
    assert len(decoded) >= len(units) - 1, f"decoded {len(decoded)} of {len(units)}"
    indices = [frame.pts_index for frame in decoded]
    assert indices == sorted(indices), "decoded frames came out of order"
    assert indices[0] == 1
    first = decoded[0]
    assert first.width == THUMB_WIDTH
    assert first.height == THUMB_HEIGHT
    assert len(first.data) == THUMB_WIDTH * THUMB_HEIGHT * 3
    assert decoder.message_count == 0


@pytest.mark.parametrize("codec", CODECS)
def test_garbage_access_units_produce_no_output(codec: str) -> None:
    decoder = VideoDecoder(codec)
    decoder.start()
    try:
        garbage = b"\x00\x00\x00\x01\xff\xff\xff\xff" * 8
        for index in range(1, 6):
            decoder.push(garbage, index, False)
        time.sleep(0.5)
        assert decoder.drain() == []
    finally:
        decoder.stop()
