"""The real thumbnail encoder and decoder."""

from __future__ import annotations

import time

from rover_video.decoder import VideoDecoder
from rover_video.nal import is_keyframe
from rover_video.pipeline import EncoderPipeline
from rover_video.sender import THUMBNAIL_MAX_KBPS


def test_thumbnails_are_small_keyframes_at_two_frames_a_second() -> None:
    pipeline = EncoderPipeline.for_thumbnails()
    pipeline.start()
    units = []
    try:
        deadline = time.monotonic() + 30.0
        while len(units) < 13 and time.monotonic() < deadline:
            unit = pipeline.get_au(timeout=0.5)
            if unit is not None:
                units.append(unit)
    finally:
        pipeline.stop()
    assert len(units) == 13, pipeline.last_error
    assert all(is_keyframe("h264", unit.data) for unit in units)

    seconds = (units[-1].pts_ns - units[0].pts_ns) / 1e9
    assert 5.9 <= seconds <= 6.1, f"12 intervals took {seconds:.2f} s"
    kbps = sum(len(unit.data) for unit in units[1:]) * 8 / 1000 / seconds
    print(f"thumbnails: {kbps:.1f} kbit/s, sizes {[len(unit.data) for unit in units]}")
    assert kbps <= THUMBNAIL_MAX_KBPS
    # Any two neighbours have to fit the sender's one-second limit, or it
    # would hold pictures back in normal running.
    for first, second in zip(units, units[1:], strict=False):
        assert (len(first.data) + len(second.data)) * 8 / 1000 <= THUMBNAIL_MAX_KBPS

    decoder = VideoDecoder("h264")
    decoder.start()
    try:
        for index, unit in enumerate(units):
            decoder.push(unit.data, index, True)
        pictures = []
        deadline = time.monotonic() + 20.0
        # The parser may hold the last access unit until another arrives.
        while len(pictures) < 12 and time.monotonic() < deadline:
            picture = decoder.pull(timeout=0.5)
            if picture is not None:
                pictures.append(picture)
    finally:
        decoder.stop()
    assert len(pictures) >= 12
    assert {(picture.width, picture.height) for picture in pictures} == {(160, 120)}
