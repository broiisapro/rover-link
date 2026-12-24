"""The smaller low-bitrate picture on the real encoders and decoder."""

from __future__ import annotations

import time
from itertools import pairwise

import gi
import pytest

gi.require_version("Gst", "1.0")
from gi.repository import Gst  # noqa: E402
from rover_video.decoder import (  # noqa: E402
    THUMB_HEIGHT,
    THUMB_WIDTH,
    VideoDecoder,
    input_caps,
)
from rover_video.low_rate import LowRateInterval, SmallPicture  # noqa: E402
from rover_video.nal import is_keyframe  # noqa: E402
from rover_video.pipeline import (  # noqa: E402
    CODECS,
    FPS,
    AccessUnit,
    EncoderPipeline,
    build_pipeline_description,
)

LOW_KBPS = 300
NORMAL_KBPS = 2000
FULL = (640, 480)
SMALL = (320, 240)
MEDIA_TIMEOUT_S = 60.0

# x265enc applies a new bitrate by closing its encoder and opening another,
# without collecting the frames still inside, one per frame thread. This
# happens on every H.265 bitrate change, whatever the picture size.
X265_LOST_AT_BITRATE_CHANGE = 4


def _collect(pipeline: EncoderPipeline, count: int) -> list[AccessUnit]:
    units: list[AccessUnit] = []
    deadline = time.monotonic() + MEDIA_TIMEOUT_S
    while len(units) < count and time.monotonic() < deadline:
        unit = pipeline.get_au(timeout=0.5)
        if unit is not None:
            units.append(unit)
        elif pipeline.last_error:
            raise AssertionError(f"pipeline error: {pipeline.last_error}")
    assert len(units) >= count, f"{len(units)} of {count} access units arrived"
    return units + pipeline.drain()


def _keyframe_size(codec: str, data: bytes) -> tuple[int, int]:
    """The picture size in a keyframe's own headers."""
    parser = "h264parse" if codec == "h264" else "h265parse"
    pipeline = Gst.parse_launch(
        f"appsrc name=src format=time ! {parser} name=parser ! fakesink sync=false"
    )
    source = pipeline.get_by_name("src")
    source.set_property("caps", input_caps(codec))
    pipeline.set_state(Gst.State.PLAYING)
    try:
        source.emit("push-buffer", Gst.Buffer.new_wrapped(data))
        source.emit("end-of-stream")
        message = pipeline.get_bus().timed_pop_filtered(
            10 * Gst.SECOND, Gst.MessageType.EOS | Gst.MessageType.ERROR
        )
        assert message is not None and message.type == Gst.MessageType.EOS
        caps = pipeline.get_by_name("parser").get_static_pad("src").get_current_caps()
        structure = caps.get_structure(0)
        return structure.get_value("width"), structure.get_value("height")
    finally:
        pipeline.set_state(Gst.State.NULL)


def _sizes(codec: str, units: list[AccessUnit]) -> list[tuple[int, int]]:
    """The size of every frame: a frame has the size of the keyframe before it."""
    sizes: list[tuple[int, int]] = []
    for unit in units:
        if is_keyframe(codec, unit.data):
            sizes.append(_keyframe_size(codec, unit.data))
        else:
            sizes.append(sizes[-1])
    return sizes


def _numbers(units: list[AccessUnit]) -> list[int]:
    first = units[0].pts_ns
    return [round((unit.pts_ns - first) * FPS / 1e9) for unit in units]


def _undecoded(codec: str, units: list[AccessUnit]) -> list[int]:
    """Push every unit through one receiver decoder; the ones that gave no picture."""
    decoder = VideoDecoder(codec)
    decoder.start()
    pictures = []
    try:
        for index, unit in enumerate(units):
            decoder.push(unit.data, index, is_keyframe(codec, unit.data))
            picture = decoder.pull(timeout=0.2)
            if picture is not None:
                pictures.append(picture)
        while (picture := decoder.pull(timeout=1.0)) is not None:
            pictures.append(picture)
    finally:
        decoder.stop()
    assert decoder.last_error is None
    assert {(p.width, p.height) for p in pictures} == {(THUMB_WIDTH, THUMB_HEIGHT)}
    return sorted(set(range(len(units))) - {p.pts_index for p in pictures})


@pytest.mark.parametrize("codec", CODECS)
def test_pipeline_is_unchanged_while_the_option_is_off(codec: str) -> None:
    assert "videoscale" not in build_pipeline_description(codec)

    pipeline = EncoderPipeline(codec, LOW_KBPS)
    pipeline.start()
    try:
        units = _collect(pipeline, 20)
    finally:
        pipeline.stop()
    assert set(_sizes(codec, units)) == {FULL}


@pytest.mark.parametrize("codec", CODECS)
def test_small_picture_applies_from_the_startup_bitrate(codec: str) -> None:
    pipeline = EncoderPipeline(codec, LOW_KBPS, small_picture=SmallPicture(LOW_KBPS, *SMALL))
    pipeline.start()
    try:
        units = _collect(pipeline, 20)
    finally:
        pipeline.stop()
    assert set(_sizes(codec, units)) == {SMALL}


@pytest.mark.parametrize("low_rate", [None, LowRateInterval(1, LOW_KBPS)], ids=["alone", "both"])
@pytest.mark.parametrize("codec", CODECS)
def test_size_switches_live_and_the_receiver_keeps_decoding(
    codec: str, low_rate: LowRateInterval | None
) -> None:
    """2000 -> 300 -> 2000 -> 300 kbit/s on one running pipeline."""
    pipeline = EncoderPipeline(
        codec,
        NORMAL_KBPS,
        key_int_max=10,
        low_rate=low_rate,
        small_picture=SmallPicture(LOW_KBPS, *SMALL),
    )
    units: list[AccessUnit] = []
    pipeline.start()
    try:
        for target in (NORMAL_KBPS, LOW_KBPS, NORMAL_KBPS, LOW_KBPS):
            if target != pipeline.bitrate_kbps:
                pipeline.set_bitrate(target)
            units += _collect(pipeline, 30)
    finally:
        pipeline.stop()

    # _sizes reads the size from keyframes only, so each change is at one.
    sizes = _sizes(codec, units)
    changes = [sizes[0]] + [after for before, after in pairwise(sizes) if after != before]
    assert changes == [FULL, SMALL, FULL, SMALL]
    # A frame of the new size that was not a keyframe would not decode.
    assert _undecoded(codec, units) == []

    missing = [after - before - 1 for before, after in pairwise(_numbers(units))]
    allowed = X265_LOST_AT_BITRATE_CHANGE if codec == "h265" else 0
    assert min(missing) >= 0 and max(missing) <= allowed, missing


def test_a_small_picture_that_is_not_smaller_is_refused() -> None:
    with pytest.raises(ValueError, match="low_res"):
        EncoderPipeline("h264", LOW_KBPS, small_picture=SmallPicture(LOW_KBPS, 1280, 720))
