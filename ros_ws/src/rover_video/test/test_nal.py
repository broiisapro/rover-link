"""Keyframe detection on recorded and hand-built access units."""

from __future__ import annotations

import pytest
from recorded import CODECS, KEY_INTERVALS, load
from rover_video.nal import first_slice_type, is_keyframe


@pytest.mark.parametrize("codec", CODECS)
@pytest.mark.parametrize("key_int", KEY_INTERVALS)
def test_recorded_keyframes_are_recognised(codec: str, key_int: int) -> None:
    frames = load(codec, key_int)
    expected = [index % key_int == 0 for index in range(len(frames))]
    assert [frame.keyframe for frame in frames] == expected, "the recording itself"
    assert [is_keyframe(codec, frame.data) for frame in frames] == expected


def test_h264_intra_slice_that_is_not_idr_is_not_a_keyframe() -> None:
    # Delimiter, SPS, PPS, then a type 1 slice: parameter sets prove nothing.
    unit = b"\0\0\0\x01\x09\x10\0\0\0\x01\x67\x42\0\0\0\x01\x68\xce\0\0\x01\x41\x88"
    assert first_slice_type("h264", unit) == 1
    assert is_keyframe("h264", unit) is False


@pytest.mark.parametrize(
    ("nal_type", "expected"), [(0, False), (1, False), (16, True), (19, True), (21, True)]
)
def test_h265_random_access_types(nal_type: int, expected: bool) -> None:
    unit = b"\0\0\0\x01\x40\x01" + b"\0\0\x01" + bytes([nal_type << 1, 1]) + b"\xaf"
    assert first_slice_type("h265", unit) == nal_type
    assert is_keyframe("h265", unit) is expected


@pytest.mark.parametrize("codec", CODECS)
@pytest.mark.parametrize("data", [b"", b"\0\0\x01", b"\0\0\0\x01\x67", b"no start code"])
def test_data_without_a_slice_is_not_a_keyframe(codec: str, data: bytes) -> None:
    if codec == "h265" and data.endswith(b"\x67"):
        data = b"\0\0\0\x01\x42"
    assert is_keyframe(codec, data) is False


def test_unknown_codec_is_refused() -> None:
    with pytest.raises(ValueError, match="unknown codec"):
        is_keyframe("av1", b"\0\0\x01\x65")
