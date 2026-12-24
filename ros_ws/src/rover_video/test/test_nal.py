"""Keyframe detection on recorded and hand-built access units."""

from __future__ import annotations

import pytest
from recorded import CODECS, KEY_INTERVALS, load, load_intra_refresh
from rover_video.nal import START_CODE, first_slice_type, is_keyframe, recovery_frame_cnt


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


P_SLICE = b"\0\0\x01\x41\x88"
# Type 6, two bytes: recovery_frame_cnt 9 (0001010), exact_match_flag 1.
RECOVERY_9 = b"\x06\x02\x15\x10"


def _unit_with_sei(messages: bytes) -> bytes:
    return b"\0\0\0\x01\x09\x30\0\0\x01\x06" + messages + b"\x80" + P_SLICE


def test_recorded_refresh_cycles_are_recognised() -> None:
    frames = load_intra_refresh()
    counts = [recovery_frame_cnt("h264", frame.data) for frame in frames]
    assert {i: count for i, count in enumerate(counts) if count is not None} == {
        10: 9,
        20: 9,
        30: 9,
    }
    assert [i for i, frame in enumerate(frames) if is_keyframe("h264", frame.data)] == [0]
    found = [
        is_keyframe("h264", frame.data) or count is not None
        for frame, count in zip(frames, counts, strict=True)
    ]
    assert found == [frame.keyframe for frame in frames], "ffprobe's own answer"


def test_every_recorded_refresh_picture_is_a_reference() -> None:
    """The count is in reference pictures, so it equals a count of frames."""
    for frame in load_intra_refresh():
        headers = [nal[0] for nal in frame.data.split(START_CODE)[1:]]
        slices = [header for header in headers if header & 0x1F in (1, 5)]
        assert slices and all(header >> 5 for header in slices)


@pytest.mark.parametrize("codec", CODECS)
@pytest.mark.parametrize("key_int", KEY_INTERVALS)
def test_ordinary_streams_have_no_recovery_point(codec: str, key_int: int) -> None:
    assert {recovery_frame_cnt(codec, frame.data) for frame in load(codec, key_int)} == {None}


@pytest.mark.parametrize(
    ("messages", "expected"),
    [
        (RECOVERY_9, 9),
        (b"\x06\x01\xc4", 0),
        # After another message in the same NAL unit.
        (b"\x05\x03abc" + RECOVERY_9, 9),
        # Payload type 261 and payload size 257 each take two bytes.
        (b"\xff\x06\x01x" + RECOVERY_9, 9),
        (b"\x05\xff\x02" + b"x" * 257 + RECOVERY_9, 9),
        # Payload 00 00 01 02, sent with an emulation-prevention byte.
        (b"\x05\x04\0\0\x03\x01\x02" + RECOVERY_9, 9),
        # exact_match_flag 0: the pictures would only be approximately right.
        (b"\x06\x02\x14\x40", None),
        (b"\x05\x04" + RECOVERY_9, None),
        (b"\x06\x02\0\x03", None),
        (b"\x06\x02", None),
        (b"\x06", None),
        (b"", None),
    ],
)
def test_recovery_point_messages(messages: bytes, expected: int | None) -> None:
    assert recovery_frame_cnt("h264", _unit_with_sei(messages)) == expected


def test_recovery_point_in_a_later_sei_unit_is_found() -> None:
    unit = b"\0\0\x01\x06\x05\x01x\x80\0\0\0\x01\x06" + RECOVERY_9 + b"\x80" + P_SLICE
    assert recovery_frame_cnt("h264", unit) == 9
    assert recovery_frame_cnt("h265", unit) is None
    assert recovery_frame_cnt("h264", P_SLICE + unit) is None, "SEI belongs before the slices"
