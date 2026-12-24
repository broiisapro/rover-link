"""Keyframe detection from the encoded bytes.

A keyframe ends the suppression that follows a lost frame, so calling a frame
a keyframe when it is not one would count concealed pictures as delivered. The
receiver therefore reads the answer from the access unit itself, never from
the ``keyframe`` field the sender filled in.

An access unit in Annex B byte-stream format is a run of NAL units, each after
a ``00 00 01`` start code. Parameter sets, delimiters and SEI messages come
first; the type of the first coded slice decides:

- H.264: type 5, an IDR slice. An I slice of type 1 is not enough, because
  later frames may still refer to pictures from before it.
- H.265: types 16 to 21, the random-access pictures (BLA, IDR and CRA).
  x265 marks its regular keyframes as CRA. Both encoders here run without
  B-frames, so no picture after a CRA refers to one before it.
"""

from __future__ import annotations

START_CODE = b"\x00\x00\x01"

H264_SLICE_TYPES = range(1, 6)
H264_IDR = 5
H265_SLICE_TYPES = range(0, 32)
H265_RANDOM_ACCESS_TYPES = range(16, 22)


def first_slice_type(codec: str, data: bytes) -> int | None:
    """The NAL unit type of the first coded slice, or None without one."""
    if codec == "h264":
        slice_types = H264_SLICE_TYPES
    elif codec == "h265":
        slice_types = H265_SLICE_TYPES
    else:
        raise ValueError(f"unknown codec {codec!r} (expected h264 or h265)")

    position = data.find(START_CODE)
    while position >= 0:
        header = position + len(START_CODE)
        if header >= len(data):
            return None
        byte = data[header]
        nal_type = byte & 0x1F if codec == "h264" else (byte >> 1) & 0x3F
        if nal_type in slice_types:
            return nal_type
        position = data.find(START_CODE, header)
    return None


def is_keyframe(codec: str, data: bytes) -> bool:
    """Whether decoding can start at this access unit."""
    slice_type = first_slice_type(codec, data)
    if codec == "h264":
        return slice_type == H264_IDR
    return slice_type in H265_RANDOM_ACCESS_TYPES
