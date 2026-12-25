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

An H.264 stream with intra refresh has no keyframes after the first. A band of
intra blocks moves across the picture instead, and the access unit where a new
pass starts carries a recovery point SEI message (H.264 annex D, payload type
6). Its ``recovery_frame_cnt`` says how many reference pictures later the
output is correct for a decoder that starts there. Without B-frames every
picture is a reference, so that is a number of frames.
"""

from __future__ import annotations

CODECS = ("h264", "h265")
START_CODE = b"\x00\x00\x01"

H264_SLICE_TYPES = range(1, 6)
H264_IDR = 5
H264_SEI = 6
SEI_RECOVERY_POINT = 6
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


def recovery_frame_cnt(codec: str, data: bytes) -> int | None:
    """Frames from this access unit to the first fully refreshed picture.

    None when no refresh starts here, or when the encoder says the picture
    would only be approximately right (``exact_match_flag`` 0).
    """
    if codec != "h264":
        return None
    position = data.find(START_CODE)
    while position >= 0:
        header = position + len(START_CODE)
        nal_type = data[header] & 0x1F if header < len(data) else None
        if nal_type in H264_SLICE_TYPES:
            return None
        position = data.find(START_CODE, header)
        if nal_type == H264_SEI:
            end = position if position >= 0 else len(data)
            payload = _recovery_point(data[header + 1 : end])
            if payload is not None:
                return _exact_recovery_count(payload)
    return None


def _recovery_point(sei: bytes) -> bytes | None:
    """The recovery point payload among the messages of one SEI NAL unit."""
    # The encoder puts a 03 after every two zero bytes so that no payload can
    # look like a start code.
    sei = sei.replace(b"\0\0\x03", b"\0\0")
    position = 0
    while position < len(sei):
        numbers = []  # payload type, payload size
        for _ in range(2):
            value = 0
            while position < len(sei) and sei[position] == 0xFF:
                value += 0xFF
                position += 1
            if position >= len(sei):
                return None
            numbers.append(value + sei[position])
            position += 1
        payload_type, size = numbers
        payload = sei[position : position + size]
        if payload_type == SEI_RECOVERY_POINT and len(payload) == size:
            return payload
        position += size
    return None


def _exact_recovery_count(payload: bytes) -> int | None:
    """Read ``recovery_frame_cnt`` (Exp-Golomb) and ``exact_match_flag``."""
    bits = "".join(f"{byte:08b}" for byte in payload)
    zeros = len(bits) - len(bits.lstrip("0"))
    end = 2 * zeros + 1
    if end >= len(bits) or bits[end] == "0":
        return None
    return int(bits[zeros:end], 2) - 1
