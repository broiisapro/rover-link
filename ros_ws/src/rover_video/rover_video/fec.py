"""Erasure coding for one video frame.

A frame is cut into ``k`` equal data shards and ``m`` parity shards are added.
Any ``k`` of the ``k + m`` give the frame back; with fewer there is nothing.
The library only fills in missing shards and does not notice a damaged one, or
one from another frame, so a CRC-32 is stored behind the frame and checked
before anything is returned. The choice of library is explained in
docs/epic-09-video-fec.md. It is imported where it is used, so video without
error correction doesn't need it.
"""

from __future__ import annotations

import zlib
from collections.abc import Mapping

CRC_BYTES = 4


def shard_bytes(frame_bytes: int, k: int) -> int:
    """The length of every shard of a frame; the library needs an even one."""
    size = -(-(frame_bytes + CRC_BYTES) // k)
    return size + size % 2


def encode(frame: bytes, k: int, m: int) -> list[bytes]:
    """The ``k`` data shards of a frame followed by its ``m`` parity shards."""
    if not frame:
        raise ValueError("an empty frame cannot be protected")
    if k < 1 or m < 0:
        raise ValueError(f"k must be at least 1 and m at least 0, not {k} and {m}")
    size = shard_bytes(len(frame), k)
    payload = frame + zlib.crc32(frame).to_bytes(CRC_BYTES, "big")
    payload = payload.ljust(size * k, b"\0")
    data = [payload[start : start + size] for start in range(0, size * k, size)]
    if not m:
        return data  # the library refuses zero parity shards
    import reed_solomon_leopard

    return data + list(reed_solomon_leopard.encode(data, m))


def decode(shards: Mapping[int, bytes], k: int, m: int, frame_bytes: int) -> bytes | None:
    """The frame, from the shards that arrived keyed by their index, or None.

    None means too few shards, or shards that do not belong together. The
    numbers come from received messages, so bad ones also give None.
    """
    if k < 1 or m < 0 or frame_bytes < 1 or len(shards) < k:
        return None
    size = shard_bytes(frame_bytes, k)
    if any(not 0 <= i < k + m or len(shard) != size for i, shard in shards.items()):
        return None
    data = {index: shard for index, shard in shards.items() if index < k}
    if len(data) < k:
        import reed_solomon_leopard

        parity = {index - k: shard for index, shard in shards.items() if index >= k}
        try:
            data |= reed_solomon_leopard.decode(k, m, data, parity)
        except ValueError:
            return None
    payload = b"".join(data[index] for index in range(k))
    frame = payload[:frame_bytes]
    crc = payload[frame_bytes : frame_bytes + CRC_BYTES]
    return frame if zlib.crc32(frame).to_bytes(CRC_BYTES, "big") == crc else None
