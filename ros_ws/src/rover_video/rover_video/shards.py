"""Video frames sent as shards, so that a frame survives the loss of a few.

On the rover :func:`split_frame` cuts a frame into data and parity shards and
:class:`ProtectedEncoder` keeps the video and its parity together within the
bitrate the video may use. At the base :class:`ShardAssembler` puts the frames
back together. The coding itself is in :mod:`rover_video.fec`; there is no ROS
or GStreamer here.
"""

from __future__ import annotations

import math
from typing import Any

from rover_video import fec
from rover_video.receiver import RESTART_FRAMES

DATA_SHARDS = 8
# Until the link has been measured.
PARITY_SHARDS = 2
PARITY_PERIOD_NS = 1_000_000_000

# A frame that is not complete two frame intervals (15 fps) after its first
# shard is given up. Newer frames wait that long at most, because the decoder
# needs them in order.
DEADLINE_NS = 2 * 1_000_000_000 // 15

# The shards of one frame arrive together, up to 12 of them, while the video
# class keeps only the newest one or two messages. This holds two whole frames.
QUEUE_DEPTH = 32


def split_frame(data: bytes, m: int) -> list[dict[str, Any]]:
    """The ``VideoShard`` fields that differ from shard to shard, or need the data."""
    return [
        {
            "shard_index": index,
            "k": DATA_SHARDS,
            "m": m,
            "frame_bytes": len(data),
            "data": shard,
        }
        for index, shard in enumerate(fec.encode(data, DATA_SHARDS, m))
    ]


class ProtectedEncoder:
    """An encoder whose bitrate target also has to pay for the parity shards.

    ``bitrate_kbps`` is the target for everything that is sent. The encoder
    gets the data shards' part of it. The few bytes of padding and the message
    headers are not accounted for.
    """

    def __init__(self, encoder: Any, m: int = PARITY_SHARDS) -> None:
        self._encoder = encoder
        self.m = m
        self.set_bitrate(encoder.bitrate_kbps)

    @property
    def codec(self) -> str:
        return self._encoder.codec

    def set_parity(self, m: int) -> None:
        self.m = m
        self.set_bitrate(self.bitrate_kbps)

    def set_bitrate(self, bitrate_kbps: int) -> None:
        self.bitrate_kbps = int(bitrate_kbps)
        share = self.bitrate_kbps * DATA_SHARDS // (DATA_SHARDS + self.m)
        self._encoder.set_bitrate(max(1, share))

    def force_keyframe(self) -> bool:
        return self._encoder.force_keyframe()

    def drain(self) -> list[Any]:
        return self._encoder.drain()


def parity_for_loss(loss_pct: float) -> int:
    """Parity shards for a measured loss: twice the loss, at most half the data.

    The link monitor counts a probe as lost when it or its echo is, so the
    number covers both directions and is nearly twice the loss of one. Used as
    it is, it leaves a margin for bursts and for the few probes it rests on.
    """
    return math.ceil(DATA_SHARDS * min(0.5, 2 * loss_pct / 100))


class AdaptiveParity:
    """Lets the parity follow the measured loss, at most once a second."""

    def __init__(self, encoder: ProtectedEncoder) -> None:
        self._encoder = encoder
        self._changed_ns: int | None = None

    def on_loss(self, loss_pct: float, now_ns: int) -> None:
        """Take one measurement; one that comes too soon or is no number is ignored."""
        if not math.isfinite(loss_pct) or loss_pct < 0:
            return
        if self._changed_ns is not None and now_ns - self._changed_ns < PARITY_PERIOD_NS:
            return
        m = parity_for_loss(loss_pct)
        if m != self._encoder.m:
            self._encoder.set_parity(m)
            self._changed_ns = now_ns


class ShardedFrame:
    """One frame and the shards of it that arrived so far."""

    def __init__(self, shard: Any, t_ns: int) -> None:
        self.header = _header(shard)
        self.frame_seq = int(shard.frame_seq)
        self.codec, self.k, self.m, self.frame_bytes = self.header
        self.data: bytes | None = None
        self.released = False
        self._shards: dict[int, bytes] = {}
        self._deadline_ns = t_ns + DEADLINE_NS

    @property
    def shards_rx(self) -> int:
        """How many different shards arrived in time."""
        return len(self._shards)

    def add(self, shard: Any) -> None:
        index = int(shard.shard_index)
        if index >= self.k + self.m or index in self._shards:
            return
        self._shards[index] = bytes(shard.data)
        if self.data is None and len(self._shards) >= self.k:
            self.data = fec.decode(self._shards, self.k, self.m, self.frame_bytes)

    def expired(self, now_ns: int) -> bool:
        return now_ns >= self._deadline_ns

    def settled(self, now_ns: int) -> bool:
        """True once ``shards_rx`` cannot change any more."""
        return len(self._shards) == self.k + self.m or self.expired(now_ns)


def _header(shard: Any) -> tuple[str, int, int, int]:
    return str(shard.codec) or "h264", int(shard.k), int(shard.m), int(shard.frame_bytes)


class ShardAssembler:
    """Rebuilds frames and hands them out once each, in ``frame_seq`` order."""

    def __init__(self) -> None:
        self._frames: dict[int, ShardedFrame] = {}
        self._last_seq: int | None = None  # the newest frame handed out or given up

    def on_shard(self, shard: Any, t_ns: int) -> list[ShardedFrame]:
        """Take one received shard; return the frames that are ready now."""
        frame_seq = int(shard.frame_seq)
        if self._last_seq is not None and self._last_seq - frame_seq > RESTART_FRAMES:
            # The encoder restarted and counts from 1 again.
            self._frames.clear()
            self._last_seq = None
        # First, so that a shard after the deadline cannot complete its frame.
        ready = self.poll(t_ns)
        frame = self._frames.get(frame_seq)
        if frame is None and self._last_seq is not None and frame_seq <= self._last_seq:
            return ready
        if frame is None or frame.header != _header(shard):
            if frame is not None and frame.data is not None:
                return ready
            frame = self._frames[frame_seq] = ShardedFrame(shard, t_ns)
        frame.add(shard)
        return ready + self.poll(t_ns)

    def poll(self, now_ns: int) -> list[ShardedFrame]:
        """The frames that need not wait any longer for an older one."""
        ready = []
        for frame_seq in sorted(self._frames):
            frame = self._frames[frame_seq]
            if not frame.released:
                if frame.data is None and not frame.expired(now_ns):
                    break
                self._last_seq = frame_seq
                if frame.data is not None:
                    frame.released = True
                    ready.append(frame)
            if frame.settled(now_ns) or not frame.released:
                del self._frames[frame_seq]
        return ready
