"""Video frames sent as shards, so that a frame survives the loss of a few.

On the rover :func:`split_frame` cuts a frame into data and parity shards and
:class:`ProtectedEncoder` keeps the video and its parity together within the
bitrate the video may use. At the base :class:`ShardAssembler` puts the frames
back together, and :class:`ShardLoss` says how many shards got lost, also when
the frame could be repaired. The coding itself is in :mod:`rover_video.fec`; there is no ROS
or GStreamer here.
"""

from __future__ import annotations

import math
import statistics
from collections import deque
from collections.abc import Callable
from typing import Any

from rover_video import fec
from rover_video.clock import elapsed
from rover_video.receiver import DEFAULT_REPORT_WINDOW_S, is_restart

# A shard this long still fits one 1500-byte packet with its headers. More and
# smaller shards would cost packets, and a queue that counts packets, as many
# do, then overflows at a low bitrate.
SHARD_BYTES = 1200
MAX_DATA_SHARDS = 32

# Parity shards for each data shard, in eighths: each change of it changes the
# encoder's bitrate, so it should not follow every small change of the loss.
RATIO_STEPS = 8
MAX_RATIO = 0.5
# Until the link has been measured.
INITIAL_RATIO = 0.25
RATIO_PERIOD_NS = 1_000_000_000
# One lost probe among some thirty already asks for a step more. Coming down at
# once would let the parity, and the encoder with it, jump all the time.
LOWER_AFTER_NS = 10_000_000_000
# The link monitor counts a probe as lost only after two seconds and reports no
# loss until then, so its first reports say nothing.
FIRST_REPORTS_NS = 2_500_000_000
FPS = 15
# Zenoh puts messages that leave together into one packet. Shards that share a
# packet are lost together, and then parity can't help. This is well above the
# 1 ms for which it holds a message back. A large frame is sent faster, so that
# it is out before the next one.
SHARD_SPACING_NS = 4_000_000
SPREAD_NS = 45_000_000
# A copy of a frame follows within half a frame interval.
REMEMBERED_FRAMES = 32

# A frame that is not complete two frame intervals (15 fps) after its first
# shard is given up. Newer frames wait that long at most, because the decoder
# needs them in order.
DEADLINE_NS = 2 * 1_000_000_000 // 15

# The shards of one frame arrive together, while the video class keeps only the
# newest one or two messages. This holds two of the largest frames.
QUEUE_DEPTH = 2 * int(MAX_DATA_SHARDS * (1 + MAX_RATIO))


def data_shards(frame_bytes: int) -> int:
    """As many data shards as the frame would need packets anyway."""
    return min(MAX_DATA_SHARDS, -(-(frame_bytes + fec.CRC_BYTES) // SHARD_BYTES))


def split_frame(data: bytes, ratio: float) -> list[dict[str, Any]]:
    """The ``VideoShard`` fields that differ from shard to shard, or need the data."""
    k = data_shards(len(data))
    m = math.ceil(k * ratio)
    return [
        {
            "shard_index": index,
            "k": k,
            "m": m,
            "frame_bytes": len(data),
            "data": shard,
        }
        for index, shard in enumerate(fec.encode(data, k, m))
    ]


class ProtectedEncoder:
    """An encoder whose bitrate target also has to pay for the parity shards.

    ``bitrate_kbps`` is the target for everything that is sent. The encoder
    gets the part that an average frame leaves for data. The few bytes of
    padding and the message headers are not accounted for.
    """

    def __init__(self, encoder: Any, ratio: float = INITIAL_RATIO) -> None:
        self._encoder = encoder
        self.ratio = ratio
        self._ratios: dict[int, float] = {}
        self.set_bitrate(encoder.bitrate_kbps)

    @property
    def codec(self) -> str:
        return self._encoder.codec

    def set_ratio(self, ratio: float) -> None:
        self.ratio = ratio
        self.set_bitrate(self.bitrate_kbps)

    def split(self, frame_seq: int, data: bytes) -> list[dict[str, Any]]:
        """The shards of a frame, the same ones again for a copy of it.

        The receiver can't combine shards that were made with different parity.
        """
        ratio = self._ratios.setdefault(frame_seq, self.ratio)
        while len(self._ratios) > REMEMBERED_FRAMES:
            del self._ratios[next(iter(self._ratios))]
        return split_frame(data, ratio)

    def set_bitrate(self, bitrate_kbps: int) -> None:
        self.bitrate_kbps = int(bitrate_kbps)
        self._encoder.set_bitrate(max(1, self._data_kbps()))

    def _data_kbps(self) -> int:
        """The largest rate that keeps an average frame and its parity in the target."""
        # Parity comes in whole shards, so a frame that just needs one more data
        # shard may also need one more for parity. Staying below can be better.
        best = smallest = 0
        for k in range(1, MAX_DATA_SHARDS + 1):
            rate = self.bitrate_kbps * k // (k + math.ceil(k * self.ratio))
            largest = (k * SHARD_BYTES - fec.CRC_BYTES) * 8 * FPS // 1000
            if k < MAX_DATA_SHARDS:
                rate = min(rate, largest)
            # Below that a frame has fewer than k data shards.
            if rate > smallest:
                best = rate
            smallest = largest
        return best

    def force_keyframe(self) -> bool:
        return self._encoder.force_keyframe()

    def drain(self) -> list[Any]:
        return self._encoder.drain()


class ShardPacer:
    """Sends the shards of a frame one after the other instead of all at once."""

    def __init__(self, send: Callable[[Any], None]) -> None:
        self._send = send
        self._waiting: deque[tuple[Any, int]] = deque()  # shard, time to the next one
        self._next_ns = 0

    @property
    def idle(self) -> bool:
        return not self._waiting

    def add(self, shards: list[Any], now_ns: int) -> None:
        spacing_ns = min(SHARD_SPACING_NS, SPREAD_NS // len(shards))
        if self.idle:
            self._next_ns = max(self._next_ns, now_ns)
        self._waiting.extend((shard, spacing_ns) for shard in shards)
        self.send_due(now_ns)

    def send_due(self, now_ns: int) -> None:
        """Send the next shard if it is time; a late call doesn't send two at once."""
        # A longer wait than any spacing means that the clock was set back.
        if self._waiting and not 0 < self._next_ns - now_ns <= SHARD_SPACING_NS:
            shard, spacing_ns = self._waiting.popleft()
            self._send(shard)
            # Counted from when it was due, or a coarse timer adds up; but never
            # so soon that both end up in one packet.
            due_ns = min(self._next_ns, now_ns)
            self._next_ns = max(due_ns + spacing_ns, now_ns + spacing_ns // 2)


def ratio_for_loss(loss_pct: float) -> float:
    """Parity for a measured loss: twice the loss, at most half the data.

    The link monitor counts a probe as lost when it or its echo is, so the
    number covers both directions and is nearly twice the loss of one. Used as
    it is, it leaves a margin for bursts and for the few probes it rests on.
    """
    return math.ceil(RATIO_STEPS * min(MAX_RATIO, 2 * loss_pct / 100)) / RATIO_STEPS


class AdaptiveParity:
    """Lets the parity follow the measured loss.

    It rises at most once a second. It falls when less was enough for
    ``LOWER_AFTER_NS``, and then to the most that was needed in that time.
    """

    def __init__(self, encoder: ProtectedEncoder) -> None:
        self._encoder = encoder
        self._first_ns: int | None = None
        self._changed_ns: int | None = None
        self._measured = False
        self._less_since_ns: int | None = None
        self._most_needed = 0.0

    def on_loss(self, loss_pct: float, now_ns: int) -> None:
        """Take one measurement; one that comes too soon or is no number is ignored."""
        if not math.isfinite(loss_pct) or loss_pct < 0:
            return
        if self._first_ns is None:
            self._first_ns = now_ns
        if not self._measured and not elapsed(now_ns, self._first_ns, FIRST_REPORTS_NS):
            return
        ratio = ratio_for_loss(loss_pct)
        # What it starts with is a guess, so the first measurement replaces it.
        if self._measured and ratio < self._encoder.ratio:
            if self._less_since_ns is None:
                self._less_since_ns, self._most_needed = now_ns, ratio
            self._most_needed = max(self._most_needed, ratio)
            if not elapsed(now_ns, self._less_since_ns, LOWER_AFTER_NS):
                return
            ratio = self._most_needed
        self._less_since_ns = None
        if self._changed_ns is not None and not elapsed(now_ns, self._changed_ns, RATIO_PERIOD_NS):
            return
        self._measured = True
        if ratio != self._encoder.ratio:
            self._encoder.set_ratio(ratio)
            self._changed_ns = now_ns


def is_possible(shard: Any) -> bool:
    """Whether the numbers of a shard make sense; anyone can publish the defaults."""
    k, m = int(shard.k), int(shard.m)
    return k >= 1 and int(shard.shard_index) < k + m and int(shard.frame_bytes) >= 1


class ShardedFrame:
    """One frame and the shards of it that arrived so far."""

    def __init__(self, shard: Any, t_ns: int) -> None:
        self.header = _header(shard)
        self.frame_seq = int(shard.frame_seq)
        self.t_sent_ns = int(shard.t_sent_ns)
        self.codec, self.k, self.m, self.frame_bytes = self.header
        self.data: bytes | None = None
        self.released = False
        self._shards: dict[int, bytes] = {}
        self.first_ns = t_ns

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
        return elapsed(now_ns, self.first_ns, DEADLINE_NS)

    def settled(self, now_ns: int) -> bool:
        """True once ``shards_rx`` cannot change any more."""
        return len(self._shards) == self.k + self.m or self.expired(now_ns)


def _header(shard: Any) -> tuple[str, int, int, int]:
    return str(shard.codec) or "h264", int(shard.k), int(shard.m), int(shard.frame_bytes)


class ShardAssembler:
    """Rebuilds frames and hands them out once each, in ``frame_seq`` order."""

    def __init__(self) -> None:
        self._frames: dict[int, ShardedFrame] = {}
        # The newest frame handed out or given up.
        self._last_seq: int | None = None
        self._last_sent_ns = 0

    def on_shard(self, shard: Any, t_ns: int) -> list[ShardedFrame]:
        """Take one received shard; return the frames that are ready now."""
        frame_seq = int(shard.frame_seq)
        if self._last_seq is not None and is_restart(
            self._last_seq, self._last_sent_ns, frame_seq, int(shard.t_sent_ns)
        ):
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
                self._last_seq, self._last_sent_ns = frame_seq, frame.t_sent_ns
                if frame.data is not None:
                    frame.released = True
                    ready.append(frame)
            if frame.settled(now_ns) or not frame.released:
                del self._frames[frame_seq]
        return ready


class _Arrived:
    """Which shards of one sending of a frame arrived."""

    def __init__(self, count: int, t_ns: int) -> None:
        self.count = count
        self.indices: set[int] = set()
        self.first_ns = t_ns

    def settled(self, now_ns: int) -> bool:
        return len(self.indices) == self.count or elapsed(now_ns, self.first_ns, DEADLINE_NS)


class ShardLoss:
    """The share of shards lost on the way, whether or not parity made up for it.

    A frame counts once all its shards are there or its deadline has passed. A
    frame of which nothing arrived is known only by its missing number and
    counts with as many shards as the other frames have (their median). A copy
    counts by itself, but not one of which nothing arrived.
    """

    def __init__(self, window_s: float = DEFAULT_REPORT_WINDOW_S) -> None:
        self._window_ns = int(window_s * 1e9)
        self.clear()

    def clear(self) -> None:
        """Start again; nothing is known until the next shard."""
        self._frames: dict[tuple[int, int], _Arrived] = {}  # by number and send time
        self._newest: tuple[int, int] | None = None

    def note(self, shard: Any, t_ns: int) -> None:
        key = (int(shard.frame_seq), int(shard.t_sent_ns))
        if self._newest is not None and is_restart(*self._newest, *key):
            self.clear()
        self._newest = key if self._newest is None else max(self._newest, key)
        self._frames = {
            k: frame
            for k, frame in self._frames.items()
            if abs(t_ns - frame.first_ns) <= self._window_ns
        }
        count = int(shard.k) + int(shard.m)
        frame = self._frames.setdefault(key, _Arrived(count, t_ns))
        if int(shard.shard_index) < frame.count:
            frame.indices.add(int(shard.shard_index))

    def percent(self, now_ns: int, paused: bool = False) -> float:
        """Percent lost in the window, or NaN when that is not known."""
        frames = {
            key: frame
            for key, frame in self._frames.items()
            if abs(now_ns - frame.first_ns) <= self._window_ns
        }
        if not frames:
            return math.nan if self._newest is None or paused else 100.0
        settled = [frame for frame in frames.values() if frame.settled(now_ns)]
        if not settled:
            return math.nan
        numbers = {frame_seq for frame_seq, _ in frames}
        missing = max(numbers) - min(numbers) + 1 - len(numbers)
        sent = sum(frame.count for frame in settled)
        sent += missing * statistics.median_low(frame.count for frame in settled)
        return 100.0 * (1 - sum(len(frame.indices) for frame in settled) / sent)
