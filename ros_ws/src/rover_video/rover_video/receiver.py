"""Pure receive-side video accounting for the receiver node.

This module has no ROS or GStreamer dependency: the node feeds it the frames
it receives and completes, and it returns the ``video_rx.jsonl`` records, the
running stall state and the ``ReceiverReport`` numbers. Keeping the logic
here lets synthetic streams exercise gaps, loss and keyframe recovery without
a graph or a decoder.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from itertools import pairwise

from rover_video.clock import was_set_back
from rover_video.displayable import DisplayableTracker
from rover_video.stall import StallStats, StallTracker

DEFAULT_REPORT_WINDOW_S = 2.0
# Right after the first frame the rate would be one frame over a few
# milliseconds, and the governor takes the rate for proof of capacity.
MIN_REPORT_WINDOW_S = 0.5
# The first frame can't be missed before it had the time to arrive as a whole.
FIRST_FRAME_NS = 3 * 1_000_000_000 // 15

# An encoder that restarts counts from 1 again. A second copy has an old number
# too, but was sent within half a frame interval of the original. The numbers
# alone decide when the rover's clock was set back.
RESTART_GAP_NS = 500_000_000
RESTART_FRAMES = 30
# A frame sent this long after the one before it is not trusted to build on it,
# even with the next number: an encoder that restarts can continue the count by
# chance. A stream that was paused on purpose comes back with a keyframe anyway.
BREAK_GAP_NS = 1_000_000_000


def is_restart(last_seq: int, last_sent_ns: int, frame_seq: int, t_sent_ns: int) -> bool:
    """Whether a frame after ``last_seq`` comes from an encoder that started again.

    Not noticed when the first frame that arrives has a higher number than the
    last one before the restart. That looks like a gap, or like the next frame,
    which is what :meth:`DuplicateFilter.is_after_break` is for.
    """
    back = last_seq - frame_seq
    return back > RESTART_FRAMES or (back >= 0 and t_sent_ns - last_sent_ns > RESTART_GAP_NS)


@dataclass(frozen=True)
class FrameRecord:
    """One line of ``video_rx.jsonl``."""

    frame_seq: int
    t_recv_ns: int
    t_decoded_ns: int | None
    decode_ok: bool
    displayable: bool
    keyframe: bool
    stream: str = "full"

    def to_json(self) -> dict:
        return {
            "frame_seq": self.frame_seq,
            "t_recv_ns": self.t_recv_ns,
            "t_decoded_ns": self.t_decoded_ns,
            "decode_ok": self.decode_ok,
            "displayable": self.displayable,
            "keyframe": self.keyframe,
            "stream": self.stream,
        }


@dataclass(frozen=True)
class ReceiverReportValues:
    """The fields of one ``ReceiverReport`` message."""

    window_s: float
    video_rx_kbps: float
    total_rx_kbps: float
    frame_loss_pct: float
    max_gap_ms: float


class ReceiverStats:
    """Sliding-window receive statistics behind ``ReceiverReport``.

    ``frame_loss_pct`` comes from ``frame_seq`` gaps among the frames received
    in the window (frames the encoder sent but the receiver never saw); it is
    not inferred from the nominal 15 fps, so a slow encoder is not counted as
    loss. A duplicate copy of a frame does not change it, while every received
    byte (duplicate included) counts in ``video_rx_kbps`` so the governor sees
    the real load. With no frame in the window the percentage is 100 once any
    frame has ever arrived, and 0 before the stream starts. ``max_gap_ms`` is
    the largest interval between consecutive unique receipts inside the
    window, anchored by the last receipt before it. When a frame comes as
    shards, ``note_bytes`` counts every shard on arrival, parity, copies and
    shards of lost frames included, and the rebuilt frame adds no bytes of its
    own. The receiver subscribes
    only to video frames, so ``total_rx_kbps`` counts the same bytes as
    ``video_rx_kbps``. When the clock is set back, the window starts again.
    """

    def __init__(self, window_s: float = DEFAULT_REPORT_WINDOW_S) -> None:
        if window_s <= 0:
            raise ValueError("window_s must be positive")
        self._window_s = window_s
        self._window_ns = int(window_s * 1e9)
        self._frames: deque[tuple[int, int, int]] = deque()  # (t_recv_ns, seq, bytes)
        self._loose_bytes: deque[tuple[int, int]] = deque()  # (t_recv_ns, bytes)
        self._first_t_ns: int | None = None
        self._newest_ns: int | None = None
        self._paused_ns: int | None = None

    def restart(self, since_ns: int) -> None:
        """Forget the frames of an encoder that restarted, and what it sent before."""
        self._frames.clear()
        self._loose_bytes = deque(entry for entry in self._loose_bytes if entry[0] >= since_ns)
        self._first_t_ns = since_ns if self._loose_bytes else None

    def _check_clock(self, now_ns: int) -> None:
        if was_set_back(now_ns, self._newest_ns):
            self._frames.clear()
            self._loose_bytes.clear()
            self._first_t_ns = self._newest_ns = self._paused_ns = None

    def note_frame(self, frame_seq: int, t_recv_ns: int, nbytes: int) -> None:
        frame_seq = int(frame_seq)
        t_recv_ns = int(t_recv_ns)
        self._note_first(t_recv_ns)
        self._frames.append((t_recv_ns, frame_seq, int(nbytes)))
        self._prune(t_recv_ns)

    def note_bytes(self, t_recv_ns: int, nbytes: int) -> None:
        """Count received bytes that are not, or not yet, a whole frame."""
        self._note_first(t_recv_ns)
        self._loose_bytes.append((t_recv_ns, nbytes))
        while self._loose_bytes[0][0] < t_recv_ns - self._window_ns:
            self._loose_bytes.popleft()

    def _note_first(self, t_recv_ns: int) -> None:
        self._check_clock(t_recv_ns)
        self._newest_ns = t_recv_ns
        if self._first_t_ns is None or t_recv_ns < self._first_t_ns:
            self._first_t_ns = t_recv_ns

    def _prune(self, now_ns: int) -> None:
        cutoff = now_ns - self._window_ns
        while len(self._frames) > 1 and self._frames[1][0] < cutoff:
            self._frames.popleft()

    def report(self, now_ns: int, paused: bool = False) -> ReceiverReportValues:
        """The numbers for now; without a frame, a paused stream has lost nothing."""
        now_ns = int(now_ns)
        self._check_clock(now_ns)
        if paused:
            self._paused_ns = now_ns
        if self._first_t_ns is None or now_ns <= self._first_t_ns:
            return ReceiverReportValues(0.0, 0.0, 0.0, 0.0, 0.0)

        window_start = now_ns - self._window_ns
        running_s = (now_ns - self._first_t_ns) / 1e9
        window_s = min(self._window_s, max(MIN_REPORT_WINDOW_S, running_s))

        # First receipt wins for duplicates (loss percent and gap timing).
        seen: dict[int, tuple[int, int]] = {}
        for t_recv_ns, frame_seq, nbytes in self._frames:
            if t_recv_ns >= window_start and frame_seq not in seen:
                seen[frame_seq] = (t_recv_ns, nbytes)
        anchor_t_ns = max((t for t, _, _ in self._frames if t < window_start), default=None)

        # Every received byte counts, including a duplicate copy of a frame:
        # the governor must see the real load the stream puts
        # on the link, not the unique-frame rate.
        rx_bytes = sum(
            nbytes for t_recv_ns, _seq, nbytes in self._frames if t_recv_ns >= window_start
        ) + sum(nbytes for t_recv_ns, nbytes in self._loose_bytes if t_recv_ns >= window_start)
        rx_kbps = rx_bytes * 8 / 1000 / window_s

        if seen:
            seqs = list(seen)
            expected = max(seqs) - min(seqs) + 1
            loss_pct = 100.0 * max(0, expected - len(seqs)) / expected
        else:
            starting = not self._frames and now_ns - self._first_t_ns < FIRST_FRAME_NS
            loss_pct = 0.0 if paused or starting else 100.0

        receipts = sorted(t for t, _ in seen.values())
        if anchor_t_ns is not None:
            receipts.insert(0, anchor_t_ns)
        # A pause is not a gap: nothing was sent in it.
        paused_ns = self._paused_ns
        gaps = (
            after - before
            for before, after in pairwise(receipts)
            if paused_ns is None or not before <= paused_ns < after
        )
        max_gap_ms = max(gaps, default=0) / 1e6

        return ReceiverReportValues(
            window_s=window_s,
            video_rx_kbps=rx_kbps,
            total_rx_kbps=rx_kbps,
            frame_loss_pct=loss_pct,
            max_gap_ms=max_gap_ms,
        )


class DuplicateFilter:
    """Keep the first copy of each ``frame_seq`` and drop the rest.

    The encoder can publish a frame twice while the target is small, so the
    receiver must not feed the copy to the decoder: a second decode of the
    same access unit would add an extra ``video_rx`` record at a 33 ms
    spacing, which would fake displayable frames and hide stalls. Send order
    is monotonic on this link, so any seq at or below the highest seen is a
    duplicate or a stale reordering and is ignored.
    """

    def __init__(self) -> None:
        self._highest: int | None = None
        self._highest_sent_ns = 0
        self.duplicates = 0

    @property
    def highest(self) -> int | None:
        return self._highest

    def is_new(self, frame_seq: int, t_sent_ns: int) -> bool:
        seq = int(frame_seq)
        if self._highest is not None and seq <= self._highest:
            self.duplicates += 1
            return False
        self._highest = seq
        self._highest_sent_ns = int(t_sent_ns)
        return True

    def is_restart(self, frame_seq: int, t_sent_ns: int) -> bool:
        """True when an old number can't be a copy."""
        return self._highest is not None and is_restart(
            self._highest, self._highest_sent_ns, int(frame_seq), int(t_sent_ns)
        )

    def is_after_break(self, frame_seq: int, t_sent_ns: int) -> bool:
        """True when the next number comes too late to be sure it is the next frame."""
        return (
            self._highest is not None
            and int(frame_seq) == self._highest + 1
            and int(t_sent_ns) - self._highest_sent_ns > BREAK_GAP_NS
        )


class ReceiverCore:
    """Displayability and stall accounting over completed frames.

    Frames are completed in ``frame_seq`` order: a frame that decoded is
    completed when its buffer comes out, and a frame that never decoded is
    completed when a later frame decodes or after the node's pending timeout.
    The stall tracker is fed the receive time, matching the harness metrics
    (``metrics.stall_stats`` windows by ``t_recv_ns``).
    """

    def __init__(self, fps: float = 15.0, window_s: float = 10.0, stream: str = "full") -> None:
        self._stream = stream
        self._displayable = DisplayableTracker()
        self._stall = StallTracker(fps=fps, window_s=window_s)

    def on_completed(
        self,
        frame_seq: int,
        t_recv_ns: int,
        keyframe: bool,
        decode_ok: bool,
        t_decoded_ns: int | None,
        recovery_frame_cnt: int | None = None,
        after_break: bool = False,
    ) -> FrameRecord:
        displayable = self._displayable.update(
            frame_seq, keyframe, decode_ok, recovery_frame_cnt, after_break
        )
        self._stall.add_frame(t_recv_ns, displayable)
        return FrameRecord(
            frame_seq=int(frame_seq),
            t_recv_ns=int(t_recv_ns),
            t_decoded_ns=None if t_decoded_ns is None else int(t_decoded_ns),
            decode_ok=bool(decode_ok),
            displayable=bool(displayable),
            keyframe=bool(keyframe),
            stream=self._stream,
        )

    def restart(self) -> None:
        """Expect new frame numbers; the stall clock keeps running."""
        self._displayable = DisplayableTracker()

    def stats(self, now_ns: int) -> StallStats:
        return self._stall.stats(now_ns)
