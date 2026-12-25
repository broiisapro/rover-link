"""Displayability of received video frames.

A frame is displayable only if it decoded without error **and** no
``frame_seq`` gap has occurred since the last keyframe received. After any
gap, frames stay non-displayable until the next keyframe, so a decoder that
conceals a lost reference frame can never make corrupt output count as
delivered.

The tracker is deliberately strict at the start: nothing is displayable until
a keyframe anchors the stream, because a decoder joining mid-stream has no
reference for the frames it receives before one.

Duplicates and out-of-order frames (``frame_seq`` not greater than the last
seen) are ignored: they are never displayable and they do not change the gap
state. A keyframe that fails to decode still ends the suppression, exactly as
the requirement is written ("until the next keyframe received"); the frames
after it are displayable only if they decode cleanly themselves, which is why
the receiver's ``decode_ok`` decision has to be honest about decoder errors
and warnings.

Consecutive numbers do not always mean an unbroken stream. When the encoder or
the decoder was started again, the caller says so with ``after_break``, and the
frame counts like the first one after a gap.

A stream with intra refresh has no later keyframe to wait for. There a whole
refresh cycle ends the suppression: one whose start was received after the gap
and of which every frame arrived and decoded. The encoder announces at the
start how many frames later the picture is complete (``recovery_frame_cnt``);
that frame is the first displayable one. A cycle already running at the gap
does not count, because the part of the picture it had refreshed was then
predicted from the lost frame. Another gap or a failed frame means waiting for
the next start, even when the failed frame came without a gap: later frames are
built on it. A decoder may call the frames in between clean, so its word is
not enough.
"""

from __future__ import annotations


class DisplayableTracker:
    """Running displayability decision for a stream of received frames."""

    def __init__(self) -> None:
        self._last_seq: int | None = None
        self._gap_since_keyframe = True
        # Frames until the running refresh cycle completes; None without one.
        self._refresh_left: int | None = None
        # The stream has refresh cycles, so no keyframe will repair a picture.
        self._refreshing = False
        self._failed_since_repair = False

    @property
    def last_seq(self) -> int | None:
        return self._last_seq

    @property
    def gap_since_keyframe(self) -> bool:
        """True while frames are being suppressed after a gap."""
        return self._gap_since_keyframe

    def update(
        self,
        frame_seq: int,
        keyframe: bool,
        decode_ok: bool,
        recovery_frame_cnt: int | None = None,
        after_break: bool = False,
    ) -> bool:
        """Feed one received frame and return whether it is displayable.

        ``recovery_frame_cnt`` is set on a frame that starts a refresh cycle.
        ``after_break`` says that the frames before this one are no reference
        for it, although no number is missing.
        """
        frame_seq = int(frame_seq)
        if self._last_seq is not None and frame_seq <= self._last_seq:
            return False

        gap = self._last_seq is not None and frame_seq > self._last_seq + 1
        if gap or after_break:
            self._gap_since_keyframe = True
            self._refresh_left = None
        if keyframe:
            self._gap_since_keyframe = False
            self._failed_since_repair = False
        self._refreshing |= recovery_frame_cnt is not None
        self._failed_since_repair |= not decode_ok
        if self._refreshing and self._failed_since_repair:
            self._gap_since_keyframe = True
            self._refresh_left = None
            self._failed_since_repair = False
        if self._gap_since_keyframe:
            self._follow_refresh(decode_ok, recovery_frame_cnt)
        self._last_seq = frame_seq
        return bool(decode_ok) and not self._gap_since_keyframe

    def _follow_refresh(self, decode_ok: bool, recovery_frame_cnt: int | None) -> None:
        if not decode_ok:
            return
        if recovery_frame_cnt is not None:
            self._refresh_left = recovery_frame_cnt
        elif self._refresh_left is not None:
            self._refresh_left -= 1
        if self._refresh_left == 0:
            self._gap_since_keyframe = False
