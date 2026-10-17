"""Displayability of received video frames (FR-1.11).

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
"""

from __future__ import annotations


class DisplayableTracker:
    """Running displayability decision for a stream of received frames."""

    def __init__(self) -> None:
        self._last_seq: int | None = None
        self._gap_since_keyframe = True

    @property
    def last_seq(self) -> int | None:
        return self._last_seq

    @property
    def gap_since_keyframe(self) -> bool:
        """True while frames are being suppressed after a gap."""
        return self._gap_since_keyframe

    def update(self, frame_seq: int, keyframe: bool, decode_ok: bool) -> bool:
        """Feed one received frame and return whether it is displayable."""
        frame_seq = int(frame_seq)
        if self._last_seq is not None and frame_seq <= self._last_seq:
            return False

        if self._last_seq is not None and frame_seq > self._last_seq + 1:
            self._gap_since_keyframe = True
        if keyframe:
            self._gap_since_keyframe = False
        self._last_seq = frame_seq
        return bool(decode_ok) and not self._gap_since_keyframe
