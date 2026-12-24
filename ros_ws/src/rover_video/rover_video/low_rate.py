"""A shorter keyframe interval while the target bitrate is low.

A lost frame freezes the picture until the next keyframe. At a low target the
stream usually crosses a bad link, so losses are frequent and the normal
interval keeps the picture frozen for long. This module decides when a shorter
interval applies and which input frames have to be keyframes to keep it.

Both halves are free of ROS and GStreamer, so they can be tested without
either. The pipeline turns a due frame into a request to the encoder.
"""

from __future__ import annotations

# The normal interval returns only above the threshold by more than this, so a
# target that hovers around the threshold does not switch back and forth.
HYSTERESIS_PERCENT = 10


class LowRateInterval:
    """Chooses between the encoder's own keyframe interval and a shorter one.

    ``interval`` is ``key_int`` from the moment the target is at or below
    ``max_kbps`` until it is more than 10 % above it, and 0 (the encoder's own
    interval) otherwise. Either setting at 0 disables the short interval.

    ``update`` is called where the bitrate changes; the streaming thread only
    reads ``interval``, a single attribute, so no lock is needed.
    """

    def __init__(self, key_int: int = 0, max_kbps: int = 0) -> None:
        if key_int < 0:
            raise ValueError("low_rate_key_int must not be negative")
        if max_kbps < 0:
            raise ValueError("low_rate_kbps must not be negative")
        self.key_int = int(key_int)
        self.max_kbps = int(max_kbps)
        self.interval = 0

    @property
    def enabled(self) -> bool:
        return self.key_int > 0 and self.max_kbps > 0

    def update(self, bitrate_kbps: int) -> None:
        """Take the current target bitrate into account."""
        if not self.enabled:
            return
        if bitrate_kbps <= self.max_kbps:
            self.interval = self.key_int
        elif bitrate_kbps * 100 > self.max_kbps * (100 + HYSTERESIS_PERCENT):
            self.interval = 0


class KeyframeCounter:
    """Counts encoder input frames since the last keyframe it asked for.

    Keyframes from other causes (the encoder's own interval, a receiver's
    request) are not counted. They can only make the next one early, whereas
    learning about them from the encoder's output could make it late: x265
    with frame threads delivers a frame several inputs after it went in.
    """

    def __init__(self) -> None:
        # The first frame of a stream is a keyframe without being asked for.
        self._since_keyframe = -1

    def keyframe_due(self, interval: int) -> bool:
        """Count one input frame; True when it has to be a keyframe.

        ``interval`` 0 means the encoder's own interval: nothing is due.
        """
        self._since_keyframe += 1
        if interval < 1 or self._since_keyframe < interval:
            return False
        self._since_keyframe = 0
        return True
