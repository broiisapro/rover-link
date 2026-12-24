"""What changes in the encoder while the target bitrate is low.

A lost frame freezes the picture until the next keyframe. At a low target the
stream usually crosses a bad link, so losses are frequent and the normal
interval keeps the picture frozen for long. A shorter interval helps. A smaller
picture gives each pixel more bits and makes keyframes smaller; the other
frames stay as large, because the encoder fills the target at any size. This
module decides when either applies and which input frames have to be keyframes.

It is free of ROS and GStreamer, so it can be tested without either. The
pipeline carries the decisions out.
"""

from __future__ import annotations

# The normal settings return only above the threshold by more than this, so small
# changes around it don't switch. The governor's own steps are larger (up 200
# kbit/s, down 15 %): near the threshold those still switch back and forth.
HYSTERESIS_PERCENT = 10


class LowRateSwitch:
    """On from a target at or below ``max_kbps`` to more than 10 % above it.

    ``max_kbps`` 0 keeps it off. ``update`` is called where the bitrate
    changes; the streaming thread only reads ``active``, a single attribute,
    so no lock is needed.
    """

    def __init__(self, max_kbps: int) -> None:
        self.max_kbps = int(max_kbps)
        self.active = False

    def update(self, bitrate_kbps: int) -> None:
        if bitrate_kbps <= self.max_kbps:
            self.active = True
        elif bitrate_kbps * 100 > self.max_kbps * (100 + HYSTERESIS_PERCENT):
            self.active = False


class LowRateInterval:
    """Chooses between the encoder's own keyframe interval and a shorter one.

    ``interval`` is ``key_int`` from the moment the target is at or below
    ``max_kbps`` until it is more than 10 % above it, and 0 (the encoder's own
    interval) otherwise. Either setting at 0 disables the short interval.
    """

    def __init__(self, key_int: int = 0, max_kbps: int = 0) -> None:
        if key_int < 0:
            raise ValueError("low_rate_key_int must not be negative")
        if max_kbps < 0:
            raise ValueError("low_rate_kbps must not be negative")
        self.key_int = int(key_int)
        self._switch = LowRateSwitch(max_kbps)

    @property
    def max_kbps(self) -> int:
        return self._switch.max_kbps

    @property
    def interval(self) -> int:
        return self.key_int if self._switch.active else 0

    @property
    def enabled(self) -> bool:
        return self.key_int > 0 and self.max_kbps > 0

    def update(self, bitrate_kbps: int) -> None:
        """Take the current target bitrate into account."""
        self._switch.update(bitrate_kbps)


class SmallPicture:
    """Chooses between the full picture size and a smaller one.

    The small size applies from a target at or below ``max_kbps`` until it is
    more than 10 % above it. ``max_kbps`` 0 turns this off.
    """

    def __init__(self, max_kbps: int = 0, width: int = 320, height: int = 240) -> None:
        if max_kbps < 0:
            raise ValueError("low_res_kbps must not be negative")
        # The encoders take colour at half the resolution, so sides are even.
        for name, side in (("low_res_width", width), ("low_res_height", height)):
            if side < 2 or side % 2:
                raise ValueError(f"{name} must be a positive even number")
        self.width = int(width)
        self.height = int(height)
        self._switch = LowRateSwitch(max_kbps)

    @property
    def max_kbps(self) -> int:
        return self._switch.max_kbps

    @property
    def enabled(self) -> bool:
        return self.max_kbps > 0

    def update(self, bitrate_kbps: int) -> None:
        """Take the current target bitrate into account."""
        self._switch.update(bitrate_kbps)

    def size(self, full: tuple[int, int]) -> tuple[int, int]:
        """The (width, height) to encode at, given the full size."""
        return (self.width, self.height) if self._switch.active else full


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
