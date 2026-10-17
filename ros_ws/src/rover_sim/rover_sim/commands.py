"""Latest-command filter implementing the 300 ms staleness rule of FR-1.5.

Pure, clock-injected and ROS-free so the rule is unit-testable. The receiver
records ``stale`` on every command; this filter is what the simulator uses to
decide acting on it: a command whose ``t_sent_ns`` is more than the threshold
in the past is discarded and counted, anything else becomes the new command.
"""

from __future__ import annotations

from dataclasses import dataclass

STALE_THRESHOLD_NS = 300_000_000


@dataclass
class CommandFilter:
    """The latest accepted command plus acceptance statistics."""

    threshold_ns: int = STALE_THRESHOLD_NS
    linear_x: float = 0.0
    angular_z: float = 0.0
    last_seq: int = -1
    accepted: int = 0
    discarded: int = 0

    def offer(
        self,
        *,
        now_ns: int,
        seq: int,
        t_sent_ns: int,
        linear_x: float,
        angular_z: float,
    ) -> bool:
        """Offer a command; accept it and return True when it is fresh.

        A command is stale when ``now_ns - t_sent_ns`` exceeds the threshold,
        so a command exactly at the threshold is still accepted.
        """
        if now_ns - t_sent_ns > self.threshold_ns:
            self.discarded += 1
            return False
        self.linear_x = linear_x
        self.angular_z = angular_z
        self.last_seq = seq
        self.accepted += 1
        return True
