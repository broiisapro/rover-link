"""Latest-command filter implementing the 300 ms staleness rule.

Pure, clock-injected and ROS-free so the rule is unit-testable. The receiver
records ``stale`` on every command; this filter is what the simulator uses to
decide acting on it: a command whose ``t_sent_ns`` is more than the threshold
in the past is discarded and counted, anything else becomes the new command.

Three more are refused. One sent before the last one was overtaken on the way.
The send time decides that, because a restarted driver counts from zero again.
One sent well in the future means that the two clocks differ, and then the age of
a command says nothing: an old one could look fresh. One with an impossible
velocity (``limits.py``) also ends the command before it.

An accepted command drives the rover for a limited time only. Heartbeats can keep
arriving while commands don't, and a rover that nobody steers must stand still.
"""

from __future__ import annotations

from dataclasses import dataclass

from rover_sim.limits import is_possible

STALE_THRESHOLD_NS = 300_000_000
DEFAULT_TIMEOUT_NS = 500_000_000
#: Clocks kept by NTP or PTP agree far better than this.
MAX_AHEAD_NS = 100_000_000


@dataclass
class CommandFilter:
    """The latest accepted command plus acceptance statistics."""

    threshold_ns: int = STALE_THRESHOLD_NS
    #: How long after its sending a command drives; 0 means without limit.
    timeout_ns: int = DEFAULT_TIMEOUT_NS
    since_ns: int = 0
    #: Commands sent earlier are refused: they are from before control was given back.
    not_before_ns: int = 0
    #: When the newest command so far was sent, also if its velocity was impossible.
    newest_sent_ns: int = 0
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
        if now_ns - t_sent_ns > self.threshold_ns or t_sent_ns < self.not_before_ns:
            self.discarded += 1
            return False
        if t_sent_ns - now_ns > MAX_AHEAD_NS:
            self.discarded += 1
            return False
        # A newest command from the future means that the clock was set back since:
        # its time says nothing then, and waiting for it could take hours.
        if t_sent_ns < self.newest_sent_ns <= now_ns + MAX_AHEAD_NS:
            self.discarded += 1
            return False
        self.newest_sent_ns = t_sent_ns
        if not is_possible(linear_x, angular_z):
            self.discarded += 1
            self.linear_x = self.angular_z = 0.0
            return False
        self.linear_x = linear_x
        self.angular_z = angular_z
        # A sender whose clock runs ahead must not get a longer-lived command.
        self.since_ns = min(t_sent_ns, now_ns)
        self.last_seq = seq
        self.accepted += 1
        return True

    def velocity(self, now_ns: int) -> tuple[float, float]:
        """The (linear, angular) velocity asked for now; zero once it expired."""
        # A negative age means the clock was set back: the real age is unknown.
        if self.timeout_ns > 0 and not 0 <= now_ns - self.since_ns <= self.timeout_ns:
            return (0.0, 0.0)
        return (self.linear_x, self.angular_z)
