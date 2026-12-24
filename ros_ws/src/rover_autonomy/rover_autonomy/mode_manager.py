"""Who drives the rover while the link is good, bad, or back again (FR-3.2).

::

    TELEOP -> LINK_DEGRADED -> AUTONOMY_RETURN -> AUTONOMY_HOLD -> TELEOP
      ^            |     \\----------------------------^   |
      \\-----------/                (no breadcrumb)       (operator resumes)

- The link counts as lost when the rover's failsafe trips, or when the base
  has answered none of the rover's probes for 2.5 s. The second catches a link
  that fails on the way back only: the rover still hears the base, but the
  operator sees nothing.
- Breadcrumbs dropped after the last answered probe was sent are taken back:
  nothing proves that the link still worked there.
- A link that answers again within 2 s goes back to the operator by itself.
  After 2 s of blackout the rover drives to its newest breadcrumb, or holds
  if it has none. It also holds while heartbeats still arrive: then only the
  way back is broken, or just the probes are, and the operator can stop it.
- From then on only the operator ends autonomy, with a resume that was sent
  after the link came back and arrives when it has been healthy for 2 s. One
  that took more than 4 s to arrive, or comes from the future, is refused.
- A manager that was started again holds until the operator resumes. It doesn't
  know what happened before.
- The operator's e-stop turns a return into a hold.

Pure and ROS-free. Times are the rover's clock in ns; a resume also carries
the base's, compared the same way as the age of a command is.
"""

from __future__ import annotations

from dataclasses import dataclass

from rover_autonomy.breadcrumbs import Breadcrumb, BreadcrumbTrail

TELEOP = "TELEOP"
DEGRADED = "LINK_DEGRADED"
HOLD = "AUTONOMY_HOLD"
RETURN = "AUTONOMY_RETURN"

# RoverState.estop_state
ARMED = 0
LINK_LOSS = 1
OPERATOR = 2

BLACKOUT_NS = 2_000_000_000
HEALTHY_NS = 2_000_000_000
#: Probes go out 10 times a second. Ten missing answers in a row happen about
#: once in 90 tries at 40 % loss each way, and practically never at 20 %.
ANSWER_GAP_NS = 1_000_000_000
#: Without an answer for this long, the link is lost even if heartbeats arrive.
SILENCE_NS = 2_500_000_000
#: An answer that took longer says nothing about the link now.
MAX_ROUND_TRIP_NS = 2_000_000_000
#: resume_node tells the operator after 5 s that a resume failed. One that hung
#: on the way for longer must not hand over control after that.
MAX_RESUME_AGE_NS = 4_000_000_000
#: Clocks that differ by more than this make the age of a resume meaningless.
MAX_AHEAD_NS = 100_000_000
#: Updates come 10 times a second. After a longer gap the computer was paused, and
#: answers may be waiting that would show a working link.
PAUSE_NS = 1_000_000_000
#: Link quality comes twice a second; older values don't make a breadcrumb.
MAX_QUALITY_AGE_NS = 1_500_000_000


@dataclass(frozen=True)
class ModeChange:
    """A new mode, why, and where to if the rover drives itself."""

    t_ns: int
    mode: str
    reason: str
    target: tuple[float, float] | None


class ModeManager:
    """The state machine. Feed it everything, then read ``mode`` and ``drain()``."""

    def __init__(
        self,
        blackout_ns: int = BLACKOUT_NS,
        healthy_ns: int = HEALTHY_NS,
        *,
        restarted: bool = False,
    ) -> None:
        self._restarted = restarted
        self._updated_ns = 0
        self._blackout_ns = blackout_ns
        self._healthy_ns = healthy_ns
        self._trail = BreadcrumbTrail()
        self._mode = TELEOP
        self._since_ns = 0
        self._target: tuple[float, float] | None = None
        self._changes: list[ModeChange] = []
        self._started = False
        self._estop_state = LINK_LOSS
        self._answer_ns: int | None = None
        self._proven_ns = 0  # when the newest answered probe was sent
        self._healthy_since_ns: int | None = None
        self._was_healthy = False
        self._quality: tuple[int, float, float] | None = None

    @property
    def mode(self) -> str:
        return self._mode

    @property
    def target(self) -> tuple[float, float] | None:
        """Where the rover is driving itself, or None."""
        return self._target

    @property
    def healthy_s(self) -> float:
        """How long the link must be healthy before a resume counts."""
        return self._healthy_ns / 1e9

    def drain(self) -> list[ModeChange]:
        """The changes since the last call, oldest first."""
        changes, self._changes = self._changes, []
        return changes

    def on_echo(self, now_ns: int, t_sent_ns: int) -> None:
        """The base answered a probe that the rover sent at ``t_sent_ns``."""
        if now_ns - t_sent_ns > MAX_ROUND_TRIP_NS:
            return
        if not self._answered(now_ns):
            self._healthy_since_ns = None
        self._answer_ns = now_ns
        self._proven_ns = max(self._proven_ns, t_sent_ns)
        self.update(now_ns)

    def on_quality(self, now_ns: int, rssi_dbm: float, probe_loss_pct: float) -> None:
        """The rover's own measurement of the link."""
        self._quality = (now_ns, rssi_dbm, probe_loss_pct)

    def on_rover_state(
        self, now_ns: int, estop_state: int, x: float, y: float
    ) -> Breadcrumb | None:
        """Where the rover is and whether its failsafe holds; returns a new crumb."""
        self._estop_state = estop_state
        self.update(now_ns)
        if self._mode != TELEOP or self._healthy_since_ns is None or self._quality is None:
            return None
        measured_ns, rssi_dbm, probe_loss_pct = self._quality
        if now_ns - measured_ns >= MAX_QUALITY_AGE_NS:
            return None
        return self._trail.offer(
            t_ns=now_ns, x=x, y=y, rssi_dbm=rssi_dbm, probe_loss_pct=probe_loss_pct
        )

    def on_resume(self, now_ns: int, t_sent_ns: int, operator: str) -> bool:
        """The operator wants control back; True if they get it.

        A refused resume is forgotten. Kept, it would hand over control at a
        moment the operator didn't choose.
        """
        self.update(now_ns)
        since_ns = self._healthy_since_ns
        if self._mode not in (HOLD, RETURN) or since_ns is None:
            return False
        if t_sent_ns < since_ns or now_ns - since_ns < self._healthy_ns:
            return False
        if not -MAX_AHEAD_NS <= now_ns - t_sent_ns <= MAX_RESUME_AGE_NS:
            return False
        self._enter(now_ns, TELEOP, f"resumed by {operator}" if operator else "resumed")
        return True

    def on_return_finished(self, now_ns: int, reached: bool, why: str) -> None:
        """Navigation ended: at the breadcrumb, or not."""
        if self._mode == RETURN:
            self._enter(now_ns, HOLD, "arrived" if reached else f"return failed: {why}")

    def update(self, now_ns: int) -> None:
        """Apply what time alone changes; call it at least 10 times a second."""
        if not self._started:
            self._started = True
            self._updated_ns = now_ns
            if self._restarted:
                self._enter(now_ns, HOLD, "restarted")
            else:
                self._enter(now_ns, TELEOP, "start")
        # The clock may be set back; nothing can have happened in the future.
        self._since_ns = min(self._since_ns, now_ns)
        self._proven_ns = min(self._proven_ns, now_ns)
        if now_ns - self._updated_ns > PAUSE_NS and self._mode == DEGRADED:
            self._since_ns = now_ns
        self._updated_ns = now_ns
        self._track_health(now_ns)
        if self._mode == TELEOP and self._was_healthy:
            if self._estop_state == LINK_LOSS:
                self._lose_the_link(now_ns, "no heartbeat")
            elif not self._answered(now_ns, SILENCE_NS):
                self._lose_the_link(now_ns, "no answer from the base")
        elif self._mode == DEGRADED:
            if self._healthy_since_ns is not None:
                self._enter(now_ns, TELEOP, "link back")
            elif now_ns - self._since_ns >= self._blackout_ns and not self._answered(now_ns):
                self._leave_the_operator(now_ns)
        elif self._mode == RETURN and self._estop_state == OPERATOR:
            self._enter(now_ns, HOLD, "operator stop")

    def _lose_the_link(self, now_ns: int, reason: str) -> None:
        self._trail.forget_after(self._proven_ns)
        self._enter(now_ns, DEGRADED, reason)

    def _leave_the_operator(self, now_ns: int) -> None:
        crumb = self._trail.latest()
        if self._estop_state == OPERATOR:
            self._enter(now_ns, HOLD, "operator stop")
        elif self._estop_state != LINK_LOSS:
            self._enter(now_ns, HOLD, "no answer from the base")
        elif crumb is None:
            self._enter(now_ns, HOLD, "no breadcrumb")
        else:
            self._enter(now_ns, RETURN, "link lost", (crumb.x, crumb.y))

    def _answered(self, now_ns: int, within_ns: int = ANSWER_GAP_NS) -> bool:
        # A negative age means the clock was set back: the real age is unknown.
        return self._answer_ns is not None and 0 <= now_ns - self._answer_ns <= within_ns

    def _track_health(self, now_ns: int) -> None:
        if self._estop_state == LINK_LOSS or not self._answered(now_ns):
            self._healthy_since_ns = None
        elif self._healthy_since_ns is None:
            self._healthy_since_ns = now_ns
            self._was_healthy = True

    def _enter(
        self, now_ns: int, mode: str, reason: str, target: tuple[float, float] | None = None
    ) -> None:
        self._mode = mode
        self._since_ns = now_ns
        self._target = target
        self._changes.append(ModeChange(now_ns, mode, reason, target))
