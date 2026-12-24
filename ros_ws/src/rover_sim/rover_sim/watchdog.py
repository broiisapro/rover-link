"""Link-loss failsafe watchdog (FR-1.7, rover side).

A pure state machine driven by ``(now_ns, event)`` calls so unit tests use a
fake clock. States match the ``RoverState`` constants:

- ``ARMED``: the link is healthy and commanded velocity is applied.
- ``LINK_LOSS``: no heartbeat for more than the timeout; commanded velocity
  must be zero. Re-arms after a full re-arm window of continuous healthy
  heartbeats when auto re-arm is on, or only through :meth:`rearm` when it
  is off.
- ``OPERATOR``: an explicit ``EStop(engaged=true)`` arrived. It wins over
  every other state and is never auto-cleared; only ``EStop(engaged=false)``
  leaves it.

Every transition appends ``(event, t_ns)`` to an internal list that
:meth:`drain_events` returns and clears, ready to be written to
``estop_events.jsonl``.

The rover starts with :meth:`Watchdog.starting`, in ``LINK_LOSS``: nothing has
proven the link yet, and a node that was restarted in the middle of an outage
must not drive for the first 500 ms. Every start therefore logs one
``failsafe_engaged``. It re-arms after one second of heartbeats, and the
measurement warm-up window excludes it.

A machine made without it starts ``ARMED`` and measures silence from
``start_ns`` until the first heartbeat arrives.
"""

from __future__ import annotations

from dataclasses import dataclass, field

ARMED = 0
LINK_LOSS = 1
OPERATOR = 2

FAILSAFE_ENGAGED = "failsafe_engaged"
FAILSAFE_REARMED = "failsafe_rearmed"
OPERATOR_ESTOP = "operator_estop"
OPERATOR_CLEAR = "operator_clear"


@dataclass
class Watchdog:
    """The failsafe state machine. All time arguments are wall-clock ns."""

    timeout_ns: int = 500_000_000
    rearm_ns: int = 1_000_000_000
    auto_rearm: bool = True
    start_ns: int = 0
    state: int = ARMED
    last_heartbeat_ns: int = 0
    healthy_since_ns: int | None = None
    seen_heartbeat: bool = False
    _events: list[tuple[str, int]] = field(default_factory=list)

    @classmethod
    def starting(cls, now_ns: int) -> Watchdog:
        """A rover that was just switched on and has heard nothing yet."""
        watchdog = cls(start_ns=now_ns, state=LINK_LOSS)
        watchdog._events.append((FAILSAFE_ENGAGED, now_ns))
        return watchdog

    def drain_events(self) -> list[tuple[str, int]]:
        """Return the pending events and clear the queue."""
        events, self._events = self._events, []
        return events

    def on_heartbeat(self, now_ns: int) -> None:
        """Record a heartbeat; re-arm if the healthy window is complete."""
        self._follow_clock(now_ns)
        continuous = self.seen_heartbeat and now_ns - self.last_heartbeat_ns <= self.timeout_ns
        self.seen_heartbeat = True
        self.last_heartbeat_ns = now_ns
        if self.state != LINK_LOSS or not self.auto_rearm:
            return
        if not continuous or self.healthy_since_ns is None:
            self.healthy_since_ns = now_ns
        if now_ns - self.healthy_since_ns >= self.rearm_ns:
            self.state = ARMED
            self.healthy_since_ns = None
            self._events.append((FAILSAFE_REARMED, now_ns))

    def on_estop(self, now_ns: int, engaged: bool) -> None:
        """Apply an explicit operator e-stop command."""
        if engaged:
            if self.state != OPERATOR:
                self.state = OPERATOR
                self.healthy_since_ns = None
                self._events.append((OPERATOR_ESTOP, now_ns))
        elif self.state == OPERATOR:
            self.state = ARMED
            self.healthy_since_ns = None
            self._events.append((OPERATOR_CLEAR, now_ns))

    def update(self, now_ns: int) -> None:
        """Per-tick link evaluation; engages the failsafe on silence."""
        self._follow_clock(now_ns)
        if self.state != ARMED:
            return
        reference = self.last_heartbeat_ns if self.seen_heartbeat else self.start_ns
        if now_ns - reference > self.timeout_ns:
            self.state = LINK_LOSS
            self.healthy_since_ns = None
            self._events.append((FAILSAFE_ENGAGED, now_ns))

    def _follow_clock(self, now_ns: int) -> None:
        """After the clock was set back, count silence and health from now on.

        Otherwise silence would go unnoticed for as long as the clock went back.
        """
        self.last_heartbeat_ns = min(self.last_heartbeat_ns, now_ns)
        self.start_ns = min(self.start_ns, now_ns)
        if self.healthy_since_ns is not None:
            self.healthy_since_ns = min(self.healthy_since_ns, now_ns)

    def rearm(self, now_ns: int) -> None:
        """Explicit re-arm for the auto-rearm-off configuration."""
        if self.state == LINK_LOSS:
            self.state = ARMED
            self.healthy_since_ns = None
            self._events.append((FAILSAFE_REARMED, now_ns))
