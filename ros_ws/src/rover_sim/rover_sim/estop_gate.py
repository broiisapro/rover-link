"""Which operator e-stop messages change something at the rover.

The operator's state arrives twice: as the reliable ``EStop`` command, which
the base repeats every second so a late subscriber learns it, and in every
heartbeat. On a lossy link the reliable path can stall for many seconds while
heartbeats keep arriving, so a heartbeat may engage the stop, but only the
command may clear it.

The two paths overtake each other. Both are stamped by the base's clock when
they are sent, and that order decides:

- a heartbeat sent before the last clear doesn't engage the stop again;
- a clear sent before the stop doesn't undo it. The stalled path holds such
  clears: the "not engaged" repeats from before the operator pressed stop.

A restarted base starts with "not engaged" and repeats it, because nobody has
told it otherwise. That is not the operator lifting the stop, so it is refused
while one is engaged: to lift it, the operator engages it again and clears it.

A clear stamped in the future hides nothing: the clock was set back since, and
until it has caught up every stop would look older than that clear.

An engaging command always counts, whatever its stamp. Repeats of the current
state are dropped, so they never produce a second event.
"""

from __future__ import annotations

from rover_sim.commands import MAX_AHEAD_NS

#: ``EStop.reason`` of the state that heartbeat_node starts with.
INITIAL_REASON = "initial_state"


class EstopGate:
    """Tell a change of the operator's e-stop state from a repeat or a leftover."""

    def __init__(self) -> None:
        self._last: bool | None = None
        self._engaged_sent_ns: int | None = None
        self._cleared_sent_ns: int | None = None

    def accept(self, engaged: bool, t_sent_ns: int = 0, *, initial: bool = False) -> bool:
        """An ``EStop`` command; True when it is the first value or a change.

        ``initial`` marks the state a base starts with, before any operator input.
        """
        if initial and not engaged and self._last:
            return False
        if engaged:
            self._engaged_sent_ns = _newest(self._engaged_sent_ns, t_sent_ns)
        elif self._engaged_sent_ns is not None and t_sent_ns < self._engaged_sent_ns:
            return False
        else:
            self._cleared_sent_ns = _newest(self._cleared_sent_ns, t_sent_ns)
        return self._change(engaged)

    def heartbeat(self, engaged: bool, t_sent_ns: int, now_ns: int) -> bool:
        """The state in a heartbeat; True when it engages the stop."""
        if not engaged:
            return False
        cleared_ns = self._cleared_sent_ns
        if cleared_ns is not None and t_sent_ns <= cleared_ns <= now_ns + MAX_AHEAD_NS:
            return False
        self._engaged_sent_ns = _newest(self._engaged_sent_ns, t_sent_ns)
        return self._change(True)

    def _change(self, engaged: bool) -> bool:
        if engaged == self._last:
            return False
        self._last = engaged
        return True


def _newest(known_ns: int | None, t_ns: int) -> int:
    return t_ns if known_ns is None else max(known_ns, t_ns)
