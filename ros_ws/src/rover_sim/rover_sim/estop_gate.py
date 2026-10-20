"""Repeated e-stop state filtering at the rover (decision K35).

The base republishes the current ``EStop`` at 1 Hz so a late subscriber learns
the operator state. The rover only forwards a state change to the watchdog;
an identical repeat is dropped here, so a republish can never produce a second
event or alter the state machine.
"""

from __future__ import annotations


class EstopGate:
    """Accept an e-stop value only when it differs from the last one."""

    def __init__(self) -> None:
        self._last: bool | None = None

    def accept(self, engaged: bool) -> bool:
        """Return True for the first value and for every change, False for repeats."""
        if engaged == self._last:
            return False
        self._last = engaged
        return True
