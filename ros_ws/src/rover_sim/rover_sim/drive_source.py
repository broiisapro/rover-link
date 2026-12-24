"""Who drives the rover: the operator, Nav2 or nobody.

Exactly one source counts at a time, chosen by the mode that
``rover_autonomy/mode_manager_node`` announces:

=================  ==========================================================
Mode               Who drives
=================  ==========================================================
no mode yet        the operator; a rover without a mode manager works as ever
``TELEOP``         the operator, while the link is up
``AUTONOMY_RETURN``  Nav2, with or without a link: this mode exists because the
                   link is gone, so the link-loss failsafe does not stop it
anything else      nobody
=================  ==========================================================

The operator's e-stop beats every mode. Whatever is unclear means standing
still: an unknown mode, a mode manager that stopped repeating its mode, a
velocity from Nav2 that is old or not a number, an age that is negative because
the clock was set back.
"""

from __future__ import annotations

import math

from rover_sim.watchdog import ARMED, OPERATOR

TELEOP = "TELEOP"
HOLD = "AUTONOMY_HOLD"
RETURN = "AUTONOMY_RETURN"

#: Nav2 sends 10 commands a second or more; three missing means it stopped.
NAV_TIMEOUT_NS = 300_000_000
#: The mode is repeated every second, best effort.
MODE_TIMEOUT_NS = 3_000_000_000

STILL = (0.0, 0.0)


class DriveSource:
    """Pick the velocity to apply. All times are when a message arrived."""

    def __init__(self) -> None:
        self._mode = TELEOP
        self._mode_ns = 0
        self._nav: tuple[float, float] | None = None
        self._nav_ns = 0

    @property
    def mode(self) -> str:
        return self._mode

    @property
    def takes_teleop(self) -> bool:
        """Whether an arriving operator command may be kept at all."""
        return self._mode == TELEOP

    def on_mode(self, now_ns: int, mode: str) -> bool:
        """Apply an announced mode; True when it hands control to the operator.

        Commands from before a change are forgotten: Nav2's here, the operator's
        by the caller when this returns True.
        """
        changed = mode != self._mode
        self._mode = mode
        self._mode_ns = now_ns
        if changed:
            self._nav = None
        return changed and mode == TELEOP

    def on_nav(self, now_ns: int, linear_x: float, angular_z: float) -> None:
        """Remember Nav2's velocity."""
        usable = math.isfinite(linear_x) and math.isfinite(angular_z)
        self._nav = (linear_x, angular_z) if usable else None
        self._nav_ns = now_ns

    def velocity(
        self, now_ns: int, estop_state: int, teleop: tuple[float, float]
    ) -> tuple[float, float]:
        """The (linear, angular) velocity to apply now."""
        if estop_state == OPERATOR:
            return STILL
        if self._mode == TELEOP:
            return teleop if estop_state == ARMED else STILL
        if self._mode != RETURN or not 0 <= now_ns - self._mode_ns <= MODE_TIMEOUT_NS:
            return STILL
        if self._nav is None or not 0 <= now_ns - self._nav_ns <= NAV_TIMEOUT_NS:
            return STILL
        return self._nav
