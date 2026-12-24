"""Switches that change how the governor decides.

Each field is a ROS parameter of ``governor_node`` with the same name and
default, set in ``config/params.yaml``. The numbers that describe a profile
(reserves, capacity bounds) stay in that profile's ``budget.yaml``. A new
switch needs a field here, its check in ``__post_init__`` and a line in
``params.yaml``; the node declares whatever this class lists.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class GovernorSettings:
    """Validated governor settings; the defaults change nothing."""

    # Judge loss against what the link always loses, and cap video below the
    # capacity estimate. Off keeps the plain "frame loss above 5 %" rule.
    loss_aware: bool = False
    # Share of the capacity estimate that video leaves free in loss-aware mode,
    # on top of the other classes' reserves. Reliable traffic needs it to send
    # lost packets again; without it video takes the room the retries need.
    reliable_headroom_frac: float = 0.15

    def __post_init__(self) -> None:
        if not isinstance(self.loss_aware, bool):
            raise ValueError(f"loss_aware must be true or false, got {self.loss_aware!r}")
        frac = self.reliable_headroom_frac
        # NaN fails the range check as well.
        if isinstance(frac, bool) or not isinstance(frac, (int, float)) or not 0.0 <= frac < 1.0:
            raise ValueError(
                f"reliable_headroom_frac must be a number of at least 0 and below 1, got {frac!r}"
            )
