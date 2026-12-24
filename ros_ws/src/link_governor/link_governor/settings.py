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
    # Hold the science reserve while science has data waiting, at the rate that
    # really arrives, and lend it to video while science is idle.
    science_floor: bool = False
    # How long the video radio has to be up without a break before full video
    # returns. Only used on a profile with two radios.
    recover_hold_ms: int = 1000

    def __post_init__(self) -> None:
        for name in ("loss_aware", "science_floor"):
            value = getattr(self, name)
            if not isinstance(value, bool):
                raise ValueError(f"{name} must be true or false, got {value!r}")
        hold = self.recover_hold_ms
        if isinstance(hold, bool) or not isinstance(hold, int) or hold < 0:
            raise ValueError(f"recover_hold_ms must be a whole number of at least 0, got {hold!r}")
        frac = self.reliable_headroom_frac
        # NaN fails the range check as well.
        if isinstance(frac, bool) or not isinstance(frac, (int, float)) or not 0.0 <= frac < 1.0:
            raise ValueError(
                f"reliable_headroom_frac must be a number of at least 0 and below 1, got {frac!r}"
            )
