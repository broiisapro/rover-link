"""Breadcrumbs: places where the link was good, for driving back to (FR-3.3).

A crumb is dropped every 2 m while the received signal is above -85 dBm and
probe loss is below 10 %. Both limits are strict, and a value that isn't a
number fails them.

These numbers alone don't prove a working link. A lost probe is counted about
2 s late, and a link that was never measured also reads 0 % loss. So the caller
offers positions only while the base answers, and takes back what was dropped
after the last answer with ``forget_after``.

Pure and ROS-free: the caller passes positions and link values in.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

SPACING_M = 2.0
MIN_RSSI_DBM = -85.0
MAX_LOSS_PCT = 10.0
#: Enough for 2 km at the default spacing; only the newest one is driven to.
MAX_CRUMBS = 1000


@dataclass(frozen=True)
class Breadcrumb:
    """A position with the link as it was measured there."""

    t_ns: int
    x: float
    y: float
    rssi_dbm: float
    probe_loss_pct: float


class BreadcrumbTrail:
    """The good spots passed so far, oldest first."""

    def __init__(
        self,
        spacing_m: float = SPACING_M,
        min_rssi_dbm: float = MIN_RSSI_DBM,
        max_loss_pct: float = MAX_LOSS_PCT,
    ) -> None:
        if not spacing_m > 0:
            raise ValueError("spacing_m must be positive")
        self._spacing_m = spacing_m
        self._min_rssi_dbm = min_rssi_dbm
        self._max_loss_pct = max_loss_pct
        self._crumbs: deque[Breadcrumb] = deque(maxlen=MAX_CRUMBS)

    def __len__(self) -> int:
        return len(self._crumbs)

    def latest(self) -> Breadcrumb | None:
        """The newest good spot, or None before the first."""
        return self._crumbs[-1] if self._crumbs else None

    def forget_after(self, t_ns: int) -> None:
        """Take back every crumb that is newer than ``t_ns``."""
        while self._crumbs and self._crumbs[-1].t_ns > t_ns:
            self._crumbs.pop()

    def offer(
        self, *, t_ns: int, x: float, y: float, rssi_dbm: float, probe_loss_pct: float
    ) -> Breadcrumb | None:
        """Keep this position if it qualifies; return the new crumb or None."""
        if not (rssi_dbm > self._min_rssi_dbm and probe_loss_pct < self._max_loss_pct):
            return None
        if not (math.isfinite(x) and math.isfinite(y)):
            return None
        last = self.latest()
        if last is not None and math.hypot(x - last.x, y - last.y) < self._spacing_m:
            return None
        crumb = Breadcrumb(t_ns=t_ns, x=x, y=y, rssi_dbm=rssi_dbm, probe_loss_pct=probe_loss_pct)
        self._crumbs.append(crumb)
        return crumb
