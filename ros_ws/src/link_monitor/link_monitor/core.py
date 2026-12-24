"""Side-agnostic bookkeeping for the link monitor node (FR-1.13).

Everything here is plain Python: the ROS node in ``monitor_node.py`` wraps it
with publishers, subscriptions and timers, which keeps the probe, echo, loss
and RSSI logic unit-testable without a running stack.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from rover_link_common import topics
from rover_link_common.topics import TopicSpec

from link_monitor.channel_rssi import ChannelRssi
from link_monitor.rssi_model import RssiModel
from link_monitor.window import LinkWindow

SIDES = ("rover", "base")
PEER = {"rover": "base", "base": "rover"}


@dataclass(frozen=True)
class QualitySample:
    """One LinkQuality snapshot, in message and JSONL field form."""

    side: str
    t_ns: int
    window_s: float
    rtt_p50_ms: float
    rtt_p95_ms: float
    probe_loss_pct: float
    rx_kbps: float
    rssi_dbm: float
    rssi_source: str

    def record(self) -> dict:
        """The ``link_quality.jsonl`` record (no window_s, per the schema)."""
        return {
            "side": self.side,
            "t_ns": self.t_ns,
            "rtt_p50_ms": self.rtt_p50_ms,
            "rtt_p95_ms": self.rtt_p95_ms,
            "probe_loss_pct": self.probe_loss_pct,
            "rx_kbps": self.rx_kbps,
            "rssi_dbm": self.rssi_dbm,
            "rssi_source": self.rssi_source,
        }


def topics_received_from_peer(side: str, table: list[TopicSpec] | None = None) -> list[TopicSpec]:
    """Topics this side receives whose publisher is the peer side."""
    if side not in PEER:
        raise ValueError(f"unknown side {side!r}")
    peer = PEER[side]
    specs = topics.load() if table is None else table
    return [spec for spec in specs if spec.pub == peer and side in spec.sub]


class MonitorCore:
    """Probe sequence, echo RTT, loss, rx bytes and simulated RSSI."""

    def __init__(
        self,
        side: str,
        window: LinkWindow | None = None,
        rssi: RssiModel | ChannelRssi | None = None,
    ) -> None:
        if side not in PEER:
            raise ValueError(f"unknown side {side!r}")
        self.side = side
        self.peer = PEER[side]
        self.window = window if window is not None else LinkWindow()
        self.rssi = rssi if rssi is not None else RssiModel()
        self.distance_m = 0.0
        self._seq = 0

    def next_probe(self, now_ns: int) -> tuple[int, int]:
        """Allocate the next probe sequence and register its send time."""
        self._seq += 1
        stamp = int(now_ns)
        self.window.add_probe_sent(self._seq, stamp)
        return self._seq, stamp

    def on_echo(self, seq: int, t_sent_ns: int, now_ns: int) -> bool:
        """Record an echo of one of this side's probes.

        RTT is ``t_echo_recv_ns - t_sent_ns``. Returns True for a new echo.
        """
        rtt_ms = (int(now_ns) - int(t_sent_ns)) / 1e6
        return self.window.add_echo(seq, now_ns, rtt_ms)

    def on_rover_state(self, x: float, y: float) -> None:
        """Update the rover's distance from base, in metres, and its path."""
        x, y = float(x), float(y)
        self.distance_m = math.hypot(x, y)
        self.rssi.on_position(x, y)

    def add_rx_bytes(self, nbytes: int, t_ns: int) -> None:
        """Count bytes received from the peer at the given time."""
        self.window.add_rx_bytes(nbytes, t_ns)

    def quality(self, now_ns: int, t_ns: int | None = None) -> QualitySample:
        """Snapshot the window and simulated RSSI as a quality sample."""
        stamp = int(now_ns) if t_ns is None else int(t_ns)
        stats = self.window.stats(stamp)
        return QualitySample(
            side=self.side,
            t_ns=stamp,
            window_s=stats.window_s,
            rtt_p50_ms=stats.rtt_p50_ms,
            rtt_p95_ms=stats.rtt_p95_ms,
            probe_loss_pct=stats.probe_loss_pct,
            rx_kbps=stats.rx_kbps,
            rssi_dbm=self.rssi.rssi_dbm(self.distance_m),
            rssi_source=self.rssi.source,
        )
