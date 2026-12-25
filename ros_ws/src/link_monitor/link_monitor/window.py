"""Sliding-window link statistics.

The window is pure and clock-injected: every method takes the wall-clock
nanosecond timestamp of the sample, and ``stats(now_ns)`` prunes anything
older than ``window_s``. The monitor node feeds it probe sends, probe echoes
and received byte counts, then publishes the result at 2 Hz.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass

import numpy as np

DEFAULT_WINDOW_S = 5.0
# A probe is only counted as lost once its echo would have had time to arrive
# in the deepest emulated condition (500 ms each direction, plus slack).
DEFAULT_ECHO_TIMEOUT_S = 2.0


@dataclass(frozen=True)
class WindowStats:
    """One snapshot of the sliding-window link statistics."""

    window_s: float
    rtt_p50_ms: float
    rtt_p95_ms: float
    probe_loss_pct: float
    rx_kbps: float


class LinkWindow:
    """A 5 s sliding window over RTT samples, probe sequences and rx bytes."""

    def __init__(
        self,
        window_s: float = DEFAULT_WINDOW_S,
        echo_timeout_s: float = DEFAULT_ECHO_TIMEOUT_S,
    ) -> None:
        if window_s <= 0:
            raise ValueError("window_s must be positive")
        if echo_timeout_s < 0:
            raise ValueError("echo_timeout_s must not be negative")
        self.window_s = float(window_s)
        self.echo_timeout_s = float(echo_timeout_s)
        self._rtts: deque[tuple[int, float]] = deque()
        self._sent: dict[int, int] = {}
        self._echoed: dict[int, int] = {}
        self._rx: deque[tuple[int, int]] = deque()
        self._asked_ns = 0  # the time of the last question

    def add_probe_sent(self, seq: int, t_ns: int) -> None:
        """Record that this side sent a probe with the given sequence number."""
        self._sent[int(seq)] = int(t_ns)

    def add_echo(self, seq: int, t_ns: int, rtt_ms: float) -> bool:
        """Record an echo and its RTT.

        Duplicate sequences are ignored, so a duplicated echo neither adds an
        RTT sample nor counts twice towards the received total. Returns True
        when the echo was new.
        """
        key = int(seq)
        if key in self._echoed:
            return False
        self._echoed[key] = int(t_ns)
        if not rtt_ms < 0:  # the clock was set back while the probe was away
            self._rtts.append((int(t_ns), float(rtt_ms)))
        return True

    def add_rx_bytes(self, nbytes: int, t_ns: int) -> None:
        """Record bytes received from the peer at the given wall-clock time."""
        if nbytes > 0:
            self._rx.append((int(t_ns), int(nbytes)))

    def _cutoff_ns(self, now_ns: int) -> int:
        return int(now_ns) - int(round(self.window_s * 1e9))

    def _start_again_if_set_back(self, now_ns: int) -> None:
        """Empty the window when the clock was set back.

        The old samples would stay until the clock is past them again, and be
        counted together with the new ones until then.
        """
        if now_ns < self._asked_ns:
            for samples in (self._rtts, self._rx, self._sent, self._echoed):
                samples.clear()
        self._asked_ns = now_ns

    def _prune(self, cutoff_ns: int) -> None:
        while self._rtts and self._rtts[0][0] < cutoff_ns:
            self._rtts.popleft()
        while self._rx and self._rx[0][0] < cutoff_ns:
            self._rx.popleft()
        stale_sent = [seq for seq, t_ns in self._sent.items() if t_ns < cutoff_ns]
        for seq in stale_sent:
            del self._sent[seq]
            self._echoed.pop(seq, None)
        stale_echoes = [seq for seq, t_ns in self._echoed.items() if t_ns < cutoff_ns]
        for seq in stale_echoes:
            del self._echoed[seq]

    def probe_loss_pct(self, now_ns: int) -> float:
        """Percentage of probes with no echo, over the window.

        A probe becomes eligible for loss accounting once
        ``echo_timeout_s`` has passed since it was sent, so probes still in
        flight are not reported as lost. Gaps in the sequence are lost;
        duplicates are ignored. With no eligible probes, as in the first
        seconds, nothing is known and the result is NaN: 0 would call a dead
        link perfect.
        """
        now = int(now_ns)
        deadline = now - int(round(self.echo_timeout_s * 1e9))
        cutoff = self._cutoff_ns(now)
        self._start_again_if_set_back(now)
        self._prune(cutoff)
        sent = [seq for seq, t_ns in self._sent.items() if cutoff <= t_ns <= deadline]
        if not sent:
            return float("nan")
        received = sum(1 for seq in sent if seq in self._echoed)
        return 100.0 * (len(sent) - received) / len(sent)

    def stats(self, now_ns: int) -> WindowStats:
        """Snapshot the window at ``now_ns``."""
        now = int(now_ns)
        cutoff = self._cutoff_ns(now)
        self._start_again_if_set_back(now)
        self._prune(cutoff)

        rtts = np.fromiter((rtt for _, rtt in self._rtts), dtype=float)
        if rtts.size:
            p50 = float(np.percentile(rtts, 50.0, method="linear"))
            p95 = float(np.percentile(rtts, 95.0, method="linear"))
        else:
            p50 = float("nan")
            p95 = float("nan")

        window_bytes = sum(nbytes for _, nbytes in self._rx)
        rx_kbps = window_bytes * 8.0 / (self.window_s * 1000.0)

        return WindowStats(
            window_s=self.window_s,
            rtt_p50_ms=p50,
            rtt_p95_ms=p95,
            probe_loss_pct=self.probe_loss_pct(now),
            rx_kbps=rx_kbps,
        )
