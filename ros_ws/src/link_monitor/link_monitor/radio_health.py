"""Health of one radio on a two-radio profile (FR-2.3).

The rover sends a probe over each radio ten times a second, and the base answers
over the same radio. ``RadioProbe`` is pure and clock-injected: it turns the
answers into loss, round-trip time and one verdict.

A radio is down once no answer has come for ``radio_outage_ms``, and up again
once three probes in a row were answered. One answer is not enough to come back:
at the edge of coverage single packets get through long before video could. A
radio starts as down, because nothing has been heard over it yet.

The node passes on only answers that this radio really carried, see
``radio_interface.py``.
"""

from __future__ import annotations

import threading
from dataclasses import asdict, dataclass

from link_monitor.window import LinkWindow

WINDOW_S = 3.0
# A probe without an answer after this long counts as lost.
REPLY_TIMEOUT_S = 1.0
REPLIES_TO_RECOVER = 3


@dataclass(frozen=True)
class RadioSettings:
    """Each field is a ROS parameter of the node with the same name and default."""

    radio_outage_ms: int = 600

    def __post_init__(self) -> None:
        value = self.radio_outage_ms
        if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
            raise ValueError(f"radio_outage_ms must be a whole number above 0, got {value!r}")


@dataclass(frozen=True)
class RadioHealthSample:
    """One ``RadioHealth`` message, and one line of ``radio_health.jsonl``."""

    t_ns: int
    radio: str
    up: bool
    loss_pct: float
    rtt_ms: float
    rx_kbps: float
    last_reply_ns: int

    def record(self) -> dict:
        return asdict(self)


class RadioProbe:
    """Probes sent over one radio and what came back."""

    def __init__(self, radio: str, outage_ms: int = RadioSettings.radio_outage_ms) -> None:
        self.radio = radio
        self.outage_ns = int(outage_ms) * 1_000_000
        self.window = LinkWindow(window_s=WINDOW_S, echo_timeout_s=REPLY_TIMEOUT_S)
        self.up = False
        self._seq = 0
        self._last_reply_ns = 0
        self._last_answered = 0
        self._in_a_row = 0
        # The node counts received bytes on another thread than everything else.
        self._lock = threading.Lock()

    def next_probe(self, now_ns: int) -> tuple[int, int]:
        """Allocate the next probe and register its send time."""
        self._seq += 1
        self.window.add_probe_sent(self._seq, int(now_ns))
        return self._seq, int(now_ns)

    def on_reply(self, seq: int, t_sent_ns: int, now_ns: int) -> None:
        """Record an answer. Repeated, overtaken and unknown ones are ignored."""
        seq = int(seq)
        if not self._last_answered < seq <= self._seq:
            return
        self.window.add_echo(seq, int(now_ns), (int(now_ns) - int(t_sent_ns)) / 1e6)
        self._in_a_row = self._in_a_row + 1 if seq == self._last_answered + 1 else 1
        self._last_answered = seq
        self._last_reply_ns = int(now_ns)

    def add_rx_bytes(self, nbytes: int, now_ns: int) -> None:
        """Count bytes this side received over the radio."""
        with self._lock:
            self.window.add_rx_bytes(nbytes, int(now_ns))

    def health(self, now_ns: int) -> RadioHealthSample:
        """The verdict at ``now_ns``; call it regularly, it also notices silence."""
        now = int(now_ns)
        # A wall clock that was set back must not keep a dead radio up.
        if abs(now - self._last_reply_ns) > self.outage_ns:
            self.up = False
            self._in_a_row = 0
        elif self._in_a_row >= REPLIES_TO_RECOVER:
            self.up = True
        with self._lock:
            stats = self.window.stats(now)
        return RadioHealthSample(
            t_ns=now,
            radio=self.radio,
            up=self.up,
            loss_pct=stats.probe_loss_pct,
            rtt_ms=stats.rtt_p50_ms,
            rx_kbps=stats.rx_kbps,
            last_reply_ns=self._last_reply_ns,
        )
