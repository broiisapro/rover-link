"""Whether an answer really came over the radio its probe was sent on.

The middleware ties each topic to one radio, but when it has given up a dead
radio's link (after about 60 s) it moves everything to the other one. The
probes of the dead radio are then answered again, over the wrong radio, and it
would read as healthy: full video would follow onto the control radio.

The network interface knows better. An answer counts only if this radio's own
interface received and sent at least as many bytes lately as its answers hold.
"""

from __future__ import annotations

import socket
import struct
from collections import deque
from collections.abc import Callable
from pathlib import Path

WINDOW_NS = 1_000_000_000
RETRY_NS = 5_000_000_000
SIOCGIFADDR = 0x8915

# Bytes received and sent since the interface came up.
Counters = tuple[int, int]


def interface_of(host: str) -> str | None:
    """The interface of this machine that holds the address of ``host``."""
    import fcntl  # Linux and macOS only, and needed only on a running stack

    try:
        address = socket.gethostbyname(host)
    except OSError:
        return None
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as query:
        for _, name in socket.if_nameindex():
            request = struct.pack("256s", name.encode()[:15])
            try:
                reply = fcntl.ioctl(query.fileno(), SIOCGIFADDR, request)
            except OSError:
                continue  # this interface has no IPv4 address
            if socket.inet_ntoa(reply[20:24]) == address:
                return name
    return None


def read_counters(interface: str) -> Counters:
    folder = Path("/sys/class/net") / interface / "statistics"
    return int((folder / "rx_bytes").read_text()), int((folder / "tx_bytes").read_text())


class RadioInterface:
    """Compares a radio's answers with the traffic of its interface.

    Call ``sample`` before each probe and ``carried`` for each answer. While the
    interface cannot be found or read, no answer counts: a radio that wrongly
    reads as down costs the full video, one that wrongly reads as up can cost
    control of the rover.
    """

    def __init__(
        self,
        host: str,
        log_error: Callable[[str], None],
        find: Callable[[str], str | None] = interface_of,
        read: Callable[[str], Counters] = read_counters,
    ) -> None:
        self.host = host
        self._log_error = log_error
        self._find = find
        self._read = read
        self._name: str | None = None
        self._next_try_ns: int | None = None
        self._samples: deque[tuple[int, Counters]] = deque()
        self._answers: deque[tuple[int, int]] = deque()

    def sample(self, now_ns: int) -> Counters | None:
        """Note the counters; None if there is no interface to read."""
        if self._name is None:
            if self._next_try_ns is not None and now_ns < self._next_try_ns:
                return None
            self._name = self._find(self.host)
            if self._name is None:
                if self._next_try_ns is None:
                    self._log_error(f"no interface holds the address of {self.host}")
                self._next_try_ns = now_ns + RETRY_NS
                return None
        try:
            counters = self._read(self._name)
        except (OSError, ValueError) as exc:
            self._log_error(f"cannot read the counters of {self._name}: {exc}")
            self._name = None
            self._next_try_ns = now_ns + RETRY_NS
            self._samples.clear()
            return None
        if self._samples and now_ns < self._samples[-1][0]:
            # The clock was set back: nothing older can be dated any more.
            self._samples.clear()
            self._answers.clear()
        self._samples.append((now_ns, counters))
        # Keep one sample from before the window to compare with.
        while len(self._samples) > 1 and self._samples[1][0] <= now_ns - WINDOW_NS:
            self._samples.popleft()
        return counters

    def carried(self, nbytes: int, now_ns: int) -> bool:
        """Whether the interface can have carried this answer of ``nbytes``."""
        counters = self.sample(now_ns)
        if counters is None:
            return False
        since_ns, (received, sent) = self._samples[0]
        while self._answers and self._answers[0][0] <= since_ns:
            self._answers.popleft()
        needed = nbytes + sum(size for _, size in self._answers)
        if min(counters[0] - received, counters[1] - sent) < needed:
            return False
        self._answers.append((now_ns, nbytes))
        return True
