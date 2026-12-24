"""Read Mahimahi link traces.

Each line is an integer time in milliseconds at which one 1500-byte packet can
leave; a time that appears twice means two packets. When the trace ends it
starts again, and the last time in the file is the length of one round.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

OPPORTUNITY_BYTES = 1500
BIN_MS = 100


@dataclass(frozen=True)
class CapacitySeries:
    """Capacity in kbit/s for each bin of ``bin_ms`` milliseconds."""

    kbps: np.ndarray
    period_ms: int
    bin_ms: int = BIN_MS

    @property
    def full_bins(self) -> np.ndarray:
        """The bins that fit in one round.

        The last bin is usually cut short by the end of the trace, so its
        capacity looks lower than it was.
        """
        return self.kbps[: self.period_ms // self.bin_ms]


def _parse(path: Path) -> np.ndarray:
    stamps: list[int] = []
    previous = 0
    for number, line in enumerate(path.read_text(encoding="ascii").splitlines(), start=1):
        text = line.strip()
        if not text.isdigit():
            raise ValueError(f"{path.name} line {number}: not a time in milliseconds: {text!r}")
        value = int(text)
        if value < previous:
            raise ValueError(f"{path.name} line {number}: time goes backwards")
        stamps.append(value)
        previous = value
    if not stamps:
        raise ValueError(f"{path.name} is empty")
    if stamps[-1] == 0:
        raise ValueError(f"{path.name}: the last timestamp is 0, so the trace has no length")
    return np.array(stamps, dtype=np.int64)


def load(path: Path | str) -> CapacitySeries:
    stamps = _parse(Path(path))
    packets = np.bincount(stamps // BIN_MS)
    # Bits per millisecond are kilobits per second.
    kbps = packets * OPPORTUNITY_BYTES * 8 / BIN_MS
    return CapacitySeries(kbps=kbps, period_ms=int(stamps[-1]))
