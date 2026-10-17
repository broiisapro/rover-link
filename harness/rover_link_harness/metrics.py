from dataclasses import dataclass
from pathlib import Path

import numpy as np

from rover_link_harness.schemas import SummaryRow


@dataclass(frozen=True)
class StallStats:
    pct: float
    per_min: float
    displayable_fps: float


def window(records: list[dict], t_lo_ns: int, t_hi_ns: int, key: str = "t_sent_ns") -> list[dict]:
    """Return records with ``t_lo_ns <= record[key] <= t_hi_ns``.

    The measurement window is ``[t_start + warmup, t_end]``; records outside it
    (including warm-up and post-``t_end`` sends) never count.
    """
    raise NotImplementedError


def latency_ms(tx: list[dict], rx: list[dict], t_lo_ns: int, t_hi_ns: int) -> np.ndarray:
    """Return ``t_recv_ns - t_sent_ns`` in milliseconds for delivered samples only.

    Only messages sent in the measurement window count. Duplicates are ignored
    by unique seq, and received seqs that were never sent are ignored. If the
    delivery ratio for the cell is below 0.05, return an empty array so callers
    can apply the NaN rule.
    """
    raise NotImplementedError


def delivery_ratio(tx: list[dict], rx: list[dict], t_lo_ns: int, t_hi_ns: int) -> float:
    """Return ``|unique rx seq ∩ tx seq in window| / |tx seq in window|``.

    Duplicates are ignored and received seqs that were not sent in the window
    are ignored.
    """
    raise NotImplementedError


def percentile(x: np.ndarray, q: float) -> float:
    """Return ``numpy.percentile(x, q, method="linear")``, or NaN if ``x`` is empty."""
    raise NotImplementedError


def stall_stats(
    video_rx: list[dict], t_lo_ns: int, t_hi_ns: int, fps: float = 15.0, k: float = 3.0
) -> StallStats:
    """Return video stall percentage, stalls per minute and displayable fps.

    The nominal frame interval is ``T = 1 / fps``. A stall is any gap between
    consecutive displayable frames greater than ``k * T``. The stalled fraction
    is ``100 * sum(gap - T over stall gaps) / (t_hi_ns - t_lo_ns)``. Non-displayable
    frames never end a stall, and displayable fps is the number of displayable
    frames in the window divided by the measured duration.
    """
    raise NotImplementedError


def summarize_cell(cell_dir: Path) -> SummaryRow:
    """Read one cell's streams and return the FR-1.19 summary row.

    Latency values are NaN when delivery is below 0.05; gates treat NaN as FAIL.
    """
    raise NotImplementedError
