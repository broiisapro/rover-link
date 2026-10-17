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
    (including warm-up and post-``t_end`` sends) never count. Both edges are
    inclusive.
    """
    return [record for record in records if t_lo_ns <= record[key] <= t_hi_ns]


def latency_ms(tx: list[dict], rx: list[dict], t_lo_ns: int, t_hi_ns: int) -> np.ndarray:
    """Return ``t_recv_ns - t_sent_ns`` in milliseconds for delivered samples only.

    Only messages sent in the measurement window count. Duplicates are ignored
    by unique seq, and received seqs that were never sent are ignored. If the
    delivery ratio for the cell is below 0.05, return an empty array so callers
    can apply the NaN rule.

    The first receipt of a seq is its smallest ``t_recv_ns``; a receipt after
    ``t_hi_ns`` still counts as delivered (it arrived inside the collection
    grace period), and the latency uses the send stamp echoed on the rx record.
    """
    ratio = delivery_ratio(tx, rx, t_lo_ns, t_hi_ns)
    if np.isnan(ratio) or ratio < 0.05:
        return np.array([], dtype=float)

    sent = {record["seq"] for record in window(tx, t_lo_ns, t_hi_ns)}
    first_rx: dict[int, dict] = {}
    for record in rx:
        seq = record["seq"]
        if seq not in sent:
            continue
        previous = first_rx.get(seq)
        if previous is None or record["t_recv_ns"] < previous["t_recv_ns"]:
            first_rx[seq] = record

    latencies = [
        (record["t_recv_ns"] - record["t_sent_ns"]) / 1_000_000 for record in first_rx.values()
    ]
    return np.array(latencies, dtype=float)


def delivery_ratio(tx: list[dict], rx: list[dict], t_lo_ns: int, t_hi_ns: int) -> float:
    """Return ``|unique rx seq ∩ tx seq in window| / |tx seq in window|``.

    Duplicates are ignored and received seqs that were not sent in the window
    are ignored. Receipts are not windowed: a message sent in the window and
    received during the teardown grace period is delivered. NaN when the window
    contains no sends.
    """
    sent = {record["seq"] for record in window(tx, t_lo_ns, t_hi_ns)}
    if not sent:
        return float("nan")
    received = {record["seq"] for record in rx}
    return len(sent & received) / len(sent)


def percentile(x: np.ndarray, q: float) -> float:
    """Return ``numpy.percentile(x, q, method="linear")``, or NaN if ``x`` is empty."""
    if len(x) == 0:
        return float("nan")
    return float(np.percentile(x, q, method="linear"))


def stall_stats(
    video_rx: list[dict], t_lo_ns: int, t_hi_ns: int, fps: float = 15.0, k: float = 3.0
) -> StallStats:
    """Return video stall percentage, stalls per minute and displayable fps.

    The nominal frame interval is ``T = 1 / fps``. A stall is any gap between
    consecutive displayable frames greater than ``k * T``. The stalled fraction
    is ``100 * sum(gap - T over stall gaps) / (t_hi_ns - t_lo_ns)``. Non-displayable
    frames never end a stall, and displayable fps is the number of displayable
    frames in the window divided by the measured duration.

    Frames are windowed by ``t_recv_ns`` and deduplicated by ``frame_seq``
    (first receipt) because displayability is known only on the receive side.
    Receive time, not decode time, is the frame's stamp here: ``t_decoded_ns``
    is nullable in the schema and decoder queueing only delays it further, so
    arrival is the one wall-clock stamp of the display pipeline that always
    exists. With no displayable frame in the window the stalled fraction is
    undefined and NaN (gates treat NaN as FAIL); with exactly one frame there is
    no gap and the stalled fraction is 0.
    """
    frames = window(video_rx, t_lo_ns, t_hi_ns, key="t_recv_ns")
    duration_ns = t_hi_ns - t_lo_ns
    if duration_ns <= 0:
        return StallStats(float("nan"), float("nan"), 0.0)

    first_rx: dict[int, dict] = {}
    for record in frames:
        seq = record["frame_seq"]
        previous = first_rx.get(seq)
        if previous is None or record["t_recv_ns"] < previous["t_recv_ns"]:
            first_rx[seq] = record

    displayable_recv_ns = sorted(
        record["t_recv_ns"] for record in first_rx.values() if record["displayable"]
    )
    if not displayable_recv_ns:
        return StallStats(float("nan"), float("nan"), 0.0)

    frame_interval_ns = 1_000_000_000 / fps
    stall_gaps = [
        later - earlier
        for earlier, later in zip(displayable_recv_ns, displayable_recv_ns[1:], strict=False)
        if later - earlier > k * frame_interval_ns
    ]
    stall_pct = 100.0 * sum(gap - frame_interval_ns for gap in stall_gaps) / duration_ns
    stalls_per_min = len(stall_gaps) / (duration_ns / 60_000_000_000)
    displayable_fps = len(displayable_recv_ns) / (duration_ns / 1_000_000_000)
    return StallStats(stall_pct, stalls_per_min, displayable_fps)


def summarize_cell(cell_dir: Path) -> SummaryRow:
    """Read one cell's streams and return the FR-1.19 summary row.

    Latency values are NaN when delivery is below 0.05; gates treat NaN as FAIL.
    """
    raise NotImplementedError
